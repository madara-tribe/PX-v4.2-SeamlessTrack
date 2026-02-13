#!/usr/bin/env bash
# new_px_system_flow.sh
# New PX system flow (px_watch_node / px2 inference / px3 servo) - finalized design summary
# This file is a bash-style text (comments only). No commands are executed by default.

: <<'FLOW'

# ============================================================
# 新pxシステム 最終フロー（px_watch_node / px2=inference / px3=servo）
# ============================================================

## ノード構成と責務
### 1) px_watch_node（WATCH / COOLDOWN）
- 目的：低負荷で動体を検知し、px2(DETECT/TRACK)を起動する
- 入力：
  - カメラ映像（OpenCV）
  - /px_wakeup（std_msgs/Bool）…px2稼働状態（true=px2がカメラ使用中）
- 出力：
  - /px_wakeup（std_msgs/Bool）…起動要求（true）

### 2) px2（inference.cpp）（DETECT/TRACK）
- 目的：YOLO推論→ターゲット中心から角度(yaw/pitch)計算→px3へpublish
- 入力：
  - /px_wakeup（std_msgs/Bool）…watchからの起動要求/停止状態
  - カメラ映像（OpenCV、稼働中のみ）
  - /px3_ready（std_msgs/Bool）, /px3_ack（任意）
- 出力：
  - /inference（角度指令 msg）…px3へ
  - /px_wakeup（std_msgs/Bool）…ロストで停止指令（false）

### 3) px3（px3_servo_node.cpp）（SERVO）
- 目的：角度指令をArduino/Telemetrixに送ってサーボ駆動
- 入力：
  - /inference（角度指令 msg）
- 出力：
  - /px3_ready（std_msgs/Bool）…制御可能通知（latched推奨）
  - /px3_ack（任意）…受領/適用の簡易応答

## 重要ルール：カメラ所有権の切替（Device busy回避）
同じ /dev/videoX を watch と px2 が同時に開かない（必須）

- /px_wakeup=false（WATCH中）
  - watch：カメラ open（差分検知）
  - px2：カメラ close

- /px_wakeup=true（DETECT/TRACK中）
  - watch：カメラ close
  - px2：カメラ open（推論）

## トピック仕様（最小）
/px_wakeup : std_msgs/Bool
- true  ：watch → px2  「推論開始して」
- false ：px2 → watch  「ロストしたのでwatchへ戻って」

推奨：QoS transient_local（latched）
- 後から起動したノードでも最新状態を受け取れる

## 状態遷移フロー（シーケンス）
### 0) 起動直後
1. px3：シリアル初期化完了後、/px3_ready=true を publish
2. px2：起動するがカメラは開かず待機（/px_wakeup待ち）
3. watch：/px_wakeup=false の状態でカメラ open、WATCH開始

### 1) WATCH：動体検知（差分）
watch は低負荷で繰り返す：
1. prev_gray と curr_gray の absdiff
2. threshold → countNonZero → motion_ratio
3. motion_ratio > ratio_thresh が min_frames 連続なら「動きあり」

トリガ成立：
- /px_wakeup=true を publish
- 直後に watch はカメラ close（px2へ譲る）

### 2) DETECT/TRACK：px2 推論開始
px2 は /px_wakeup を購読：
1. /px_wakeup=true を受信 → wakeup=true
2. px3_ready==true を確認（未準備なら待つ）
3. カメラ open
4. 推論ループ：
   - フレーム取得
   - YOLO推論
   - ターゲット選択（例：最高conf）
   - 画面中心との差分から yaw/pitch 計算
     - 累積角 / calibrated KD / xy180 pantilt 等の現行方式を適用
   - /inference publish（px3へ）

px3 は /inference を受けて Arduino へサーボ指令

### 3) COOLDOWN：ロスト判定 → watchへ戻す
px2 内部で no_det_frames をカウント：
- bbox検出あり：no_det_frames=0
- bbox検出なし：no_det_frames++

no_det_frames >= lost_max_frames になったら：
1. /px_wakeup=false を publish
2. 推論停止
3. カメラ close
4. 内部状態リセット（角度積分/追跡状態など必要に応じて）

### 4) WATCH 再開
watch が /px_wakeup=false を受信したら：
1. prev_gray / streak をリセット
2. カメラ open
3. WATCHループ再開（動きがあれば再び /px_wakeup=true）

## 例外・安定化ルール
- px2 のコンストラクタ内で rclcpp::shutdown() を呼ばない
- カメラ open 失敗時：
  - px2：エラー→（必要なら）/px_wakeup=false を出してwatchへ戻す or リトライ
  - watch：低頻度でリトライ
- /px_wakeup は true/false の両方を状態として扱う（trueだけ処理はNG）
- watch は motion検知したら publish→即カメラclose までをワンセットにする

# ============================================================
# まとめ
# - watch：検知して起こす
# - px2  ：起きたら推論し、見失ったら寝る
# - px3  ：角度をサーボへ届ける
# - カメラは /px_wakeup で所有権を切替
# ============================================================

FLOW
