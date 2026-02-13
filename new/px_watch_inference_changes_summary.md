# px_watch_node / inference.cpp 変更点まとめ（WATCH→DETECT 切替を pub/sub 化）

このまとめは、これまでの会話で合意した仕様・サンプル実装（置き換えテンプレ）に基づく「変更点の要約」です。
※現在アップロード済みの元ファイルが期限切れのため、厳密な行単位diffではなく、設計/実装観点の変更点になります。

---

## 目的（最終アーキテクチャ）

- **px_watch_node**：WATCH専任（低FPS/低解像度で動体検知）
- **px2 inference (OnnxInferenceNode)**：DETECT+TRACK専任（高FPS/高解像度でYOLO）
- モード切替は **`/px_wakeup`（latched：transient_local）** の **pub/sub** で行う
- **カメラ所有権を排他**にする（WATCH中はpx_watch、DETECT中はpx2が所有）

---

## トピック設計（/px_wakeup の意味）

- `/px_wakeup = false`：WATCH側が動く（px_watch がカメラをopen）／px2は待機（カメラrelease）
- `/px_wakeup = true`：DETECT側が動く（px2 がカメラをopen）／px_watch は停止（カメラrelease）
- QoS：`KeepLast(1) + reliable + transient_local`（= latched）

---

## px_watch_node の主な変更点

### 1) WATCH→DETECT のトリガを publish する
- 動体検知が成立したら `publishWakeup(true)` を実行（latched）
- 直後に **`closeCamera()` でカメラをrelease**
- `watch_enabled_=false` として WATCH ループを停止

### 2) /px_wakeup を subscribe して自己状態を更新
- `onWakeupMsg()` で受信
  - `true` 受信：WATCH停止 + カメラrelease（安全のため二重でclose）
  - `false` 受信：WATCH再開 + motion state reset + カメラopenを試行

### 3) motion検知の責務を px_watch に集約
- `detectMotion(frame)` を px_watch 側の関数として保持
- px2側（inference）の WATCH用フレーム差分処理は削除/無効化対象

---

## inference.cpp（px2 / OnnxInferenceNode）の主な変更点

### 1) px2は WATCH中にカメラを握らない（最重要）
- `/px_wakeup=false` の間は
  - `cap_.release()`（openしていれば解放）
  - 50ms程度 sleep で待機
- 起動直後に `cap_.open()` していた場合は削除/回避

### 2) /px_wakeup=true の間だけ DETECT+TRACK を実行
- `/px_wakeup=true` を受けたら
  - `cap_.open(device_path)`
  - `applyCameraSettings(active_width/height/fps)`
  - 推論ループを開始（YOLO→bbox→yaw/pitch→publishState）

### 3) LOST（見失い）で WATCHへ返す合図を publish
- `no_det_frames_ >= lost_max_frames_` になったら
  - `publishWakeup(false)`（latched false）
  - `cap_.release()`（カメラ解放）
  - `active_requested_=false`（自分も待機へ）
- これにより px_watch が `/px_wakeup=false` を受けて WATCH再開できる

### 4) wakeup状態は「イベント」ではなく「状態」として扱う
- `wakeup_requested_.exchange(false)` のようなワンショット消費ではなく、
  `active_requested_ (atomic<bool>)` に `/px_wakeup` の最新状態を保持する方式を推奨

---

## 削除・無効化対象（推奨）

### inference側から削除/未使用化
- `enterWatchMode()` / `detectMotionByFrameDiff()` および WATCHループブロック
- watch用の低解像度/FPS設定パラメータ（watch_width/height/fps 等）
- motion検知用の状態変数（prev_gray_, motion_streak_ 等）

※ px_watch_node に WATCH責務を完全移管するため。

---

## 残すべき機能（px2 inference）

- YOLO推論（preprocess/run/postprocess/findBiggestBBox）
- `ComputeYawDeg` / `ComputePicthDeg`（bbox→角度制御）
- `publishState` / ACK待ち（既存のpx3連携）
- lost判定（no_det_frames_ と lost_max_frames_）

---

## 期待される効果

- WATCHとDETECTが **カメラ競合しない**
- 切替ロジックが `/px_wakeup` に集約され **単純化・デバッグ容易**
- px_watch_node が「監視」専任になり、px2が「追跡」専任になる

---

## 次の実装作業チェックリスト（最小）

1. `/px_wakeup` のQoSを両ノードで一致（transient_local）
2. px2の起動時 `cap_.open()` を撤去し、WATCH中は必ず `cap_.release()`
3. px_watch の motion 検知で true publish + 即release
4. px2の LOST で false publish + 即release

