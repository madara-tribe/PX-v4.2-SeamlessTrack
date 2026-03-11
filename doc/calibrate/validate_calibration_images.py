#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import glob
import os

import cv2
import numpy as np

# ====== 既存と同じ設定 ======
CHECKERBOARD = (6, 9)  # 内側コーナー数（cols, rows）
criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

# 3D世界座標（Z=0 平面）
objp = np.zeros((1, CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
objp[0, :, :2] = np.mgrid[0 : CHECKERBOARD[0], 0 : CHECKERBOARD[1]].T.reshape(-1, 2)

# ====== 入力：単一ファイル or グロブ ======
# 例:
#   files = ["captures/img_20251110_222737_0012.png"]
#   files = sorted(glob.glob("captures/*.png"))
files = sorted(glob.glob("captures/*.png"))
# files = sorted(glob.glob("captures/*.png"))

# 出力先（角が見つかった画像の保存先）
out_dir = "annot"
os.makedirs(out_dir, exist_ok=True)

# 角が見つからなかった元画像を保存する先（不要なら None）
rejected_dir = "rejected"
os.makedirs(rejected_dir, exist_ok=True)

# ====== 実行 ======
objpoints = []  # 画像ごとの 3D 点（今回は保存用途なので未使用でもOK）
imgpoints = []  # 画像ごとの 2D コーナー

for file_name in files:
    img = cv2.imread(file_name)
    if img is None:
        print(f"[WARN] cannot read: {file_name}")
        continue

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    # チェッカーボード検出（元コードと同じフラグ）
    flags = (
        cv2.CALIB_CB_ADAPTIVE_THRESH
        | cv2.CALIB_CB_FAST_CHECK
        | cv2.CALIB_CB_NORMALIZE_IMAGE
    )
    ret, corners = cv2.findChessboardCorners(gray, CHECKERBOARD, flags)

    if ret:
        # サブピクセル精密化
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        # 描画して保存
        vis = img.copy()
        vis = cv2.drawChessboardCorners(vis, CHECKERBOARD, corners2, True)

        base = os.path.splitext(os.path.basename(file_name))[0]
        out_path = os.path.join(out_dir, f"{base}_corners.png")
        cv2.imwrite(out_path, vis)
        print(f"[OK] corners saved: {out_path}")

        # 必要なら蓄積（将来 calibrateCamera に流用可能）
        objpoints.append(objp)
        imgpoints.append(corners2)

    else:
        print(f"[NG] corners not found: {file_name}")
        if rejected_dir is not None:
            # 元画像をそのまま rejected へ保存
            dst = os.path.join(rejected_dir, os.path.basename(file_name))
            cv2.imwrite(dst, img)
            print(f"     saved to: {dst}")

print("[DONE]")
