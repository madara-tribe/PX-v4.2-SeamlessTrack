#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Camera intrinsics calibration from checkerboard images (OpenCV)
- Detect chessboard (inner-corner pattern)
- Calibrate: K (fx, fy, cx, cy) and distortion coeffs
- Save to YAML (OpenCV format)
"""

import argparse
import glob
import sys

import cv2
import numpy as np


def parse_args():
    ap = argparse.ArgumentParser(
        description="Calibrate camera intrinsics from checkerboard images."
    )
    ap.add_argument(
        "--glob", required=True, help="Image glob (e.g., 'calib_images/*.jpg')"
    )
    ap.add_argument(
        "--cols",
        type=int,
        default=9,
        help="Number of INNER corners across columns (default: 9)",
    )
    ap.add_argument(
        "--rows",
        type=int,
        default=6,
        help="Number of INNER corners across rows (default: 6)",
    )
    ap.add_argument(
        "--square-mm",
        type=float,
        default=18.0,
        help="Square size in millimeters (default: 18.0). "
        "Scale doesn't affect fx/fy in pixels, but keep consistent.",
    )
    ap.add_argument(
        "--out",
        default="calib_result.yaml",
        help="Output YAML path (default: calib_result.yaml)",
    )
    ap.add_argument("--show", action="store_true", help="Show detection preview")
    return ap.parse_args()


def collect_corners(image_paths, pattern_size, show=False):
    """Find corners for each image; return objpoints, imgpoints, image_size, used_paths."""
    cols, rows = pattern_size
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)  # Z=0 平面
    # ↑ 単位は任意。square_mm を掛けるのは calibrate 前にまとめて。

    objpoints = []  # 3D points in world coords
    imgpoints = []  # 2D points in image plane
    used_paths = []
    image_size = None

    for p in image_paths:
        img = cv2.imread(p, cv2.IMREAD_COLOR)
        if img is None:
            print(f"[WARN] Cannot read: {p}")
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if image_size is None:
            image_size = gray.shape[::-1]  # (w, h)
        elif image_size != gray.shape[::-1]:
            print(
                f"[WARN] Skipping (size mismatch): {p} {gray.shape[::-1]} vs {image_size}"
            )
            continue

        # Prefer the 'SB' detector if available (more robust), otherwise classic.
        corners = None
        ret = False
        if hasattr(cv2, "findChessboardCornersSB"):
            corners = cv2.findChessboardCornersSB(gray, (cols, rows), flags=0)
            if isinstance(corners, tuple):
                ret = corners[0]
                if ret:
                    corners = corners[1]
        if not ret:
            # Classic detector with helpful flags
            flags = (
                cv2.CALIB_CB_ADAPTIVE_THRESH
                | cv2.CALIB_CB_NORMALIZE_IMAGE
                | cv2.CALIB_CB_FAST_CHECK
            )
            ret, corners = cv2.findChessboardCorners(gray, (cols, rows), flags)

        if ret:
            # サブピクセルで精密化
            term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), term)

            objpoints.append(objp.copy())
            imgpoints.append(corners)
            used_paths.append(p)

            if show:
                vis = img.copy()
                cv2.drawChessboardCorners(vis, (cols, rows), corners, True)
                cv2.imshow("corners", vis)
                cv2.waitKey(200)  # 0にすると逐次待ち
        else:
            print(f"[WARN] Pattern not found: {p}")

    if show:
        cv2.destroyAllWindows()

    return objpoints, imgpoints, image_size, used_paths


def calibrate(objpoints, imgpoints, image_size, square_mm):
    """Run cv2.calibrateCamera and compute reprojection stats."""
    if image_size is None:
        raise RuntimeError("No valid images with consistent size.")

    # 実寸のスケールを付与（単位は mm でも m でも良いが一貫性を保つ）
    scale = float(square_mm)  # mm
    objpoints_scaled = [op * scale for op in objpoints]

    flags = 0
    # flags |= cv2.CALIB_RATIONAL_MODEL  # 必要なら有効化（k4,k5,k6）
    # flags |= cv2.CALIB_TILTED_MODEL    # 高度なモデル
    # flags |= cv2.CALIB_THIN_PRISM_MODEL

    ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints_scaled, imgpoints, image_size, None, None, flags=flags
    )

    # reprojection error（平均）
    per_view_errors = []
    for i in range(len(objpoints)):
        imgpoints2, _ = cv2.projectPoints(
            objpoints_scaled[i], rvecs[i], tvecs[i], K, dist
        )
        err = cv2.norm(imgpoints[i], imgpoints2, cv2.NORM_L2) / len(imgpoints2)
        per_view_errors.append(err)
    mean_err = float(np.mean(per_view_errors)) if per_view_errors else float("nan")

    return ret, K, dist, mean_err, per_view_errors


def save_yaml(path, K, dist, img_size, rms, per_view_errors, used_paths):
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_WRITE)
    if not fs.isOpened():
        raise RuntimeError(f"Cannot open for write: {path}")
    fs.write("camera_matrix", K)
    fs.write("dist_coeffs", dist)
    fs.write("image_width", int(img_size[0]))
    fs.write("image_height", int(img_size[1]))
    fs.write("rms_reprojection_error", float(rms))
    fs.write("per_view_errors", np.array(per_view_errors, dtype=np.float32))
    fs.write("num_images_used", int(len(used_paths)))
    # 画像リストも保存（参照用）
    fs.startWriteStruct("used_images", cv2.FileNode_SEQ)
    for p in used_paths:
        fs.write("", p)
    fs.endWriteStruct()
    fs.release()


def main():
    args = parse_args()
    paths = sorted(glob.glob(args.glob))
    if not paths:
        print(f"[ERR] No images matched: {args.glob}")
        sys.exit(1)

    print(f"[INFO] Images: {len(paths)} files")
    objpoints, imgpoints, image_size, used_paths = collect_corners(
        paths, (args.cols, args.rows), show=args.show
    )
    if not used_paths:
        print("[ERR] No valid detections. Check pattern size or images.")
        sys.exit(2)

    print(
        f"[INFO] Used {len(used_paths)} / {len(paths)} images, image_size={image_size}"
    )
    rms, K, dist, mean_err, per_view_errors = calibrate(
        objpoints, imgpoints, image_size, args.square_mm
    )

    print("\n=== Calibration result ===")
    print("RMS (cv2.calibrateCamera return):", rms)
    print("Mean per-view reprojection error (px):", mean_err)
    print("K (camera_matrix):\n", K)
    print("dist_coeffs [k1, k2, p1, p2, k3 ...]:\n", dist.ravel())

    save_yaml(args.out, K, dist, image_size, rms, per_view_errors, used_paths)
    print(f"[OK] Saved: {args.out}")


if __name__ == "__main__":
    main()
