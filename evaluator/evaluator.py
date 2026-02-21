import argparse
import json
import math
from dataclasses import dataclass, asdict
from typing import Optional, Tuple

import cv2
import numpy as np

# python eval_video.py --video run.mp4 --use_aruco_gt --aruco_dict DICT_4X4_50 --aruco_id 0
# python eval_video.py --video run.mp4

@dataclass
class EvalResult:
    frames_total: int
    frames_visible: int          # Tc in frames
    frames_tracked: int          # frames where px bbox exists (tau=1)
    frames_hit: int              # frames where visible & tracked (v & tau)
    acc_time: float              # criteria1 = Thit/Tc * 100
    mean_center: float           # criteria2 mean score over hit frames
    score_mul: float             # gating score
    params: dict


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def center_score_px(bbox_cx: float, bbox_cy: float, w: int, h: int, n_px: float) -> float:
    dx = bbox_cx - (w * 0.5)
    dy = bbox_cy - (h * 0.5)
    d = math.hypot(dx, dy)
    # piecewise linear: 100 inside N, decreases to 0 at 2N (adjustable)
    # You can change Dmax if you want.
    dmax = 2.0 * n_px
    if d <= n_px:
        return 100.0
    if d >= dmax:
        return 0.0
    return 100.0 * (1.0 - (d - n_px) / (dmax - n_px))


def detect_aruco_visible(frame_bgr: np.ndarray,
                         aruco_dict_name: str,
                         target_id: int) -> Tuple[bool, Optional[Tuple[float, float]]]:
    """
    Returns: (visible, (cx, cy)) for the marker center if found.
    """
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

    # Map string -> OpenCV aruco dict
    dict_map = {
        "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
        "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
        "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
        "DICT_6X6_250": cv2.aruco.DICT_6X6_250,
    }
    if aruco_dict_name not in dict_map:
        raise ValueError(f"Unsupported aruco dict: {aruco_dict_name}. Use one of {list(dict_map.keys())}")

    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_map[aruco_dict_name])
    detector_params = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(aruco_dict, detector_params)

    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return False, None

    ids = ids.flatten()
    for i, mid in enumerate(ids):
        if int(mid) == int(target_id):
            pts = corners[i].reshape(-1, 2)
            cx = float(np.mean(pts[:, 0]))
            cy = float(np.mean(pts[:, 1]))
            return True, (cx, cy)

    return False, None


def detect_px_bbox_from_overlay(frame_bgr: np.ndarray,
                                hsv_lower: Tuple[int, int, int],
                                hsv_upper: Tuple[int, int, int],
                                min_area_ratio: float = 0.001) -> Optional[Tuple[float, float, float, float]]:
    """
    Detect bbox drawn in overlay by color threshold (HSV).
    Returns bbox (x,y,w,h) in pixels if found else None.
    Assumes px draws a colored rectangle around target.
    """
    h, w = frame_bgr.shape[:2]
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(hsv, np.array(hsv_lower, dtype=np.uint8), np.array(hsv_upper, dtype=np.uint8))

    # Clean up
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, kernel, iterations=1)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    # Choose largest contour bbox
    best = None
    best_area = 0.0
    for c in contours:
        x, y, bw, bh = cv2.boundingRect(c)
        area = float(bw * bh)
        if area > best_area:
            best_area = area
            best = (float(x), float(y), float(bw), float(bh))

    if best is None:
        return None

    # Reject tiny boxes
    if best_area < (min_area_ratio * w * h):
        return None

    return best


def evaluate_video(
    video_path: str,
    use_aruco_gt: bool,
    aruco_dict: str,
    aruco_id: int,
    # overlay bbox color range (HSV)
    hsv_lower: Tuple[int, int, int],
    hsv_upper: Tuple[int, int, int],
    n_ratio: float,
    alpha: float,
    beta: float,
    max_frames: int = 0,
) -> EvalResult:
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open video: {video_path}")

    frames_total = 0
    frames_visible = 0
    frames_tracked = 0
    frames_hit = 0

    center_sum = 0.0
    center_cnt = 0

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        frames_total += 1
        if max_frames > 0 and frames_total > max_frames:
            break

        H, W = frame.shape[:2]
        n_px = max(1.0, min(W, H) * n_ratio)

        # v_t (GT visibility)
        if use_aruco_gt:
            visible, _ = detect_aruco_visible(frame, aruco_dict, aruco_id)
        else:
            # no GT: treat "visible" as always true (not recommended)
            visible = True

        # tau_t (tracked): bbox present in overlay
        bbox = detect_px_bbox_from_overlay(frame, hsv_lower, hsv_upper)
        tracked = bbox is not None

        if visible:
            frames_visible += 1
        if tracked:
            frames_tracked += 1

        if visible and tracked:
            frames_hit += 1
            x, y, bw, bh = bbox
            cx = x + 0.5 * bw
            cy = y + 0.5 * bh
            s = center_score_px(cx, cy, W, H, n_px)
            center_sum += s
            center_cnt += 1

    cap.release()

    # criteria1 (time)
    acc_time = 0.0
    if frames_visible > 0:
        acc_time = 100.0 * (frames_hit / frames_visible)

    # criteria2 (center)
    mean_center = (center_sum / center_cnt) if center_cnt > 0 else 0.0

    # multiplicative gating score
    score_mul = 0.0
    if frames_visible > 0 and center_cnt > 0:
        score_mul = 100.0 * ((acc_time / 100.0) ** alpha) * ((mean_center / 100.0) ** beta)

    return EvalResult(
        frames_total=frames_total,
        frames_visible=frames_visible,
        frames_tracked=frames_tracked,
        frames_hit=frames_hit,
        acc_time=acc_time,
        mean_center=mean_center,
        score_mul=score_mul,
        params={
            "video_path": video_path,
            "use_aruco_gt": use_aruco_gt,
            "aruco_dict": aruco_dict,
            "aruco_id": aruco_id,
            "hsv_lower": hsv_lower,
            "hsv_upper": hsv_upper,
            "n_ratio": n_ratio,
            "alpha": alpha,
            "beta": beta,
        },
    )


def parse_hsv_triplet(s: str) -> Tuple[int, int, int]:
    # "H,S,V" -> (H,S,V)
    parts = s.split(",")
    if len(parts) != 3:
        raise ValueError("HSV must be 'H,S,V'")
    return (int(parts[0]), int(parts[1]), int(parts[2]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)

    ap.add_argument("--use_aruco_gt", action="store_true",
                    help="If set, Tc uses ArUco visibility. Otherwise visible=True (not recommended).")
    ap.add_argument("--aruco_dict", default="DICT_4X4_50")
    ap.add_argument("--aruco_id", type=int, default=0)

    # Default bbox color range: "green-ish" overlay (you may need to tune)
    ap.add_argument("--hsv_lower", default="35,80,80")
    ap.add_argument("--hsv_upper", default="85,255,255")

    ap.add_argument("--n_ratio", type=float, default=0.05,
                    help="Threshold radius as ratio of min(W,H). 0.05=5%%")
    ap.add_argument("--alpha", type=float, default=1.0)
    ap.add_argument("--beta", type=float, default=1.0)

    ap.add_argument("--max_frames", type=int, default=0)
    ap.add_argument("--out_json", default="eval_result.json")

    args = ap.parse_args()

    hsv_lower = parse_hsv_triplet(args.hsv_lower)
    hsv_upper = parse_hsv_triplet(args.hsv_upper)

    r = evaluate_video(
        video_path=args.video,
        use_aruco_gt=args.use_aruco_gt,
        aruco_dict=args.aruco_dict,
        aruco_id=args.aruco_id,
        hsv_lower=hsv_lower,
        hsv_upper=hsv_upper,
        n_ratio=args.n_ratio,
        alpha=args.alpha,
        beta=args.beta,
        max_frames=args.max_frames,
    )

    print("=== RESULT ===")
    print(json.dumps(asdict(r), indent=2))

    with open(args.out_json, "w") as f:
        json.dump(asdict(r), f, indent=2)
    print(f"Saved: {args.out_json}")


if __name__ == "__main__":
    main()
