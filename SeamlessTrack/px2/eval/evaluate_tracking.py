#!/usr/bin/env python3
"""
PX Tracking Evaluator
Usage:
  # CSV only
  python3 evaluate_tracking.py --csv detect_20250305_120000.csv

  # CSV + video (opens video at lost frames for visual check)
  python3 evaluate_tracking.py --csv detect_20250305_120000.csv --video detect_20250305_120000.mp4

  # Change pass/fail thresholds
  python3 evaluate_tracking.py --csv detect_20250305_120000.csv \
    --thresh_det_rate 0.8 --thresh_lost 2 --thresh_norm_dist 0.15
"""

import argparse
import csv
import os
import sys
import numpy as np
import matplotlib.pyplot as plt

# ────────────────────────────────────────────────────────────
#  Load CSV
# ────────────────────────────────────────────────────────────
REQUIRED_COLS = [
    "frame_id", "timestamp_ms", "detected",
    "bbox_cx", "bbox_cy", "img_cx", "img_cy",
    "distance_px", "norm_distance",
    "servo_x_deg", "servo_y_deg",
]

def _safe_float(val, fallback: float = 0.0) -> float:
    """None や空文字を安全に float へ変換する。変換不可なら fallback を返す。"""
    if val is None or str(val).strip() == "":
        return fallback
    try:
        return float(val)
    except (ValueError, TypeError):
        return fallback

def load_csv(path: str) -> list[dict]:
    rows = []
    skipped = 0
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for i, row in enumerate(reader, start=2):   # start=2: ヘッダが1行目
            # 必須列のどれかが欠けている行はスキップ
            if any(row.get(col) is None for col in REQUIRED_COLS):
                print(f"  [WARN] row {i}: incomplete columns, skipped. "
                      f"(raw: {dict(row)})")
                skipped += 1
                continue
            rows.append({
                "frame_id":     int(_safe_float(row["frame_id"])),
                "timestamp_ms": int(_safe_float(row["timestamp_ms"])),
                "detected":     int(_safe_float(row["detected"])) == 1,
                "bbox_cx":      _safe_float(row["bbox_cx"]),
                "bbox_cy":      _safe_float(row["bbox_cy"]),
                "img_cx":       _safe_float(row["img_cx"]),
                "img_cy":       _safe_float(row["img_cy"]),
                "distance_px":  _safe_float(row["distance_px"]),
                "norm_distance":_safe_float(row["norm_distance"]),
                "servo_x_deg":  _safe_float(row["servo_x_deg"]),
                "servo_y_deg":  _safe_float(row["servo_y_deg"]),
            })
    if skipped:
        print(f"  [WARN] {skipped} incomplete row(s) skipped.")
    return rows


# ────────────────────────────────────────────────────────────
#  Criteria 1: Tracking accuracy
# ────────────────────────────────────────────────────────────
def eval_criteria1(rows: list[dict]) -> dict:
    total    = len(rows)
    detected = sum(1 for r in rows if r["detected"])
    det_rate = detected / max(total, 1)

    # streak & lost count
    lost_count = 0
    max_streak = 0
    streaks    = []
    streak     = 0
    prev_det   = False

    for r in rows:
        if r["detected"]:
            streak += 1
        else:
            if prev_det:
                streaks.append(streak)
                lost_count += 1
            streak = 0
        prev_det = r["detected"]
    if streak > 0:
        streaks.append(streak)

    max_streak = max(streaks, default=0)
    avg_streak = float(np.mean(streaks)) if streaks else 0.0

    # lost frame ids (for video jump)
    lost_frame_ids = [
        rows[i]["frame_id"]
        for i in range(1, len(rows))
        if rows[i-1]["detected"] and not rows[i]["detected"]
    ]

    return {
        "total":          total,
        "detected":       detected,
        "det_rate":       det_rate,
        "lost_count":     lost_count,
        "max_streak":     max_streak,
        "avg_streak":     avg_streak,
        "lost_frame_ids": lost_frame_ids,
    }


# ────────────────────────────────────────────────────────────
#  Success rate
# ────────────────────────────────────────────────────────────
def calc_success_rate(rows: list[dict], th: float) -> dict:
    """
    success = detected かつ distance_px < th のフレーム
    - frame_success_rate : 全フレームに対する割合
    - det_success_rate   : 検出フレームに対する割合
                          (「検出できたが外れていた」を分離して見たい時)
    """
    total   = len(rows)
    det     = sum(1 for r in rows if r["detected"])
    success = sum(1 for r in rows if r["detected"] and r["distance_px"] < th)

    return {
        "success_frames":    success,
        "frame_success_rate":  success / max(total, 1),   # 全フレーム基準
        "det_success_rate":    success / max(det, 1),     # 検出フレーム基準
    }


# ────────────────────────────────────────────────────────────
#  Criteria 2: Centering accuracy
# ────────────────────────────────────────────────────────────
def calc_centering_acc(diff: float, th: float, D: float) -> float:
    """
    二乗減衰による精度計算。
      diff < th       : acc = 100  (閾値内は満点)
      th <= diff <= D : acc = 100 * (1 - ((diff - th) / (D - th))^2)
      diff > D        : acc = 0    (クリップ)

    th のデフォルト = D * 0.03  (対角線の3%以内なら満点)
    D  = sqrt(width^2 + height^2)  (画像対角線長)

    二乗減衰の特性:
      中間付近はゆるく落ちる → 少しズレても極端に低くならない
      D付近では急激に0へ   → 大きなズレは厳しく評価
    """
    if diff < th:
        return 100.0
    if D <= th:
        return 0.0
    ratio = (diff - th) / (D - th)
    return max(0.0, 100.0 * (1.0 - ratio ** 2))


def eval_criteria2(rows: list[dict], th: float, D: float) -> dict:
    dists = [r["distance_px"]  for r in rows if r["detected"]]
    norms = [r["norm_distance"] for r in rows if r["detected"]]
    if not dists:
        return {"mean": 0, "median": 0, "std": 0, "max": 0,
                "p90": 0, "mean_norm": 0, "mean_acc": 0,
                "th": th, "D": D}

    acc_list = [calc_centering_acc(d, th, D) for d in dists]

    return {
        "mean":      float(np.mean(dists)),
        "median":    float(np.median(dists)),
        "std":       float(np.std(dists)),
        "max":       float(np.max(dists)),
        "p90":       float(np.percentile(dists, 90)),
        "mean_norm": float(np.mean(norms)),
        "mean_acc":  float(np.mean(acc_list)),   # ★ 0~100 の精度スコア
        "acc_list":  acc_list,                   # フレームごとの精度 (プロット用)
        "th":        th,
        "D":         D,
    }


# ────────────────────────────────────────────────────────────
#  Pass / Fail
# ────────────────────────────────────────────────────────────
def judge(c1: dict, c2: dict, sr: dict,
          thresh_det_rate: float,
          thresh_lost: int,
          thresh_norm_dist: float,
          thresh_acc: float) -> dict:
    p1 = (c1["det_rate"]   >= thresh_det_rate and
          c1["lost_count"] <= thresh_lost)
    p2 = c2["mean_acc"] >= thresh_acc
    return {"criteria1": p1, "criteria2": p2, "overall": p1 and p2}


# ────────────────────────────────────────────────────────────
#  Plot
# ────────────────────────────────────────────────────────────
def plot_all(rows: list[dict], c1: dict, c2: dict, sr: dict,
             out_dir: str, stem: str):
    frames   = [r["frame_id"]     for r in rows]
    detected = [1 if r["detected"] else 0 for r in rows]
    det_rows = [r for r in rows if r["detected"]]

    fig, axes = plt.subplots(4, 1, figsize=(14, 14))
    fig.suptitle(f"PX Tracking Evaluation — {stem}", fontsize=13)

    # ── [1] Criteria 1: detection timeline ──
    ax = axes[0]
    ax.fill_between(frames, detected, step="mid", alpha=0.6,
                    color="steelblue", label="Detected")
    for fid in c1["lost_frame_ids"]:
        ax.axvline(fid, color="red", linewidth=0.8, alpha=0.7)
    ax.set_yticks([0, 1])
    ax.set_yticklabels(["Lost", "Tracked"])
    ax.set_xlabel("Frame")
    ax.set_title(f"Criteria 1 — Detection Timeline  "
                 f"(rate={c1['det_rate']*100:.1f}%  lost={c1['lost_count']}  "
                 f"frame_success={sr['frame_success_rate']*100:.1f}%)")
    ax.legend()

    # ── [2] Criteria 2: distance time series ──
    ax = axes[1]
    if det_rows:
        ax.plot([r["frame_id"] for r in det_rows],
                [r["distance_px"] for r in det_rows],
                color="tomato", linewidth=0.8, label="distance_px")
        ax.axhline(c2["mean"], color="navy", linestyle="--",
                   label=f"mean={c2['mean']:.1f}px")
        ax.axhline(c2["th"],   color="green", linestyle=":",
                   label=f"th={c2['th']:.1f}px (perfect zone)")
        ax.axhline(c2["p90"],  color="orange", linestyle=":",
                   label=f"p90={c2['p90']:.1f}px")
    ax.set_xlabel("Frame")
    ax.set_ylabel("Distance (px)")
    ax.set_title(f"Criteria 2 — BBox-Center Distance")
    ax.legend()

    # ── [3] Criteria 2: accuracy time series (二乗減衰) ──
    ax = axes[2]
    if det_rows and c2["acc_list"]:
        ax.plot([r["frame_id"] for r in det_rows],
                c2["acc_list"],
                color="mediumseagreen", linewidth=0.8, label="centering acc")
        ax.axhline(c2["mean_acc"], color="navy", linestyle="--",
                   label=f"mean_acc={c2['mean_acc']:.1f}")
        ax.axhline(100, color="green", linestyle=":", alpha=0.4)
    ax.set_ylim(0, 105)
    ax.set_xlabel("Frame")
    ax.set_ylabel("Accuracy (0–100)")
    ax.set_title(f"Criteria 2 — Centering Accuracy (quadratic decay, "
                 f"th={c2['th']:.0f}px=perfect, D={c2['D']:.0f}px=zero)  "
                 f"mean={c2['mean_acc']:.1f}")
    ax.legend()

    # ── [4] Criteria 2: scatter ──
    ax = axes[3]
    if det_rows:
        img_cx = det_rows[0]["img_cx"]
        img_cy = det_rows[0]["img_cy"]
        sc = ax.scatter([r["bbox_cx"] for r in det_rows],
                        [r["bbox_cy"] for r in det_rows],
                        c=c2["acc_list"], cmap="RdYlGn",
                        vmin=0, vmax=100,
                        s=6, alpha=0.6, label="bbox center")
        plt.colorbar(sc, ax=ax, label="centering acc")
        ax.scatter([img_cx], [img_cy], s=150, color="navy",
                   marker="+", zorder=5, label="image center")
        # 満点圏を円で表示
        circle = plt.Circle((img_cx, img_cy), c2["th"],
                             fill=False, color="green",
                             linewidth=1.2, linestyle="--",
                             label=f"perfect zone (th={c2['th']:.0f}px)")
        ax.add_patch(circle)
    ax.set_xlabel("x (px)")
    ax.set_ylabel("y (px)")
    ax.set_title("Criteria 2 — BBox Center Scatter (color=acc)")
    ax.legend()
    ax.invert_yaxis()
    ax.set_aspect("equal", adjustable="datalim")

    plt.tight_layout()
    out = os.path.join(out_dir, f"{stem}_eval.png")
    plt.savefig(out, dpi=120)
    plt.close()
    print(f"  Plot saved: {out}")


# ────────────────────────────────────────────────────────────
#  Report
# ────────────────────────────────────────────────────────────
def print_report(c1: dict, c2: dict, sr: dict, verdict: dict,
                 thresh: dict, out_dir: str, stem: str):
    c1_pass = "PASS ✅" if verdict["criteria1"] else "FAIL ❌"
    c2_pass = "PASS ✅" if verdict["criteria2"] else "FAIL ❌"
    ov_pass = "PASS ✅" if verdict["overall"]   else "FAIL ❌"

    lines = [
        "=" * 52,
        "   PX Tracking Evaluation Report",
        "=" * 52,
        "",
        f"── Criteria 1: Tracking Accuracy ── {c1_pass}",
        f"   Total frames         : {c1['total']}",
        f"   Detected frames      : {c1['detected']}",
        f"   Detection rate       : {c1['det_rate']*100:.1f} %"
        f"  (thresh >= {thresh['det_rate']*100:.0f}%)",
        f"   Lost count           : {c1['lost_count']}"
        f"  (thresh <= {thresh['lost']})",
        f"   Max streak           : {c1['max_streak']} frames",
        f"   Avg streak           : {c1['avg_streak']:.1f} frames",
        "",
        f"── Success Rate ────────────────────────────────",
        f"   Success frames       : {sr['success_frames']}",
        f"   Frame success rate   : {sr['frame_success_rate']*100:.1f} %"
        f"  (detected & dist < th)",
        f"   Det.  success rate   : {sr['det_success_rate']*100:.1f} %"
        f"  (detected frames only)",
        "",
        f"── Criteria 2: Centering Accuracy ── {c2_pass}",
        f"   Acc threshold (th)   : {c2['th']:.1f} px  (diag * 0.03)",
        f"   Diagonal (D)         : {c2['D']:.1f} px",
        f"   Mean centering acc   : {c2['mean_acc']:.1f} / 100"
        f"  (thresh >= {thresh['acc']:.0f})",
        f"   Mean distance        : {c2['mean']:.1f} px",
        f"   Median distance      : {c2['median']:.1f} px",
        f"   Std deviation        : {c2['std']:.1f} px",
        f"   Max distance         : {c2['max']:.1f} px",
        f"   90th percentile      : {c2['p90']:.1f} px",
        f"   Normalized mean      : {c2['mean_norm']:.4f}",
        "",
        "=" * 52,
        f"   Overall Result  : {ov_pass}",
        "=" * 52,
    ]
    text = "\n".join(lines)
    print(text)

    out = os.path.join(out_dir, f"{stem}_report.txt")
    with open(out, "w") as f:
        f.write(text + "\n")
    print(f"  Report saved: {out}")


# ────────────────────────────────────────────────────────────
#  Main
# ────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="PX Tracking Evaluator")
    parser.add_argument("--csv",   required=True, help="CSV log path")
    parser.add_argument("--out",   default=None,  help="Output directory (default: same as csv)")
    parser.add_argument("--thresh_det_rate",  type=float, default=0.8,
                        help="Criteria1: min detection rate (default 0.8)/ Criteria1: 検出率の最低ライン")
    parser.add_argument("--thresh_lost",      type=int,   default=2,
                        help="Criteria1: max lost count (default 2)/ Criteria1: 最大ロスト回数")
    parser.add_argument("--thresh_acc",       type=float, default=60.0,
                        help="Criteria2: min mean centering accuracy 0-100 (default 60)/ Criteria2: 精度スコアの最低ライン (0–100)")
    args = parser.parse_args()

    if not os.path.exists(args.csv):
        sys.exit(f"[ERROR] CSV not found: {args.csv}")

    out_dir = args.out or os.path.dirname(os.path.abspath(args.csv))
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(args.csv))[0]

    thresh = {
        "det_rate": args.thresh_det_rate,
        "lost":     args.thresh_lost,
        "acc":      args.thresh_acc,
    }

    # ── load ──
    rows = load_csv(args.csv)
    print(f"[INFO] Loaded {len(rows)} rows from {args.csv}")

    # ── D と th を CSV の img_cx/img_cy から算出 ──
    img_cx = rows[0]["img_cx"] if rows else 960.0
    img_cy = rows[0]["img_cy"] if rows else 540.0
    W = img_cx * 2.0
    H = img_cy * 2.0
    D  = float(np.sqrt(W**2 + H**2))
    th = D * 0.03
    print(f"[INFO] Image={W:.0f}x{H:.0f}  Diagonal D={D:.1f}px  Acc-th={th:.1f}px")

    # ── evaluate ──
    c1      = eval_criteria1(rows)
    c2      = eval_criteria2(rows, th=th, D=D)
    sr      = calc_success_rate(rows, th=th)
    verdict = judge(c1, c2, sr,
                    thresh["det_rate"],
                    thresh["lost"],
                    thresh_norm_dist=0.0,   # unused (kept for signature)
                    thresh_acc=thresh["acc"])

    # ── output ──
    print_report(c1, c2, sr, verdict, thresh, out_dir, stem)
    plot_all(rows, c1, c2, sr, out_dir, stem)

    

if __name__ == "__main__":
    main()
