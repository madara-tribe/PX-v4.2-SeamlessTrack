#!/usr/bin/env python3
"""
Grid-search PD gains (Ke_gain, Kd_gain) for smooth servo motion.

Assumptions:
- bbox center sequence is fixed (no feedback from servo into bbox position)
- yawErrFromPixels is approximated by a linear pixel->deg scale
"""

import csv
import math

# ---------------------------------------------------------
# Parameters you can tweak
# ---------------------------------------------------------

# bbox center trajectory (cx values per frame)
BBOX_CENTERS = [850, 900, 950, 980, 1200, 990, 920, 850]

IMG_WIDTH = 1920
IMG_HEIGHT = 1080
IMAGE_CENTER = 960  # target_x = image center (for simulation)
PIX_TO_DEG = 0.05  # deg per pixel (linear approximation of yawErrFromPixels)
MAX_STEP = 5.0  # max delta_deg per frame
SERVO_CENTER_DEG = 90.0  # center servo angle
SERVO_MIN_DEG = 0.0
SERVO_MAX_DEG = 180.0

# search range for gains
KE_VALUES = [i / 10.0 for i in range(1, 11)]  # 0.1, 0.2, ..., 1.0
KD_VALUES = [i / 10.0 for i in range(1, 11)]


# ---------------------------------------------------------
# Core simulation
# ---------------------------------------------------------


def simulate_one_gain(
    Ke_gain,
    Kd_gain,
    yaw_deg_init=0.0,
    prev_err_deg_init=0.0,
    servo_init=SERVO_CENTER_DEG,
):
    """
    Simulate one sequence of frames for given Ke/Kd.
    Returns:
        records: list of dicts (one per frame)
    """
    yaw_deg_ = yaw_deg_init
    prev_err_deg_ = prev_err_deg_init
    servo_x_deg_ = servo_init

    records = []

    for frame, cx in enumerate(BBOX_CENTERS):
        # pixel error relative to center
        err_px = cx - IMAGE_CENTER
        # approximate yaw error in degrees
        err_deg = err_px * PIX_TO_DEG
        yaw_rad = err_deg * math.pi / 180.0

        # D term: change of error
        d_err_deg = err_deg - prev_err_deg_

        # PD controller (incremental)
        delta_deg_raw = Ke_gain * err_deg + Kd_gain * d_err_deg

        # clamp per-step
        if delta_deg_raw > MAX_STEP:
            delta_deg = MAX_STEP
        elif delta_deg_raw < -MAX_STEP:
            delta_deg = -MAX_STEP
        else:
            delta_deg = delta_deg_raw

        # integrate to get yaw_deg_ and servo angle
        yaw_deg_ += delta_deg
        servo_x_deg_ = SERVO_CENTER_DEG + yaw_deg_
        # clamp servo physically
        if servo_x_deg_ < SERVO_MIN_DEG:
            servo_x_deg_ = SERVO_MIN_DEG
        elif servo_x_deg_ > SERVO_MAX_DEG:
            servo_x_deg_ = SERVO_MAX_DEG

        records.append(
            {
                "frame": frame,
                "cx": cx,
                "err_px": err_px,
                "err_deg": err_deg,
                "yaw_rad": yaw_rad,
                "prev_err_deg_": prev_err_deg_,
                "d_err_deg": d_err_deg,
                "delta_deg_raw": delta_deg_raw,
                "delta_deg": delta_deg,
                "yaw_deg_": yaw_deg_,
                "servo_x_deg_": servo_x_deg_,
            }
        )

        # update for next frame
        prev_err_deg_ = err_deg

    return records


def evaluate_smoothness(records):
    """
    Compute a "smoothness" score and total movement from a record sequence.
    Lower smooth_cost = smoother.
    """
    servo_seq = [r["servo_x_deg_"] for r in records]
    if len(servo_seq) < 2:
        return 0.0, 0.0

    diffs = [servo_seq[i + 1] - servo_seq[i] for i in range(len(servo_seq) - 1)]
    smooth_cost = sum(d * d for d in diffs)  # smaller is smoother
    total_move = sum(abs(d) for d in diffs)  # how much it moved overall
    return smooth_cost, total_move


# ---------------------------------------------------------
# Grid search for best gains
# ---------------------------------------------------------


def search_best_gains():
    results = []
    for Ke in KE_VALUES:
        for Kd in KD_VALUES:
            recs = simulate_one_gain(Ke, Kd)
            smooth_cost, total_move = evaluate_smoothness(recs)
            results.append(
                {
                    "Ke": Ke,
                    "Kd": Kd,
                    "smooth_cost": smooth_cost,
                    "total_move": total_move,
                    "records": recs,
                }
            )

    # 排他条件:
    # - total_move が小さすぎる (ほぼ動いていない) 組み合わせは除外
    MIN_MOVE = 1.0
    filtered = [r for r in results if r["total_move"] > MIN_MOVE]

    # smooth_cost が小さい順にソート
    filtered.sort(key=lambda r: r["smooth_cost"])

    # 上位候補を10件くらい表示
    print("Top candidate gains (smooth & still moving):")
    print("Ke\tKd\tsmooth_cost\ttotal_move")
    for r in filtered[:10]:
        print(
            f"{r['Ke']:.1f}\t{r['Kd']:.1f}\t{r['smooth_cost']:.4f}\t{r['total_move']:.4f}"
        )

    return filtered


# ---------------------------------------------------------
# Plot servo_x_deg_ curves for some gains, and SAVE the figure
# ---------------------------------------------------------


def plot_example_curves(candidates, out_path="servo_angle_vs_frame.png"):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skipping plots.")
        return

    # pick a few interesting gain sets:
    # - the best one (if exists)
    # - some larger gains to compare
    gain_sets = []
    if candidates:
        best = candidates[0]
        gain_sets.append((best["Ke"], best["Kd"]))

    gain_sets.extend(
        [
            (0.1, 0.1),
            (0.5, 0.5),
            (1.0, 0.1),
        ]
    )

    # remove duplicates
    gain_sets = list(dict.fromkeys(gain_sets))

    plt.figure()
    for Ke, Kd in gain_sets:
        recs = simulate_one_gain(Ke, Kd)
        frames = [r["frame"] for r in recs]
        servo = [r["servo_x_deg_"] for r in recs]
        plt.plot(frames, servo, marker="o", label=f"Ke={Ke}, Kd={Kd}")

    plt.xlabel("frame")
    plt.ylabel("servo_x_deg_")
    plt.title("Servo angle vs frame for different gains")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()

    # ★ save figure to file
    plt.savefig(out_path)
    print(f"Saved plot to {out_path}")

    # If you still want to see it interactively, uncomment:
    # plt.show()


# ---------------------------------------------------------
# Main
# ---------------------------------------------------------

if __name__ == "__main__":
    candidates = search_best_gains()

    if candidates:
        best = candidates[0]
        Ke_best = best["Ke"]
        Kd_best = best["Kd"]
        smooth_best = best["smooth_cost"]
        move_best = best["total_move"]

        print(
            "\nBest candidate (for this metric): Ke=%.1f, Kd=%.1f" % (Ke_best, Kd_best)
        )

        # 1) Save per-frame data for the best candidate
        with open("best_gain_simulation.csv", "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(best["records"][0].keys()))
            writer.writeheader()
            writer.writerows(best["records"])
        print("Wrote per-frame data to best_gain_simulation.csv")

        # 2) Save best gain parameters to a small CSV
        with open("best_gain_params.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["Ke", "Kd", "smooth_cost", "total_move"])
            writer.writerow([Ke_best, Kd_best, smooth_best, move_best])
        print("Wrote best gain parameters to best_gain_params.csv")

    # 3) Plot and SAVE servo angle curves for some gains
    plot_example_curves(candidates, out_path="servo_angle_vs_frame.png")
