#!/usr/bin/env python3
import time
import tkinter as tk
from tkinter import messagebox

# Telemetrix client
from telemetrix import telemetrix

# === Settings (edit here) ===
COM_PORT = "/dev/ttyACM0"  # e.g. "/dev/ttyACM0", "COM3", "/dev/cu.usbmodem*"
SERVO_PIN = 9  # SG90 signal wire on D9
INVERT_ANGLE = False  # True if your horn motion feels reversed
NEUTRAL_DEG = 90.0  # For 360° servos: ~90 is STOP (≈1500 µs). Tweak if it creeps.

board = None


def open_board():
    global board
    try:
        # Explicit port selection per your request
        board = telemetrix.Telemetrix(com_port=COM_PORT)
        # Attach servo to D9 (you can also set min/max pulse if needed)
        board.set_pin_mode_servo(SERVO_PIN)
        time.sleep(0.5)  # small settle
        go_center()
        print(f"Connected to {COM_PORT} via Telemetrix, servo on D{SERVO_PIN}")
    except Exception as e:
        messagebox.showerror(
            "Connection Error", f"Could not open Telemetrix on {COM_PORT}:\n{e}"
        )
        board = None


def send_angle_value(angle_deg: float):
    """Write angle (0..180) to servo via Telemetrix. PC-side inversion if enabled."""
    if board is None:
        return
    if INVERT_ANGLE:
        angle_deg = 180.0 - float(angle_deg)
    angle_deg = max(0.0, min(180.0, float(angle_deg)))
    board.servo_write(SERVO_PIN, int(round(angle_deg)))
    print(f"Sent angle(deg): {int(round(angle_deg))}")


def on_slider(value):
    try:
        send_angle_value(float(value))
    except ValueError:
        pass


def go_center():
    slider.set(NEUTRAL_DEG)
    send_angle_value(NEUTRAL_DEG)


def nudge(delta: float):
    cur = float(slider.get())
    newv = max(0.0, min(180.0, cur + delta))
    slider.set(newv)
    send_angle_value(newv)


def on_close():
    global board
    try:
        if board is not None:
            board.shutdown()
            print("Telemetrix shutdown.")
    except Exception as e:
        print(f"Shutdown error: {e}")
    root.destroy()


# === Tkinter GUI ===
root = tk.Tk()
root.title("SG90 Single Servo Calibrate (Telemetrix D9)")
root.geometry("360x160")

slider = tk.Scale(
    root,
    from_=0.0,
    to=180.0,
    resolution=1.0,
    orient="horizontal",
    command=on_slider,
    label="Angle (deg)",
)
slider.set(NEUTRAL_DEG)
slider.pack(fill="x", padx=16, pady=(10, 8))

btn_row = tk.Frame(root)
btn_row.pack(fill="x", padx=16, pady=(0, 8))

tk.Button(btn_row, text="◀ -1°", command=lambda: nudge(-1.0), width=8).pack(
    side="left", padx=4
)
tk.Button(btn_row, text="Center", command=go_center, width=8).pack(side="left", padx=4)
tk.Button(btn_row, text="+1° ▶", command=lambda: nudge(+1.0), width=8).pack(
    side="left", padx=4
)

root.protocol("WM_DELETE_WINDOW", on_close)

open_board()
root.mainloop()
