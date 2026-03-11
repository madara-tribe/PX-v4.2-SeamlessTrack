#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Minimal GUI camera capture (OpenCV + Tkinter, Pillow)
- Specify camera "path" (Linux: /dev/video0, Windows/macOS: 0/1/2..., or RTSP/HTTP URL)
- Live preview (safely downscaled to fit; no zero-size resize issues)
- Save image by button or keys: Enter / Space
"""

import datetime as dt
import pathlib
import platform
import re
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import cv2
from PIL import Image, ImageTk


# ---------- helpers ----------
def parse_camera_source(text: str):
    """
    Return either an int index or a string to pass to cv2.VideoCapture.
    - "0", "1" -> 0, 1
    - "/dev/video2" -> 2 (uses V4L2 backend)
    - anything else -> return as string (URL/file path)
    """
    if text is None or text == "":
        return 0
    t = text.strip()
    if re.fullmatch(r"\d+", t):
        return int(t)
    m = re.fullmatch(r"/dev/video(\d+)", t)
    if m:
        return int(m.group(1))
    return t  # URL / file path


def now_ts():
    return dt.datetime.now().strftime("%Y%m%d_%H%M%S")


# ---------- app ----------
class SimpleCamApp:
    def __init__(self, master, camera="0", out_dir="./captures", prefix="img"):
        self.root = master
        self.root.title("Simple Camera Capture")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        # state
        self.cap = None
        self.running = False
        self.frame_bgr = None
        self.counter = 1

        # vars
        self.var_cam = tk.StringVar(value=str(camera))
        self.var_dir = tk.StringVar(value=str(pathlib.Path(out_dir).resolve()))
        self.var_prefix = tk.StringVar(value=prefix)
        self.var_status = tk.StringVar(value="Ready")

        # UI: top controls (camera path, folder, buttons)
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")

        ttk.Label(top, text="Camera path/index/URL:").grid(row=0, column=0, sticky="w")
        e_cam = ttk.Entry(top, textvariable=self.var_cam, width=28)
        e_cam.grid(row=0, column=1, sticky="w", padx=(4, 12))

        ttk.Label(top, text="Save folder:").grid(row=0, column=2, sticky="e")
        e_dir = ttk.Entry(top, textvariable=self.var_dir, width=32)
        e_dir.grid(row=0, column=3, sticky="we", padx=(4, 4))
        ttk.Button(top, text="Browse…", command=self.choose_folder).grid(
            row=0, column=4, sticky="w"
        )
        top.grid_columnconfigure(3, weight=1)

        ttk.Label(top, text="Prefix:").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(top, textvariable=self.var_prefix, width=10).grid(
            row=1, column=1, sticky="w", padx=(4, 12), pady=(6, 0)
        )
        ttk.Button(top, text="Open Camera", command=self.open_camera).grid(
            row=1, column=2, padx=(0, 6), pady=(6, 0)
        )
        ttk.Button(top, text="Close", command=self.close_camera).grid(
            row=1, column=3, sticky="w", pady=(6, 0)
        )
        ttk.Button(top, text="Capture (Enter/Space)", command=self.save_frame).grid(
            row=1, column=4, pady=(6, 0)
        )

        # preview
        self.preview = ttk.Label(self.root, text="(preview)")
        self.preview.pack(fill="both", expand=True, padx=8, pady=(6, 0))

        # status
        ttk.Label(self.root, textvariable=self.var_status, anchor="w").pack(
            fill="x", padx=8, pady=(0, 8)
        )

        # key bindings
        self.root.bind("<Return>", lambda e: self.save_frame())
        self.root.bind("<space>", lambda e: self.save_frame())
        self.root.bind("<Escape>", lambda e: self.on_close())
        self.root.bind("q", lambda e: self.on_close())

    # -------- camera control --------
    def open_camera(self):
        if self.running:
            return
        src = parse_camera_source(self.var_cam.get())

        # pick backend by OS when src is an integer index
        backend = cv2.CAP_ANY
        if isinstance(src, int):
            if platform.system() == "Windows":
                backend = cv2.CAP_DSHOW
            elif platform.system() == "Darwin":
                backend = cv2.CAP_AVFOUNDATION
            else:
                backend = cv2.CAP_V4L2

        self.cap = (
            cv2.VideoCapture(src, backend)
            if isinstance(src, int)
            else cv2.VideoCapture(src)
        )
        if not self.cap or not self.cap.isOpened():
            messagebox.showerror(
                "Camera", f"Failed to open camera: {self.var_cam.get()}"
            )
            self.cap = None
            return

        # Try a reasonable preview size (best-effort). Keep it simple.
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

        self.running = True
        self.var_status.set(f"Camera opened: {self.var_cam.get()}")
        self.update_loop()

    def close_camera(self):
        self.running = False
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None
        self.preview.configure(image="", text="(preview)")
        self.var_status.set("Camera closed.")

    # -------- preview/update loop --------
    def update_loop(self):
        if not self.running or self.cap is None:
            return
        ok, frame = self.cap.read()
        if not ok:
            self.var_status.set("Frame read failed.")
            self.root.after(50, self.update_loop)
            return

        self.frame_bgr = frame

        # Convert and safely downscale to a fixed max size (avoid zero-size resize bugs)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        max_w, max_h = 960, 720
        scale = min(max_w / max(w, 1), max_h / max(h, 1), 1.0)
        if scale < 1.0:
            new_w = max(1, int(w * scale))
            new_h = max(1, int(h * scale))
            rgb = cv2.resize(rgb, (new_w, new_h), interpolation=cv2.INTER_AREA)

        imgtk = ImageTk.PhotoImage(Image.fromarray(rgb))
        self.preview.imgtk = imgtk  # keep reference
        self.preview.configure(image=imgtk)

        self.root.after(30, self.update_loop)  # ~33 fps

    # -------- saving --------
    def save_frame(self):
        if self.frame_bgr is None:
            self.var_status.set("No frame to save yet.")
            return
        out_dir = pathlib.Path(self.var_dir.get()).expanduser()
        out_dir.mkdir(parents=True, exist_ok=True)
        prefix = self.var_prefix.get().strip() or "img"
        name = f"{prefix}_{now_ts()}_{self.counter:04d}.png"
        path = out_dir / name
        ok = cv2.imwrite(str(path), self.frame_bgr)
        if ok:
            self.counter += 1
            self.var_status.set(f"Saved: {path}")
        else:
            messagebox.showerror("Save failed", f"Could not write:\n{path}")

    # -------- ui helpers --------
    def choose_folder(self):
        d = filedialog.askdirectory(initialdir=self.var_dir.get())
        if d:
            self.var_dir.set(d)

    def on_close(self):
        self.close_camera()
        self.root.destroy()


# ---------- main ----------
def main():
    import argparse

    ap = argparse.ArgumentParser(description="Simple GUI camera capture")
    ap.add_argument(
        "--camera",
        "-c",
        default="0",
        help="Camera path/index/URL (e.g., 0, /dev/video2, rtsp://...)",
    )
    ap.add_argument("--out", "-o", default="./captures", help="Save folder")
    ap.add_argument("--prefix", "-p", default="img", help="Filename prefix")
    args = ap.parse_args()

    root = tk.Tk()
    root.geometry("1000x780")
    app = SimpleCamApp(root, camera=args.camera, out_dir=args.out, prefix=args.prefix)
    root.mainloop()


if __name__ == "__main__":
    main()
