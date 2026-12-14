"""Render the window off screen and capture it with PrintWindow.

Never puts anything on the user's displays: the window sits at -20000,-20000,
has no taskbar button, and foreground is handed straight back.

    python -B tests\\shot.py out_dir WxH

PNGs land in out_dir; delete them after reading.
"""

from __future__ import annotations

import ctypes
import sys
import time
from ctypes import wintypes
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

user32 = ctypes.windll.user32
gdi32 = ctypes.windll.gdi32
user32.GetForegroundWindow.restype = wintypes.HWND


class BMI(ctypes.Structure):
    _fields_ = [("biSize", wintypes.DWORD), ("biWidth", wintypes.LONG), ("biHeight", wintypes.LONG),
                ("biPlanes", wintypes.WORD), ("biBitCount", wintypes.WORD), ("biCompression", wintypes.DWORD),
                ("biSizeImage", wintypes.DWORD), ("a", wintypes.LONG), ("b", wintypes.LONG),
                ("c", wintypes.DWORD), ("d", wintypes.DWORD)]


def capture(hwnd: int) -> Image.Image:
    rect = wintypes.RECT()
    user32.GetWindowRect(hwnd, ctypes.byref(rect))
    w, h = rect.right - rect.left, rect.bottom - rect.top
    hdc_win = user32.GetWindowDC(hwnd)
    hdc = gdi32.CreateCompatibleDC(hdc_win)
    bmp = gdi32.CreateCompatibleBitmap(hdc_win, w, h)
    gdi32.SelectObject(hdc, bmp)
    user32.PrintWindow(hwnd, hdc, 2)            # PW_RENDERFULLCONTENT
    bmi = BMI(ctypes.sizeof(BMI), w, -h, 1, 32, 0, 0, 0, 0, 0, 0)
    buf = (ctypes.c_ubyte * (w * h * 4))()
    gdi32.GetDIBits(hdc, bmp, 0, h, buf, ctypes.byref(bmi), 0)
    gdi32.DeleteObject(bmp)
    gdi32.DeleteDC(hdc)
    user32.ReleaseDC(hwnd, hdc_win)
    a = np.frombuffer(buf, np.uint8).reshape(h, w, 4)[:, :, 2::-1]
    return Image.fromarray(np.ascontiguousarray(a))


def pump(app, seconds: float) -> None:
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        app.update()
        time.sleep(0.01)


def wait_frames(app, n: int, limit: float = 20) -> None:
    end = time.perf_counter() + limit
    while time.perf_counter() < end and not (app.pipe and getattr(app.pipe, "frame_no", 0) >= n):
        pump(app, 0.1)


def main() -> None:
    out = Path(sys.argv[1])
    size = sys.argv[2] if len(sys.argv) > 2 else "1256x844"
    out.mkdir(parents=True, exist_ok=True)
    prev = user32.GetForegroundWindow()
    from fpvview.gui import App
    app = App(offscreen_size=size)     # never mapped on screen, not even for a frame
    app.update()
    if prev:
        user32.SetForegroundWindow(prev)
    hwnd = int(app.wm_frame(), 16)

    def shot(tag):
        app.update()
        p = out / f"{size}_{tag}.png"
        capture(hwnd).save(p)
        print("shot", p.name, flush=True)

    try:
        pump(app, 0.5)
        shot("idle")
        app.on_go()                      # Bridge: none plugged in here
        pump(app, 2)
        shot("no_bridge")
        app.source.set("Video demo PAL")
        app._on_source()
        app.on_go()
        wait_frames(app, 60)
        pump(app, 1.5)
        shot("demo_pal")
        print("status:", app.status.get(), flush=True)
        app.source.set("SDR demo")
        app._on_source()
        app.on_go()
        pump(app, 4)
        shot("sdr_demo")
        print("status:", app.status.get(), flush=True)
    finally:
        app.on_close()


if __name__ == "__main__":
    main()
