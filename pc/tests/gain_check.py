"""I/Q level against C5 gain index in SDR mode (hardware, console only).

    python -B tests\\gain_check.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import proto                     # noqa: E402
from fpvview.usb_link import Bridge           # noqa: E402

SEXT = (np.arange(16) ^ 8) - 8


def level(b: Bridge, secs: float = 1.5):
    xs, t0 = [], time.time()
    while time.time() - t0 < secs:
        d = b.read(200)
        if d:
            for off in range(0, len(d), proto.BLOCK_BYTES):
                h = proto.parse_header(d[off:off + proto.BLOCK_BYTES])
                if h and h.mode == proto.MODE_RI8:
                    xs.append(np.frombuffer(d, np.uint8, h.payload_bytes, off + proto.HEADER_BYTES))
    b.status()
    x = np.concatenate(xs)
    i, q = SEXT[x >> 4], SEXT[x & 15]
    clip = float(((i == -8) | (i == 7) | (q == -8) | (q == 7)).mean())
    return float(i.std()), float(q.std()), float(i.mean()), float(q.mean()), clip


def main() -> int:
    b = Bridge()
    try:
        b.set_mode(proto.MODE_RI8)
        b.set_power(True)
        b.c5_command("F 2437")
        t0 = time.time()
        while time.time() - t0 < 8:
            b.read(200)
            b.status()
        b.c5_command("S")
        print("dc lane gain   I rms  Q rms   I mean  Q mean  at rail")
        for dc in (0, 1):
            b.c5_command(f"D {dc}")
            for lane in (2, 1, 0):
                b.c5_command(f"L {lane}")
                for g in (20, 50, 83):
                    b.c5_command(f"G {g}")
                    time.sleep(0.3)
                    ri, rq, mi, mq, clip = level(b, 1.0)
                    print(f"{dc:2d} {lane:4d} {g:4d}  {ri:6.2f} {rq:6.2f}  {mi:6.2f} {mq:6.2f}  {clip * 100:5.1f}%")
        b.c5_command("D 0")
        b.c5_command("L 2")
    finally:
        b.set_mode(proto.MODE_B8)
        b.set_power(False)
        b.close()
    print("DONE gain check")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
