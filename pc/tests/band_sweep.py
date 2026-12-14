"""2.4 GHz sweep in S10: per centre, mean level and burstiness (hardware, console only).

    python -B tests\\band_sweep.py

Burstiness = 99.9th percentile of 20 us window power over the median window. Noise
stays near 1.5 to 2; packet traffic (Wi-Fi, Bluetooth) pushes it well above.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import proto                     # noqa: E402
from fpvview.usb_link import Bridge           # noqa: E402


def grab(b: Bridge, secs: float) -> np.ndarray:
    xs, t0 = [], time.time()
    while time.time() - t0 < secs:
        d = b.read(200)
        if d:
            for off in range(0, len(d), proto.BLOCK_BYTES):
                h = proto.parse_header(d[off:off + proto.BLOCK_BYTES])
                if h and h.mode == proto.MODE_S10:
                    xs.append(proto.unpack_iq(h.mode, np.frombuffer(d, np.uint8, h.payload_bytes,
                                                                    off + proto.HEADER_BYTES)))
    b.status()
    return np.concatenate(xs) if xs else np.zeros(0, np.complex64)


def main() -> int:
    b = Bridge()
    try:
        b.set_mode(proto.MODE_S10)
        b.set_power(True)
        t0 = time.time()
        while time.time() - t0 < 8:
            b.read(200)
            b.status()
        print(" MHz   rms     burst  (99.9% / median of 20 us power)")
        lo, hi, step = (int(a) for a in sys.argv[1:4]) if len(sys.argv) >= 4 else (2402, 2484, 5)
        for f in range(lo, hi + 1, step):
            b.c5_command(f"F {f}")
            time.sleep(0.15)
            grab(b, 0.2)                       # settle after the retune
            x = grab(b, 1.0)
            if len(x) < 1000:
                print(f"{f}  no data")
                continue
            x = x - x.mean()
            w = 200                            # 20 us at 10 MS/s
            p = np.mean(np.abs(x[: len(x) // w * w].reshape(-1, w)) ** 2, axis=1)
            burst = np.percentile(p, 99.9) / np.median(p)
            print(f"{f}  {np.sqrt(np.mean(np.abs(x) ** 2)):.3f}  {burst:7.1f}")
    finally:
        b.set_mode(proto.MODE_B8)
        b.set_power(False)
        b.close()
    print("DONE band sweep")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
