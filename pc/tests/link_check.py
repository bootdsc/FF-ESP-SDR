"""C5 to P4 link measurements on hardware (console only, nothing written).

    python -B tests\\link_check.py

1. S10 and S5: P4 packing load, capture drops, MB/s.
2. Raw I/Q (RI8) on the rising and the falling sample edge: jump rate between
   consecutive samples (bit errors show as large jumps), spur level, USB rate
   and drops at 40 MB/s.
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


def run(b: Bridge, mode: int, secs: float, keep_raw: bool = False):
    b.set_mode(mode)
    b.set_power(True)
    t0 = time.time()
    while time.time() - t0 < 6:                 # boot and settle, lease kept
        b.read(200)
        b.status()
    s0 = b.status()
    nbytes, raws, t1 = 0, [], time.time()
    busy = []
    last = t1
    while time.time() - t1 < secs:
        d = b.read(200)
        if d:
            nbytes += len(d)
            if keep_raw and len(raws) < 200:
                for off in range(0, len(d), proto.BLOCK_BYTES):
                    h = proto.parse_header(d[off:off + proto.BLOCK_BYTES])
                    if h and h.mode == mode and not h.gap:
                        raws.append(np.frombuffer(d, np.uint8, h.payload_bytes, off + proto.HEADER_BYTES).copy())
        if time.time() - last >= 1:
            last = time.time()
            busy.append(b.status().pack_busy_permille / 10)
    s1 = b.status()
    dt = time.time() - t1
    return {
        "mb_s": nbytes / dt / 1e6,
        "drops_rx_s": (s1.drops_rx - s0.drops_rx) / dt,
        "drops_usb_s": (s1.drops_usb - s0.drops_usb) / dt,
        "busy": max(busy) if busy else 0,
        "bus_hz": s1.rate_hz,
        "raw": np.concatenate(raws) if raws else None,
    }


def raw_quality(x: np.ndarray) -> dict:
    i = SEXT[x >> 4].astype(float)
    q = SEXT[x & 15].astype(float)
    di, dq = np.abs(np.diff(i)), np.abs(np.diff(q))
    z = (i - i.mean()) + 1j * (q - q.mean())
    n = 4096
    frames = z[: len(z) // n * n].reshape(-1, n) * np.hanning(n)
    p = np.mean(np.abs(np.fft.fft(frames, axis=1)) ** 2, axis=0)
    p[0] = np.median(p)
    spur = 10 * np.log10(p.max() / np.median(p))
    return {"jump8_ppm": float(((di >= 8) | (dq >= 8)).mean() * 1e6), "spur_db": float(spur),
            "i_rms": float(i.std()), "q_rms": float(q.std())}


def main() -> int:
    b = Bridge()
    try:
        for mode in (proto.MODE_S10, proto.MODE_S5):
            r = run(b, mode, 8)
            print(f"{proto.MODE_NAMES[mode]:4s} {r['mb_s']:5.2f} MB/s  p4 busy {r['busy']:5.1f}%  "
                  f"capture drops {r['drops_rx_s']:7.1f}/s  usb drops {r['drops_usb_s']:5.1f}/s")
        for edge in (0, 1):
            b.set_param(proto.PARAMS["sample_edge"], edge)
            b.set_param(proto.PARAMS["capture_restart"], 1)
            r = run(b, proto.MODE_RI8, 8, keep_raw=True)
            qual = raw_quality(r["raw"]) if r["raw"] is not None else {}
            print(f"RI8 edge {'falling' if edge else 'rising '}: {r['mb_s']:5.2f} MB/s  usb drops {r['drops_usb_s']:5.1f}/s  "
                  f"busy {r['busy']:5.1f}%  jumps>=8 {qual.get('jump8_ppm', 0):8.1f} ppm  "
                  f"spur {qual.get('spur_db', 0):5.1f} dB  rms I {qual.get('i_rms', 0):.2f} Q {qual.get('q_rms', 0):.2f}")
    finally:
        b.set_param(proto.PARAMS["sample_edge"], -1)
        b.set_param(proto.PARAMS["capture_restart"], 1)
        b.set_mode(proto.MODE_B8)
        b.set_power(False)
        b.close()
    print("DONE link check")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
