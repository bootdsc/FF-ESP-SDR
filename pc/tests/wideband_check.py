"""Is there signal beyond +-20 MHz of the C5's LO? (hardware, console only)

    python -B tests\\wideband_check.py [MHZ ...]

The pads change at 80 MHz (phases 1 and 3 of 4 after the bus clock's rising edge,
la_check.py). LA mode samples the clock line plus pads 0-6 at 160 MHz; pad 7 (I
sign) is not captured, so only Q (pads 0-3, sign plus 3 bits) is used: a real
signal at 80 MS/s, taken at phases 0 and 2, whose spectrum folds +f and -f
together. Per 5 MHz band of |f|, power in dB relative to the 0-5 MHz band. C5
width W 40, its widest filter.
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
BANDS = [(lo, lo + 5) for lo in range(0, 40, 5)]


def q_at_80(x: np.ndarray) -> np.ndarray | None:
    """Q from one contiguous LA block, two samples per bus clock (phases 0 and 2)."""
    clk = x & 1
    rise = np.flatnonzero((clk[1:] == 1) & (clk[:-1] == 0)) + 1
    if len(rise) < 100:
        return None
    rise = rise[rise + 2 < len(x)]
    # The P4's 160 MHz and the C5's clock drift (~125 ppm), so the gap between rises
    # is sometimes 3 or 5 samples; taking phases 0 and 2 of each rise stays locked to the C5.
    idx = np.stack([rise, rise + 2], axis=1).ravel()
    return SEXT[(x[idx] >> 1) & 15].astype(np.float32)


def capture(b: Bridge, mhz: int, secs: float = 3.0) -> list[np.ndarray]:
    b.set_mode(proto.MODE_S10)                   # C5 into SDR mode, pads live
    b.c5_command(f"F {mhz}")
    b.c5_command("W 40")
    t0 = time.time()
    while time.time() - t0 < 2.5:                # P4 replays commands 1.5 s after the C5 clocks
        b.read(200)
        b.status()
    b.set_mode(proto.MODE_LA)
    out, t0 = [], time.time()
    while time.time() - t0 < secs:
        d = b.read(200)
        b.status()
        if not d or time.time() - t0 < 0.5:
            continue
        for off in range(0, len(d), proto.BLOCK_BYTES):
            h = proto.parse_header(d[off:off + proto.BLOCK_BYTES])
            if h and h.mode == proto.MODE_LA:
                q = q_at_80(np.frombuffer(d, np.uint8, h.payload_bytes, off + proto.HEADER_BYTES))
                if q is not None:
                    out.append(q)
    return out


def bands_db(blocks: list[np.ndarray], n: int = 4096) -> list[float]:
    acc = np.zeros(n // 2)
    k = 0
    w = np.hanning(n)
    for q in blocks:
        q = q - q.mean()
        for s in range(0, len(q) - n + 1, n):
            acc += np.abs(np.fft.rfft(q[s:s + n] * w)[: n // 2]) ** 2
            k += 1
    f = np.arange(n // 2) * 80e6 / n
    p = [acc[(f >= lo * 1e6) & (f < hi * 1e6)].mean() / max(k, 1) for lo, hi in BANDS]
    return [10 * np.log10(v / p[0]) for v in p], k


def main() -> int:
    freqs = [int(a) for a in sys.argv[1:]] or [2437, 5745]
    b = Bridge()
    rows = []
    try:
        b.set_power(True)
        for mhz in freqs:
            blocks = capture(b, mhz)
            db, k = bands_db(blocks) if blocks else ([float("nan")] * len(BANDS), 0)
            rows.append((mhz, db, len(blocks), k))
    finally:
        b.set_mode(proto.MODE_B8)
        b.set_power(False)
        b.close()
    print("dB per 5 MHz band of |f|, relative to 0-5 MHz (Q only, 80 MS/s, W 40)")
    print(" MHz  blocks  ffts  " + "".join(f"{f'{lo}-{hi}':>7}" for lo, hi in BANDS))
    for mhz, db, nb, k in rows:
        print(f"{mhz}  {nb:6d} {k:5d}  " + "".join(f"{v:7.1f}" for v in db))
    print("DONE wideband check")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
