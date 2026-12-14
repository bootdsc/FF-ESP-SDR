"""Where do the C5's I/Q pads change, relative to the bus clock? (hardware)

    python -B tests\\la_check.py

The P4 samples the clock line and I/Q bits 0-6 on its own 160 MHz clock (4 samples
per 40 MHz bus clock, 6.25 ns each). For every change on an I/Q line, the phase
is the number of samples since the last rising edge of the bus clock. Changes
bunched at one phase mean data moves at that point: sample at the opposite one.
Console only.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import proto                     # noqa: E402
from fpvview.usb_link import Bridge           # noqa: E402


def collect(b: Bridge, secs: float) -> list[np.ndarray]:
    """LA blocks. Each is contiguous inside; the gap flag (samples lost before
    it) is set on nearly all, since USB drops whole blocks at 160 MB/s."""
    out, t0, renewed = [], time.time(), 0.0
    seen: dict = {}
    while time.time() - t0 < secs:
        d = b.read(200)
        if time.time() - t0 > 1 and len(out) < 300 and d:
            for off in range(0, len(d), proto.BLOCK_BYTES):
                h = proto.parse_header(d[off:off + proto.BLOCK_BYTES])
                seen[h.mode if h else None] = seen.get(h.mode if h else None, 0) + 1
                if h and h.mode == proto.MODE_LA:
                    out.append(np.frombuffer(d, np.uint8, h.payload_bytes, off + proto.HEADER_BYTES).copy())
        if time.time() - renewed > 1:
            renewed = time.time()
            b.status()
    print("block modes seen:", seen)
    return out


def main() -> int:
    b = Bridge()
    try:
        b.set_mode(proto.MODE_S10)          # C5 into SDR mode, I/Q pads live
        b.set_power(True)
        t0 = time.time()
        while time.time() - t0 < 8:
            b.read(200)
            b.status()
        b.set_mode(proto.MODE_LA)
        blocks = collect(b, 4)
    finally:
        b.set_mode(proto.MODE_B8)
        b.set_power(False)
        b.close()
    if not blocks:
        print("FAIL no LA blocks")
        return 1
    periods, duty = [], []
    hist = np.zeros((7, 8))
    changes = np.zeros(7)
    total = 0
    for x in blocks:
        clk = (x & 1).astype(np.int8)
        rise = np.flatnonzero((clk[1:] == 1) & (clk[:-1] == 0)) + 1
        if len(rise) < 10:
            continue
        periods.append(np.diff(rise).mean())
        duty.append(clk.mean())
        last = np.searchsorted(rise, np.arange(len(x)), side="right") - 1    # last rise at or before n
        valid = last >= 0
        phase = np.where(valid, np.arange(len(x)) - rise[np.maximum(last, 0)], -1)
        for k in range(7):
            bit = (x >> (k + 1)) & 1
            ch = np.flatnonzero(bit[1:] != bit[:-1]) + 1
            ch = ch[valid[ch]]
            ph = phase[ch]
            ph = ph[(ph >= 0) & (ph < 8)]
            hist[k] += np.bincount(ph, minlength=8)[:8]
            changes[k] += len(ch)
        total += len(x)
    per = float(np.mean(periods))
    print(f"{len(blocks)} blocks, {total} samples at 160 MHz; bus clock period {per:.3f} samples "
          f"({160 / per:.3f} MHz), duty {np.mean(duty) * 100:.1f}%")
    n = int(round(per))
    print("changes by phase after the clock's rising edge (samples of 6.25 ns):")
    print("line    " + "".join(f"{p:>8d}" for p in range(n)) + "   changes/s")
    names = ["Q0", "Q1", "Q2", "Q3s", "I0", "I1", "I2"]
    for k in range(7):
        h = hist[k][:n]
        pct = h / max(h.sum(), 1) * 100
        print(f"{names[k]:6s}  " + "".join(f"{v:7.1f}%" for v in pct) + f"   {changes[k] / total * 160e6:,.0f}")
    print("DONE la check")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
