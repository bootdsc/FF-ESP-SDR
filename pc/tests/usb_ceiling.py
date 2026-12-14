"""USB ceiling on the bridge: MB/s delivered, P4 USB drops and worst back-to-back
transfer gap, in RI8 (raw pads, offers 40 MB/s) and T (counter, no capture).

    python -B tests\\usb_ceiling.py [SECONDS]
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import proto                     # noqa: E402
from fpvview.usb_link import Bridge           # noqa: E402


def run(b: Bridge, mode: int, secs: float) -> tuple[float, int, int, int]:
    b.set_mode(mode)
    t0 = time.time()
    while time.time() - t0 < 2.5:                 # C5 boot, mode switch
        b.read(200)
        b.status()
    st0 = b.status()
    n, gap, t0, last = 0, 0, time.time(), time.time()
    while time.time() - t0 < secs:
        d = b.read(200)
        if d:
            n += len(d)
        if time.time() - last > 0.5:
            st = b.status()
            gap = max(gap, st.max_usb_gap_us)
            last = time.time()
    dt = time.time() - t0
    st1 = b.status()
    return n / dt / 1e6, st1.drops_usb - st0.drops_usb, gap, st1.pack_busy_permille


def main() -> int:
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 4
    b = Bridge()
    try:
        b.set_power(True)
        print(f"{'mode':>4} {'MB/s':>6} {'usb drops':>9} {'worst gap us':>12} {'P4 busy':>7}")
        for mode in (proto.MODE_RI8, proto.MODE_T):
            mb, drops, gap, busy = run(b, mode, secs)
            print(f"{proto.MODE_NAMES[mode]:>4} {mb:6.2f} {drops:9d} {gap:12d} {busy / 10:6.1f}%", flush=True)
    finally:
        b.set_mode(proto.MODE_B8)
        b.set_power(False)
        b.close()
    print("DONE usb ceiling")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
