"""Read the C5's own boot log through the P4 UART (hardware, read-only).

Powers the C5 normally (lease), reads its UART0 at 115200 for S seconds (default 12), prints
the text and whether the bus clock started. Use when the C5 is on but the bus clock stays 0 Hz.
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview.usb_link import Bridge, LinkError  # noqa: E402


def main() -> int:
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
    try:
        b = Bridge()
    except LinkError as e:
        print(f"FAIL {e}")
        return 1
    b.c5_flash_mode(False)
    b.uart_baud(115200)
    b.set_power(False)
    time.sleep(0.5)
    b.uart_rx()                                  # drop anything stale
    b.set_power(True)
    t0, renewed, buf = time.time(), time.time(), bytearray()
    while time.time() - t0 < secs:
        d = b.uart_rx()
        if d:
            buf += d
        if time.time() - renewed > 1:
            renewed = time.time()
            b.set_power(True)                    # renew the lease
            st = b.status()
            if st is not None:
                print(f"--- {time.time() - t0:4.1f} s  status: {st}")
        time.sleep(0.01)
    b.set_power(False)
    b.close()
    text = buf.decode("utf-8", "replace")
    print("=== C5 UART (%d bytes) ===" % len(buf))
    print(text[-6000:])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
