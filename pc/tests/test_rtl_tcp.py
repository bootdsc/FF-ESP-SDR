"""rtl_tcp server against the SDR demo source: greeting, tuning command, sample stream.

    python -B tests\\test_rtl_tcp.py
"""

from __future__ import annotations

import socket
import struct
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import rtl_tcp                    # noqa: E402
from fpvview.sdr import SdrDemoSource          # noqa: E402


class DemoAsBridge(SdrDemoSource):
    label = "demo"

    def __init__(self, mode):
        super().__init__(mode)
        self.cmds = []

    def command(self, line):
        self.cmds.append(line)
        super().command(line)                        # the demo's carriers follow the LO


def main() -> int:
    made = []
    srv = rtl_tcp.RtlTcpServer(port=18234, log=lambda m: None,
                                make_source=lambda mode: made.append(DemoAsBridge(mode)) or made[-1])
    threading.Thread(target=srv.serve, daemon=True).start()
    time.sleep(0.3)
    c = socket.create_connection(("127.0.0.1", 18234))
    greet = c.recv(12)
    rate = 3_200_000                                 # the 2438.2 MHz carrier lands at +950 kHz
    c.sendall(struct.pack(">BI", 0x02, rate) + struct.pack(">BI", 0x01, 2_437_250_000))
    got = b""
    t0 = time.time()
    while len(got) < 3 * rate and time.time() - t0 < 10:
        got += c.recv(65536)
    got = got[rate:]                                 # before the tune and the filter history
    c.close()
    errs = []
    if greet[:4] != b"RTL0":
        errs.append(f"greeting {greet!r}")
    cmds = made[0].cmds if made else []
    if "F 2439" not in cmds or "O 150" not in cmds:          # LO 1.9 MHz above: DC out of band
        errs.append(f"tuning commands {cmds}")
    x = np.frombuffer(got[: len(got) // 2 * 2], np.uint8).astype(float) - 127.5
    z = x[0::2] + 1j * x[1::2]
    n = 4096
    p = np.mean(np.abs(np.fft.fft(z[: len(z) // n * n].reshape(-1, n), axis=1)) ** 2, axis=0)
    ps = np.fft.fftshift(p)
    peak_hz = (np.argmax(ps) - n / 2) * rate / n
    if abs(z.mean()) > 0.2:
        errs_dc = f"DC {z.mean():.2f}"
    else:
        errs_dc = ""
    if abs(peak_hz - 0.95e6) > 20e3:
        errs.append(f"tone at {peak_hz / 1e3:.1f} kHz, want 950")
    if errs_dc:
        errs.append(errs_dc)
    for e in errs:
        print("  FAIL", e)
    print(f"  {len(got)} bytes, tone at {peak_hz / 1e3:.1f} kHz, commands {cmds}")
    print(f"{'PASS' if not errs else 'FAIL'} rtl_tcp")
    return 1 if errs else 0


if __name__ == "__main__":
    raise SystemExit(main())
