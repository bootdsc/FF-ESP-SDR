"""SDR++ server on the real bridge, every rate: connect as SDR++ does, tune, start,
measure the delivered rate, blocks lost, and the DC spike (centre bins over the
median, dB), stop. Port 18260; the C5 is on only while started.

    python -B tests\\sdrpp_hw_check.py [MHZ]
"""

from __future__ import annotations

import struct
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import test_sdrpp_server as T                  # noqa: E402
from fpvview import sdrpp_server as S          # noqa: E402


def dc_db(z: np.ndarray, n: int = 4096) -> float:
    p = np.fft.fftshift(np.mean(np.abs(np.fft.fft(z[: len(z) // n * n].reshape(-1, n), axis=1)) ** 2, axis=0))
    return float(10 * np.log10(p[n // 2 - 3:n // 2 + 4].max() / np.median(p)))


def main() -> int:
    mhz = float(sys.argv[1]) if len(sys.argv) > 1 else 2437.0
    T.PORT = 18260
    srv = S.SdrppServer(port=T.PORT, log=lambda m: print("   ", m, flush=True))
    threading.Thread(target=srv.serve, daemon=True).start()
    time.sleep(0.3)
    c = T.Peer()
    c.expect(S.PKT_COMMAND, S.CMD_SET_RATE)
    c.cmd(S.CMD_GET_UI)
    T.parse_drawlist(c.expect(S.PKT_ACK, S.CMD_GET_UI))
    c.cmd(S.CMD_SET_FREQ, struct.pack("<d", mhz * 1e6))
    c.expect(S.PKT_ACK, S.CMD_SET_FREQ)
    errs = []
    print(f"{'rate':>12} {'MS/s':>6} {'lost':>5} {'DC dB':>6} {'rms':>6}", flush=True)
    for idx, (name, want) in enumerate(S.RATES):
        c.action("##c5_rate", idx, sync=True)
        while c.packet()[0] != S.PKT_ACK:
            pass
        c.cmd(S.CMD_START)
        t0 = time.time()
        while time.time() - t0 < 2.5:            # C5 boot, the P4's 1.5 s command replay
            c.packet()
        z, dt = T.capture(c, 3.0)
        lost0 = srv.iq.lost
        c.cmd(S.CMD_STOP)
        c.cmd(S.CMD_GET_UI)
        c.expect(S.PKT_ACK, S.CMD_GET_UI)
        ms_s = len(z) / dt / 1e6
        rms = float(np.sqrt(np.mean(np.abs(z) ** 2))) if len(z) else 0.0
        print(f"{name:>12} {ms_s:6.2f} {lost0:5d} {dc_db(z):6.1f} {rms:6.3f}", flush=True)
        if not 0.97 * want / 1e6 < ms_s < 1.03 * want / 1e6:
            errs.append(f"{name}: {ms_s:.2f} MS/s delivered")
        if lost0:
            errs.append(f"{name}: {lost0} blocks lost")
        time.sleep(0.5)
    c.s.close()
    time.sleep(0.5)                                 # let the server log the close before exit
    for e in errs:
        print("  FAIL", e)
    print(f"{'PASS' if not errs else 'FAIL'} sdrpp_hw_check")
    return 1 if errs else 0


if __name__ == "__main__":
    raise SystemExit(main())
