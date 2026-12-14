"""Read-only check that the C5 answers its ROM bootloader through the P4 relay (hardware).

Same relay as `run.bat --c5-flash`, but runs esptool `chip-id` (reads, writes nothing).
PASS = the C5 is powered, its bootloader runs, and the P4<->C5 UART/BOOT wiring works.
"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview.flash_relay import Relay          # noqa: E402
from fpvview.usb_link import Bridge, LinkError  # noqa: E402

ESPTOOL_PY = os.environ.get("ESPTOOL_PYTHON", sys.executable)   # a Python with esptool installed


def main() -> int:
    try:
        b = Bridge()
    except LinkError as e:
        print(f"FAIL {e}")
        return 1
    relay = Relay(b, log=print)
    relay.start()
    # Default: chip-id. Optional read-only esptool command after the script name, e.g.
    #   c5_chip_id.py verify-flash 0x10000 ../c5/build/c5vrx5.bin
    extra = sys.argv[1:] or ["chip-id"]
    cmd = [ESPTOOL_PY, "-m", "esptool", "--chip", "esp32c5", "--port", f"socket://127.0.0.1:{relay.port}",
           "--baud", "115200", "--before", "no-reset", "--after", "no-reset", *extra]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    relay.done.wait(10)
    b.close()
    out = (r.stdout + r.stderr).splitlines()
    for ln in out[-12:]:
        print(ln)
    ok = r.returncode == 0
    print(f"{'PASS' if ok else 'FAIL'} C5 bootloader answers through the P4")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
