"""Put the C5 in ROM download through the P4, print the ROM banner, then run
read-only esptool commands through the relay: chip info, strap register, and
a flash verify against the C5 build. Nothing is written to the C5."""
import os
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpvview.usb_link import Bridge  # noqa: E402
from fpvview.flash_relay import Relay  # noqa: E402

ESPPY = os.environ.get("ESPTOOL_PYTHON", sys.executable)   # a Python with esptool installed
BUILD = str(Path(__file__).resolve().parents[2] / "c5" / "build")


def banner() -> None:
    b = Bridge()
    try:
        b.c5_flash_mode(True)
        time.sleep(0.4)
        data = b""
        t0 = time.time()
        while time.time() - t0 < 1.0:
            data += b.uart_rx() or b""
            time.sleep(0.02)
        print("ROM BANNER:", data.decode("ascii", "replace").strip() or "(nothing)")
    finally:
        b.c5_flash_mode(False)
        b.close()


def esptool(args: list[str]) -> str:
    b = Bridge()
    relay = Relay(b, log=print)
    relay.start()
    cmd = [ESPPY, "-m", "esptool", "--chip", "esp32c5", "--port", f"socket://127.0.0.1:{relay.port}",
           "--baud", "115200", "--before", "no-reset", "--after", "no-reset"] + args
    r = subprocess.run(cmd, cwd=BUILD, capture_output=True, text=True, timeout=120)
    relay.done.wait(10)
    b.close()
    return (r.stdout + r.stderr).strip()


banner()
time.sleep(1)
out = esptool(["read-mem", "0x60091000"])
print("STRAP REG:", [ln for ln in out.splitlines() if "0x60091000" in ln] or out[-400:])
time.sleep(1)
out = esptool(["flash-id"])
print("FLASH-ID:", "\n".join(ln for ln in out.splitlines() if any(k in ln for k in ("Chip", "MAC", "Detected", "flash", "Features", "ERROR", "rror"))))
time.sleep(1)
out = esptool(["verify-flash", "@flash_args"])
print("VERIFY:", "\n".join(ln for ln in out.splitlines() if any(k in ln for k in ("Verif", "verif", "match", "differ", "rror"))))
print("VERDICT done")
