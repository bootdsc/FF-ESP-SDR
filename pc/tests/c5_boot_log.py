"""Enter C5 download mode through the P4, let esptool watchdog-reset the C5
(BOOT already released), then keep the P4's UART relay open and print what the
C5 prints while it boots. Read-only: nothing is written to the C5 flash."""
import os
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpvview.usb_link import Bridge  # noqa: E402
from fpvview.flash_relay import Relay  # noqa: E402

ESPPY = os.environ.get("ESPTOOL_PYTHON", sys.executable)   # a Python with esptool installed


class KeepOn:
    """Bridge wrapper: the relay may enter flash mode but not leave it."""
    def __init__(self, b):
        self.b = b

    def c5_flash_mode(self, on):
        if on:
            self.b.c5_flash_mode(True)

    def __getattr__(self, name):
        return getattr(self.b, name)


b = Bridge()
relay = Relay(KeepOn(b), log=print)
relay.start()
cmd = [ESPPY, "-m", "esptool", "--chip", "esp32c5", "--port", f"socket://127.0.0.1:{relay.port}",
       "--baud", "115200", "--before", "no-reset", "--after", "watchdog-reset", "chip-id"]
r = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
tail = [ln for ln in (r.stdout + r.stderr).splitlines() if ln.strip()][-3:]
print("ESPTOOL:", " | ".join(tail))
relay.done.wait(5)
b.uart_baud(115200)
data = b""
t0 = time.time()
while time.time() - t0 < 6.0:
    data += b.uart_rx() or b""
    time.sleep(0.02)
b.c5_flash_mode(False)
b.close()
text = data.decode("ascii", "replace")
print(f"C5 SERIAL ({len(data)} bytes):")
print(text[:3000] if text.strip() else "(nothing)")
print("VERDICT", "boot log seen" if text.strip() else "no output")
