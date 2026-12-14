"""Capture the C5's 2nd-stage bootloader + app log through the P4 (hardware).

The P4 only attaches the C5's UART0 in flash mode (those pins are capture inputs otherwise).
So: flash mode (C5 in ROM download, UART attached), then the ROM loader protocol directly:
SYNC, FLASH_BEGIN(0 bytes), FLASH_END(reboot). The ROM restarts into the app from flash with
BOOT already released, while the P4 keeps the UART attached; print what the C5 says.
Writes nothing to flash (a zero-length FLASH_BEGIN erases nothing).
"""
from __future__ import annotations

import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview.usb_link import Bridge, LinkError  # noqa: E402

SYNC, FLASH_BEGIN, FLASH_END = 0x08, 0x02, 0x04


def slip(data: bytes) -> bytes:
    return b"\xc0" + data.replace(b"\xdb", b"\xdb\xdd").replace(b"\xc0", b"\xdb\xdc") + b"\xc0"


def command(b: Bridge, op: int, data: bytes, wait: float = 1.0) -> bytes:
    b.uart_tx(slip(struct.pack("<BBHI", 0x00, op, len(data), 0) + data))
    out, t0 = bytearray(), time.time()
    while time.time() - t0 < wait:
        d = b.uart_rx()
        if d:
            out += d
            if bytes([0x01, op]) in out:         # response header: dir 0x01, same op
                time.sleep(0.05)
                out += b.uart_rx()
                break
        else:
            time.sleep(0.005)
    return bytes(out)


def main() -> int:
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
    try:
        b = Bridge()
    except LinkError as e:
        print(f"FAIL {e}")
        return 1
    b.c5_flash_mode(True)
    time.sleep(0.3)
    b.uart_baud(115200)
    b.uart_rx()
    synced = False
    for _ in range(10):
        r = command(b, SYNC, bytes([0x07, 0x07, 0x12, 0x20]) + b"\x55" * 32, 0.3)
        if bytes([0x01, SYNC]) in r:
            synced = True
            break
    print("sync:", "ok" if synced else "no answer")
    time.sleep(0.2)
    b.uart_rx()                                   # extra sync echoes
    r = command(b, FLASH_BEGIN, struct.pack("<IIIII", 0, 0, 0x4000, 0, 0), 2.0)
    print("flash_begin(0):", "ok" if bytes([0x01, FLASH_BEGIN]) in r else f"? {r[:24].hex()}")
    b.uart_tx(slip(struct.pack("<BBHI", 0x00, FLASH_END, 4, 0) + struct.pack("<I", 0)))   # 0 = reboot / run
    buf, t0 = bytearray(), time.time()
    while time.time() - t0 < secs:
        d = b.uart_rx()
        if d:
            buf += d
        else:
            time.sleep(0.01)
    b.c5_flash_mode(False)                        # relay off, C5 held off
    b.close()
    print(f"=== C5 UART0 after reboot ({len(buf)} bytes) ===")
    print(buf.decode("utf-8", "replace")[-8000:])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
