"""Flash the C5 through the P4: a local TCP port that esptool opens as
socket://127.0.0.1:<port>, relayed to the C5 ROM loader over the bridge.

The P4 puts the C5 in download mode (EN plus BOOT) when the first client
connects, and back to normal (held off) when it disconnects. esptool must run
with --before no-reset --after no-reset: there are no DTR/RTS lines on a socket,
the P4 does the reset. When esptool switches baud (CHANGE_BAUDRATE, command
0x0F) the relay follows once the loader has answered.
"""

from __future__ import annotations

import socket
import struct
import threading
import time

SLIP_END = 0xC0
CMD_CHANGE_BAUD = 0x0F


class Relay(threading.Thread):
    def __init__(self, dev, port: int = 0, log=print) -> None:
        super().__init__(name="c5-relay", daemon=True)
        self.dev = dev
        self.log = log
        self.srv = socket.create_server(("127.0.0.1", port))
        self.port = self.srv.getsockname()[1]
        self.done = threading.Event()
        self.bytes_up = self.bytes_down = 0

    def run(self) -> None:
        self.srv.settimeout(60)
        try:
            conn, _ = self.srv.accept()
        except OSError:
            self.done.set()
            return
        conn.setblocking(False)
        self.dev.c5_flash_mode(True)
        time.sleep(0.2)
        self.dev.uart_rx()                      # drop the loader's boot banner
        pending_baud = None
        try:
            while True:
                try:
                    up = conn.recv(4096)
                    if not up:
                        break
                except BlockingIOError:
                    up = b""
                if up:
                    self.bytes_up += len(up)
                    pending_baud = self._baud_request(up) or pending_baud
                    self.dev.uart_tx(up)
                down = self.dev.uart_rx()
                if down:
                    self.bytes_down += len(down)
                    conn.sendall(down)
                    if pending_baud and bytes([SLIP_END, 0x01, CMD_CHANGE_BAUD]) in down:
                        time.sleep(0.02)
                        self.dev.uart_baud(pending_baud)
                        self.log(f"relay: loader now at {pending_baud} baud")
                        pending_baud = None
                if not up and not down:
                    time.sleep(0.002)
        except (ConnectionError, OSError):
            pass
        finally:
            conn.close()
            self.srv.close()
            self.dev.c5_flash_mode(False)
            self.done.set()

    @staticmethod
    def _baud_request(data: bytes) -> int | None:
        """New baud from a CHANGE_BAUDRATE request in this chunk, if any."""
        i = data.find(bytes([SLIP_END, 0x00, CMD_CHANGE_BAUD]))
        if i < 0 or len(data) < i + 3 + 2 + 4 + 4:
            return None
        return struct.unpack_from("<I", data, i + 9)[0]
