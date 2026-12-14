"""rtl_tcp server on the bridge, so GNU Radio (osmosdr source, "rtl_tcp=127.0.0.1:1234"),
SDR++ and Gqrx can use the C5 as a receiver. Listens on 127.0.0.1 only.

Protocol (rtl_tcp): 12 byte greeting "RTL0", tuner type, gain count (big
endian); then unsigned 8 bit I/Q pairs (offset 127.5) at the rate the client
set; commands from the client are 5 bytes, command then u32 big endian.

Mapping: frequency (u32 Hz; 5 GHz arrives wrapped, see bands.unwrap_u32) and rate
go to iqstream, which filters the raw 40 MS/s stream to the rate asked (snapped to
4 kHz) with the C5's DC spike moved out of the band; tuner gain (tenths of dB) ->
C5 gain table index gain/10 (rough: the C5 table is in indices, not dB).
"""

from __future__ import annotations

import socket
import struct
import threading

import numpy as np

from . import bands, dsp
from .iqstream import IqStream

TUNER_R820T = 5
GAINS = 29


class RtlTcpServer:
    def __init__(self, port: int = 1234, log=print, make_source=None) -> None:
        self.port = port
        self.log = log
        self.iq = IqStream(log, make_source)
        self.iq.rate = dsp.snap_rate(2_400_000)
        self._stop = threading.Event()

    def _command(self, cmd: int, arg: int) -> None:
        iq = self.iq
        if cmd == 0x01:                                     # frequency, Hz, u32: 5 GHz arrives wrapped
            hz = bands.unwrap_u32(arg)
            ok, note = iq.tune(hz)
            self.log(f"rtl_tcp: tune {hz / 1e6:.3f} MHz" + (f"  {note}" if ok and note else "")
                     + ("" if ok else f" refused. {note}"))
        elif cmd == 0x02:
            iq.set_rate(min(max(arg, 250_000), dsp.FS_IN))
            self.log(f"rtl_tcp: rate {arg} asked, {iq.rate} sent")
        elif cmd == 0x04:                                   # tuner gain, tenths of dB
            iq.radio(f"G {max(2, min(arg // 10, 83))}")
        elif cmd == 0x0D:                                   # gain by index 0..GAINS-1 (SDR++ slider)
            g = 2 + round(min(arg, GAINS - 1) * 81 / (GAINS - 1))
            iq.radio(f"G {g}")
            self.log(f"rtl_tcp: gain index {arg} -> C5 gain {g}")

    def _commands(self, conn: socket.socket) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = conn.recv(64)
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            while len(buf) >= 5:
                cmd, arg = struct.unpack(">BI", buf[:5])
                buf = buf[5:]
                self._command(cmd, arg)
        self._stop.set()

    def serve(self, clients: int | None = None) -> None:
        """Serve one client at a time, then wait for the next (an SDR app reconnects
        on every Start). clients=None: until the process is closed."""
        srv = socket.create_server(("127.0.0.1", self.port))
        self.log(f"rtl_tcp: listening on 127.0.0.1:{self.port}")
        try:
            while clients is None or clients > 0:
                conn, _ = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.log("rtl_tcp: client connected")
                self._stop.clear()
                self._client(conn)
                if clients is not None:
                    clients -= 1
        finally:
            srv.close()

    def _client(self, conn: socket.socket) -> None:
        conn.sendall(b"RTL0" + struct.pack(">II", TUNER_R820T, GAINS))
        threading.Thread(target=self._commands, args=(conn,), daemon=True).start()
        if not self.iq.start():
            conn.close()
            return
        try:
            while not self._stop.is_set():
                r = self.iq.read()
                if r is None:
                    continue
                kind, a = r
                if kind == "i8":
                    out = (a.astype(np.int16) + 128).astype(np.uint8)
                else:
                    v = a.view(np.float32)
                    out = np.clip(np.rint(v * 127.5 + 127.5), 0, 255).astype(np.uint8)   # rounded: truncation adds DC
                conn.sendall(out.tobytes())
        except OSError as e:
            self.log(f"rtl_tcp: client gone ({e})")
        finally:
            self._stop.set()
            conn.close()
            self.iq.stop()
            self.log(f"rtl_tcp: stop, C5 off, {self.iq.lost} blocks lost")
