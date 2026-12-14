"""SDR++ server protocol on the bridge: SDR++'s own "SDR++ Server" source, 127.0.0.1:5259.

Unlike rtl_tcp, frequency is a double (5 GHz needs no wrap offset) and the rate is
the server's: 40 MS/s raw, or 20 to 1.25 MS/s filtered on the PC (iqstream, dsp).
rtl_tcp in SDR++ stops at 3.2 MS/s.

Protocol (SDRPlusPlus master, core/src/server.cpp, server_protocol.h, gui/smgui.cpp,
dsp/compression, sdrpp_server_source; read 2026-10-24). Little endian. Packet: u32
type, u32 size (header included). Command and ack packets carry u32 command then
arguments. Baseband payload: u16 0, u16 sample type, f32 scale, samples; int samples
decode as value * scale / full scale. The client reads the type from each packet,
so the server picks it: int8 for raw 40 MS/s (lossless, half the bytes), int16 for
filtered rates. Source menu: an SmGui draw list (elements of u8 type then u8 step +
u8 force sync | u8 bool | i32 | f32 | u16 length + bytes).
"""

from __future__ import annotations

import os
import socket
import struct
import subprocess
import threading
from pathlib import Path

import numpy as np

from . import dsp
from .iqstream import IqStream

PORT = 5259                                                     # SDR++ server default

PKT_COMMAND, PKT_ACK, PKT_BASEBAND, PKT_BASEBAND_Z, PKT_VFO, PKT_FFT, PKT_ERROR = range(7)
CMD_GET_UI, CMD_UI_ACTION, CMD_START, CMD_STOP, CMD_SET_FREQ, CMD_GET_RATE, CMD_SAMPLE_TYPE, \
    CMD_COMPRESSION = range(8)
CMD_SET_RATE, CMD_DISCONNECT = 0x80, 0x81
ERR_INVALID_PACKET, ERR_INVALID_COMMAND, ERR_INVALID_ARGUMENT = 1, 2, 3
PCM_I8, PCM_I16, PCM_F32 = range(3)

E_STEP, E_BOOL, E_INT, E_FLOAT, E_STRING = range(5)
STEP_FILL_WIDTH, STEP_SAME_LINE, STEP_BEGIN_DISABLED, STEP_END_DISABLED = range(4)
STEP_COMBO, STEP_LEFT_LABEL, STEP_SLIDER_INT, STEP_CHECKBOX = 0x80, 0x87, 0x88, 0x8B
FMT_INT_DEFAULT = 1

RATES = [("40 MS/s raw", 40_000_000), ("20 MS/s", 20_000_000), ("10 MS/s", 10_000_000),
         ("5 MS/s", 5_000_000), ("2.5 MS/s", 2_500_000), ("1.252 MS/s", 1_252_000)]                 # rates are whole 4 kHz steps
DEFAULT_RATE = 1
LANES = ["C5's own", "0", "1", "2"]
WIDTHS = [("Auto", 0), ("20 MHz", 20), ("40 MHz", 40)]
MAX_SAMPLES = 262_144                                           # per packet; SDR++ buffers 1e6


class DrawList:
    def __init__(self) -> None:
        self.b = bytearray()

    def step(self, step: int, sync: bool = False) -> None:
        self.b += bytes((E_STEP, step, int(sync)))

    def bool(self, v: bool) -> None:
        self.b += bytes((E_BOOL, int(v)))

    def int(self, v: int) -> None:
        self.b += struct.pack("<Bi", E_INT, v)

    def str(self, s: str) -> None:
        raw = s.encode("utf-8")
        self.b += struct.pack("<BH", E_STRING, len(raw)) + raw

    def left_label(self, text: str) -> None:
        self.step(STEP_LEFT_LABEL)
        self.str(text)

    def combo(self, wid: str, cur: int, items: list[str], sync: bool = False) -> None:
        self.step(STEP_FILL_WIDTH)
        self.step(STEP_COMBO, sync)
        self.str(wid)
        self.int(cur)
        self.str("".join(i + "\0" for i in items))
        self.int(-1)

    def slider_int(self, wid: str, v: int, lo: int, hi: int, sync: bool = False) -> None:
        self.step(STEP_FILL_WIDTH)
        self.step(STEP_SLIDER_INT, sync)
        self.str(wid)
        for x in (v, lo, hi, FMT_INT_DEFAULT, 0):
            self.int(x)

    def checkbox(self, wid: str, v: bool, sync: bool = False) -> None:
        self.step(STEP_CHECKBOX, sync)
        self.str(wid)
        self.bool(v)


def load_item(data: bytes, i: int) -> tuple[object, int]:
    """One draw list element at i: (value, next index). Steps come back as (step, sync)."""
    t = data[i]
    if t == E_STEP:
        return (data[i + 1], bool(data[i + 2])), i + 3
    if t == E_BOOL:
        return bool(data[i + 1]), i + 2
    if t == E_INT:
        return struct.unpack_from("<i", data, i + 1)[0], i + 5
    if t == E_FLOAT:
        return struct.unpack_from("<f", data, i + 1)[0], i + 5
    if t == E_STRING:
        n = struct.unpack_from("<H", data, i + 1)[0]
        if i + 3 + n > len(data):
            raise ValueError("string past end")
        return data[i + 3:i + 3 + n].decode("utf-8", "replace"), i + 3 + n
    raise ValueError(f"element type {t}")


def baseband(kind: str, arr: np.ndarray) -> list[bytes]:
    """Stream payloads of at most MAX_SAMPLES each."""
    if kind == "i8":
        typ, body = PCM_I8, arr
    else:
        typ, body = PCM_I16, dsp.c64_to_i16(arr)
    head = struct.pack("<HHf", 0, typ, 1.0)
    step = 2 * MAX_SAMPLES
    return [head + body[i:i + step].tobytes() for i in range(0, len(body), step)]


class SdrppServer:
    def __init__(self, port: int = PORT, log=print, make_source=None) -> None:
        self.port = port
        self.log = log
        self.iq = IqStream(log, make_source)
        self.rate_i = DEFAULT_RATE
        self.iq.rate = RATES[self.rate_i][1]
        self.lane_i = 0
        self.width_i = 0
        self.busy = False
        self._busy_lock = threading.Lock()

    @property
    def rate(self) -> float:
        return float(self.iq.rate)

    # -- server loop

    def serve(self, clients: int | None = None) -> None:
        """One client at a time; another is sent Disconnect (SDR++ shows "server busy").
        clients=None: until the process is closed."""
        srv = socket.create_server(("127.0.0.1", self.port))
        self.log(f"sdrpp: listening on 127.0.0.1:{self.port}")
        try:
            while clients is None or clients > 0:
                conn, _ = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8 << 20)
                with self._busy_lock:
                    taken = self.busy
                    self.busy = True
                if taken:
                    self.log("sdrpp: second client refused")
                    try:
                        conn.sendall(struct.pack("<III", PKT_COMMAND, 12, CMD_DISCONNECT))
                    except OSError:
                        pass
                    conn.close()
                    continue
                threading.Thread(target=self._client, args=(conn,), daemon=True).start()
                if clients is not None:
                    clients -= 1
        finally:
            srv.close()

    def _client(self, conn: socket.socket) -> None:
        c = _Client(self, conn)
        self.log("sdrpp: client connected")
        try:
            c.run()
        finally:
            c.close()
            with self._busy_lock:
                self.busy = False
            self.log("sdrpp: client gone")

    # -- source menu

    def menu(self) -> bytes:
        iq = self.iq
        d = DrawList()
        if iq.running:
            d.step(STEP_BEGIN_DISABLED)
        d.left_label("Rate")
        d.combo("##c5_rate", self.rate_i, [r[0] for r in RATES], sync=True)
        if iq.running:
            d.step(STEP_END_DISABLED)
        d.left_label("Gain" if iq.gain is not None else "Gain (C5's own)")
        d.slider_int("##c5_gain", 40 if iq.gain is None else iq.gain, 2, 83, sync=iq.gain is None)
        d.left_label("Lane")
        d.combo("##c5_lane", self.lane_i, LANES)
        d.left_label("Width")
        d.combo("##c5_width", self.width_i, [w[0] for w in WIDTHS])
        d.checkbox("DC hold##c5_dc", iq.dc_hold)
        d.checkbox("DC spike off screen##c5_dcout", iq.dc_out)
        return bytes(d.b)

    def action(self, wid: str, value) -> None:
        iq = self.iq
        if wid == "##c5_rate":
            if not iq.running and 0 <= value < len(RATES):
                self.rate_i = value
                iq.set_rate(RATES[value][1])
        elif wid == "##c5_gain":
            iq.radio(f"G {max(2, min(int(value), 83))}")
        elif wid == "##c5_lane" and 0 <= value < len(LANES):
            self.lane_i = value
            if value:
                iq.radio(f"L {value - 1}")
        elif wid == "##c5_width" and 0 <= value < len(WIDTHS):
            self.width_i = value
            iq.radio(f"W {WIDTHS[value][1]}")
        elif wid == "DC hold##c5_dc":
            iq.radio(f"D {int(bool(value))}")
        elif wid == "DC spike off screen##c5_dcout":
            iq.dc_out = bool(value)
            if iq.running and iq.fc is not None:
                iq.tune(iq.fc)
        else:
            raise ValueError(wid)


SDRPP_DIR = Path(os.environ.get("SDRPP_DIR") or Path(__file__).resolve().parents[3] / ".tools" / "sdrpp")


def session(port: int = PORT) -> int:
    """SDR++ with this server alive exactly as long as SDR++ is open. Run under
    pythonw: no console for either (sdrpp.exe is a console program, so it is started
    with CREATE_NO_WINDOW), nothing written. A server already listening on the port
    is used as is."""
    exe = SDRPP_DIR / "app" / "sdrpp_windows_x64" / "sdrpp.exe"
    if not exe.is_file():
        return 1
    srv = None
    with socket.socket() as probe:
        busy = probe.connect_ex(("127.0.0.1", port)) == 0
    if not busy:
        srv = SdrppServer(port, log=lambda m: None)
        threading.Thread(target=srv.serve, daemon=True, name="sdrpp-server").start()
    p = subprocess.Popen([str(exe), "--root", str(SDRPP_DIR / "config"), "--autostart"], cwd=str(exe.parent),
                         creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    p.wait()
    if srv is not None and srv.iq.running:
        srv.iq.stop()                           # C5 off now; the P4's lease would in 5 s anyway
    return 0


class _Client:
    def __init__(self, srv: SdrppServer, conn: socket.socket) -> None:
        self.srv, self.conn, self.log = srv, conn, srv.log
        self.iq = srv.iq
        self._send_lock = threading.Lock()
        self._closed = threading.Event()

    def send(self, ptype: int, payload: bytes) -> None:
        with self._send_lock:
            self.conn.sendall(struct.pack("<II", ptype, 8 + len(payload)) + payload)

    def send_cmd(self, ptype: int, cmd: int, args: bytes = b"") -> None:
        self.send(ptype, struct.pack("<I", cmd) + args)

    def _recv(self, n: int) -> bytes:
        buf = b""
        while len(buf) < n:
            chunk = self.conn.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("closed")
            buf += chunk
        return buf

    def run(self) -> None:
        self.send_cmd(PKT_COMMAND, CMD_SET_RATE, struct.pack("<d", self.srv.rate))
        threading.Thread(target=self._stream, daemon=True, name="sdrpp-stream").start()
        try:
            while True:
                ptype, size = struct.unpack("<II", self._recv(8))
                body = self._recv(size - 8) if size > 8 else b""
                if ptype != PKT_COMMAND or len(body) < 4:
                    self.send(PKT_ERROR, bytes((ERR_INVALID_PACKET,)))
                    continue
                self._command(struct.unpack_from("<I", body)[0], body[4:])
        except (OSError, ConnectionError, struct.error):
            pass
        finally:
            self._closed.set()

    def _command(self, cmd: int, arg: bytes) -> None:
        srv, iq = self.srv, self.iq
        if cmd == CMD_GET_UI:
            self.send_cmd(PKT_ACK, CMD_GET_UI, srv.menu())
        elif cmd == CMD_UI_ACTION and len(arg) >= 3:
            try:
                wid, i = load_item(arg, 1)
                value, _ = load_item(arg, i)
                rate0 = srv.rate
                srv.action(wid, value)
            except (ValueError, IndexError, struct.error):
                self.send(PKT_ERROR, bytes((ERR_INVALID_ARGUMENT,)))
                return
            if srv.rate != rate0:
                self.send_cmd(PKT_COMMAND, CMD_SET_RATE, struct.pack("<d", srv.rate))
                self.log(f"sdrpp: rate {srv.rate / 1e6:g} MS/s")
            if arg[0]:
                self.send_cmd(PKT_ACK, CMD_UI_ACTION, srv.menu())
        elif cmd == CMD_START:
            if iq.start():
                self.log(f"sdrpp: start, {srv.rate / 1e6:g} MS/s, C5 width {iq.width_mhz()} MHz")
        elif cmd == CMD_STOP:
            if iq.running:
                iq.stop()
                self.log(f"sdrpp: stop, C5 off, {iq.lost} blocks lost")
        elif cmd == CMD_SET_FREQ and len(arg) == 8:
            hz = struct.unpack("<d", arg)[0]
            ok, note = iq.tune(hz)
            self.log(f"sdrpp: tune {hz / 1e6:.6f} MHz" + (f"  {note}" if ok and note else "")
                     + ("" if ok else f" refused. {note}"))
            self.send_cmd(PKT_ACK, CMD_SET_FREQ)         # the client waits for it either way
        elif cmd == CMD_SAMPLE_TYPE and len(arg) == 1 and arg[0] <= PCM_F32:
            pass                                        # each packet names its own type
        elif cmd == CMD_COMPRESSION and len(arg) == 1:
            pass                                        # local link: always raw, which the client accepts
        else:
            self.log(f"sdrpp: invalid command {cmd} ({len(arg)} bytes)")
            self.send(PKT_ERROR, bytes((ERR_INVALID_COMMAND,)))

    def close(self) -> None:
        self._closed.set()
        if self.iq.running:
            self.iq.stop()
            self.log(f"sdrpp: stop, C5 off, {self.iq.lost} blocks lost")
        try:
            self.conn.close()
        except OSError:
            pass

    def _stream(self) -> None:
        while not self._closed.is_set():
            if not self.iq.running:
                self._closed.wait(0.02)
                continue
            r = self.iq.read()
            if r is None:
                continue
            try:
                for p in baseband(*r):
                    self.send(PKT_BASEBAND, p)
            except OSError:
                self._closed.set()
