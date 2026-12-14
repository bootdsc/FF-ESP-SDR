"""SDR++ server against the SDR demo source, speaking as SDR++'s sdrpp_server_source
does: rate, source menu (checked with a port of SmGui::DrawList::validate), menu
actions, 64-bit tuning, start, baseband decode, stop, busy refusal.

    python -B tests\\test_sdrpp_server.py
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

from fpvview import proto                      # noqa: E402
from fpvview import sdrpp_server as S          # noqa: E402
from fpvview.sdr import SdrDemoSource          # noqa: E402

PORT = 18259

# SmGui::DrawList::validate, widget arguments by step (smgui.cpp, master 2026-10-24)
B, I, F, T = S.E_BOOL, S.E_INT, S.E_FLOAT, S.E_STRING
ARGS = {0x80: [T, I, T, I], 0x81: [T, F, F], 0x82: [I, T, B], 0x84: [T, B], 0x87: [T],
        0x88: [T, I, I, I, I, I], 0x89: [T, F, F, F, F, I], 0x8A: [T, I, I, I, I], 0x8B: [T, B],
        0x8C: [T, F, F, F, I, I], 0x8D: [T, T, I, I], 0x8E: [T], 0x8F: [F, F, F, F, T],
        0x90: [T, I], 0x91: [T, I], 0x93: [T, I, I, F, F, F], 0x95: [I, F], 0x96: [I], 0x97: [F]}
NO_ARGS = {0x00, 0x01, 0x02, 0x03, 0x83, 0x85, 0x86, 0x92, 0x94}


class DemoAsBridge(SdrDemoSource):
    label = "demo"

    def __init__(self, mode):
        super().__init__(mode)
        self.cmds = []

    def command(self, line):
        self.cmds.append(line)
        super().command(line)


def parse_drawlist(data: bytes) -> list:
    """[(type, value)], raising where SDR++ would refuse the list."""
    out, i = [], 0
    while i < len(data):
        t = data[i]
        v, i = S.load_item(data, i)
        out.append((t, v))
    k = 0
    while k < len(out):
        t, v = out[k]
        if t != S.E_STEP:
            raise ValueError(f"element {k} is not a step")
        step = v[0]
        k += 1
        if step in NO_ARGS:
            continue
        want = ARGS.get(step)
        if want is None:
            raise ValueError(f"unknown step {step:#x}")
        got = [x[0] for x in out[k:k + len(want)]]
        if got != want:
            raise ValueError(f"step {step:#x} arguments {got}, want {want}")
        k += len(want)
    return out


class Peer:
    def __init__(self) -> None:
        self.s = socket.create_connection(("127.0.0.1", PORT), timeout=5)
        self.baseband: list[bytes] = []

    def _recv(self, n: int) -> bytes:
        buf = b""
        while len(buf) < n:
            chunk = self.s.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("closed")
            buf += chunk
        return buf

    def packet(self) -> tuple[int, bytes]:
        ptype, size = struct.unpack("<II", self._recv(8))
        return ptype, self._recv(size - 8)

    def expect(self, ptype: int, cmd: int | None = None) -> bytes:
        """Next packet of this type (and command); baseband on the way is kept."""
        t0 = time.time()
        while time.time() - t0 < 5:
            t, body = self.packet()
            if t == S.PKT_BASEBAND:
                self.baseband.append(body)
                continue
            if t == ptype and (cmd is None or struct.unpack_from("<I", body)[0] == cmd):
                return body if cmd is None else body[4:]
            raise AssertionError(f"got packet {t} {body[:8].hex()}, want {ptype}/{cmd}")
        raise AssertionError("timeout")

    def cmd(self, cmd: int, arg: bytes = b"") -> None:
        self.s.sendall(struct.pack("<III", S.PKT_COMMAND, 12 + len(arg), cmd) + arg)

    def action(self, wid: str, value, sync: bool) -> None:
        d = S.DrawList()
        d.str(wid)
        if isinstance(value, bool):
            d.bool(value)
        else:
            d.int(value)
        self.cmd(S.CMD_UI_ACTION, bytes((int(sync),)) + bytes(d.b))


def decode(bodies: list[bytes]) -> np.ndarray:
    """SampleStreamDecompressor: u16 0, u16 type, f32 scale, samples."""
    parts = []
    for b in bodies:
        _, typ, scale = struct.unpack_from("<HHf", b)
        if typ == S.PCM_I16:
            v = np.frombuffer(b, np.int16, offset=8).astype(np.float32) * scale / 32768
        elif typ == S.PCM_I8:
            v = np.frombuffer(b, np.int8, offset=8).astype(np.float32) * scale / 128
        else:
            v = np.frombuffer(b, np.float32, offset=8)
        parts.append(v[0::2] + 1j * v[1::2])
    return np.concatenate(parts) if parts else np.zeros(0, np.complex64)


def labels(dl: list) -> list[str]:
    return [dl[k + 1][1] for k, (t, v) in enumerate(dl) if t == S.E_STEP and v[0] == S.STEP_LEFT_LABEL]


def capture(c: Peer, secs: float) -> tuple[np.ndarray, float]:
    c.baseband.clear()
    t0 = time.time()
    while time.time() - t0 < secs:
        t, body = c.packet()
        if t == S.PKT_BASEBAND:
            c.baseband.append(body)
    dt = time.time() - t0
    return decode(c.baseband), dt


def peak(z: np.ndarray, rate: float, n: int = 4096) -> float:
    p = np.fft.fftshift(np.mean(np.abs(np.fft.fft(z[: len(z) // n * n].reshape(-1, n), axis=1)) ** 2, axis=0))
    return (np.argmax(p) - n / 2) * rate / n


def main() -> int:
    made = []
    srv = S.SdrppServer(port=PORT, log=lambda m: None,
                        make_source=lambda mode: made.append(DemoAsBridge(mode)) or made[-1])
    threading.Thread(target=srv.serve, daemon=True).start()
    time.sleep(0.3)
    errs, rows = [], []

    def check(ok: bool, what: str) -> None:
        if not ok:
            errs.append(what)

    c = Peer()
    rate = struct.unpack("<d", c.expect(S.PKT_COMMAND, S.CMD_SET_RATE))[0]
    check(rate == 20e6, f"first rate {rate}")
    c.cmd(S.CMD_GET_UI)
    dl = parse_drawlist(c.expect(S.PKT_ACK, S.CMD_GET_UI))
    check(labels(dl) == ["Rate", "Gain (C5's own)", "Lane", "Width"], f"labels {labels(dl)}")

    busy = Peer()
    t, body = busy.packet()
    check(t == S.PKT_COMMAND and struct.unpack("<I", body)[0] == S.CMD_DISCONNECT, "second client not refused")
    busy.s.close()

    c.cmd(S.CMD_SAMPLE_TYPE, bytes((S.PCM_I16,)))
    c.cmd(S.CMD_COMPRESSION, b"\x01")
    c.cmd(S.CMD_SET_FREQ, struct.pack("<d", 3000e6))          # out of range: acked, not tuned
    c.expect(S.PKT_ACK, S.CMD_SET_FREQ)
    c.cmd(S.CMD_SET_FREQ, struct.pack("<d", 2438e6))           # carrier 2438.2 lands at +200 kHz
    c.expect(S.PKT_ACK, S.CMD_SET_FREQ)
    c.action("##c5_gain", 50, sync=True)
    dl = parse_drawlist(c.expect(S.PKT_ACK, S.CMD_UI_ACTION))
    check(labels(dl)[1] == "Gain", f"gain label {labels(dl)[1]}")
    c.action("DC hold##c5_dc", False, sync=False)
    c.action("##c5_lane", 3, sync=False)

    # Every rate: the 2438.2 MHz carrier must land at +200 kHz; the rate must at least hold
    # (the demo catches up after each retune, so it may run fast).
    for idx, (name, want) in enumerate(S.RATES):
        c.action("##c5_rate", idx, sync=True)
        while True:                                            # SET_RATE (if it changed), then the ack
            t, body = c.packet()
            if t == S.PKT_COMMAND and struct.unpack_from("<I", body)[0] == S.CMD_SET_RATE:
                check(struct.unpack_from("<d", body, 4)[0] == want, f"{name}: rate sent")
            elif t == S.PKT_ACK:
                break
        c.cmd(S.CMD_START)
        c.cmd(S.CMD_GET_UI)
        dl = parse_drawlist(c.expect(S.PKT_ACK, S.CMD_GET_UI))
        check(dl[0] == (S.E_STEP, (S.STEP_BEGIN_DISABLED, False)), "rate not disabled while running")
        capture(c, 0.4)                                        # filter history, pacing settle
        z, dt = capture(c, 1.5)
        c.cmd(S.CMD_STOP)
        c.cmd(S.CMD_GET_UI)
        dl = parse_drawlist(c.expect(S.PKT_ACK, S.CMD_GET_UI))
        check(dl[0][1][0] != S.STEP_BEGIN_DISABLED, "rate still disabled after stop")
        pk = peak(z, want)
        ms_s = len(z) / dt / 1e6
        rows.append((name, ms_s, pk))
        check(abs(pk - 0.2e6) < 2 * want / 4096 + 1e3, f"{name}: tone at {pk / 1e3:.1f} kHz, want 200")
        check(0.9 * want / 1e6 < ms_s, f"{name}: {ms_s:.2f} MS/s delivered")

    c.cmd(S.CMD_SET_FREQ, struct.pack("<d", 5785.25e6))       # 5 GHz, no wrap
    c.expect(S.PKT_ACK, S.CMD_SET_FREQ)
    c.cmd(S.CMD_START)
    capture(c, 0.3)
    c.cmd(S.CMD_STOP)
    cmds = [x for m in made for x in m.cmds]
    for want in ("G 50", "D 0", "L 2", "W 40", "F 2448", "O 300", "F 2438", "O 0", "F 5786"):
        check(want in cmds, f"C5 command {want} missing")
    check(not any(x.startswith("F 30") for x in cmds), "out of range tune sent")
    check(all(m.mode == proto.MODE_RI8 for m in made), "source not opened in RI8")
    c.s.close()
    time.sleep(0.2)

    for name, ms_s, pk in rows:
        print(f"  {name:>12}  {ms_s:6.2f} MS/s  tone {pk / 1e3:8.1f} kHz")
    for e in errs:
        print("  FAIL", e)
    print(f"{'PASS' if not errs else 'FAIL'} sdrpp_server")
    return 1 if errs else 0


if __name__ == "__main__":
    raise SystemExit(main())
