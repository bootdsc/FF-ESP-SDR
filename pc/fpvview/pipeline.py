"""Sources and the decode thread. Headless: the window only reads `latest`.

A source yields bytes holding whole 64 KiB device blocks. The pipeline checks
each header, resets the decoder on any gap, unpacks, decodes, and keeps only the
newest finished frame, so a slow display drops frames instead of lagging.
"""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass

import numpy as np

from . import proto, synth
from .cvbs import Decoder, bob
from .meter import Meter
from .standards import NTSC, PAL


class SourceError(Exception):
    pass


class DemoSource:
    """Precomputed test signal, paced to real time."""

    label = "Demo"

    def __init__(self, std_name: str, mode: int) -> None:
        self.std = PAL if std_name == "PAL" else NTSC
        self.mode = mode
        self.blocks = synth.demo_blocks(self.std, mode)
        h = proto.parse_header(self.blocks[0])
        self.block_s = h.samples * proto.MODE_DECIMATION[mode] / h.rate_hz
        self.i = 0
        self.t0 = time.perf_counter()
        self.sent = 0

    def read(self) -> bytes | None:
        due = self.t0 + self.sent * self.block_s
        wait = due - time.perf_counter()
        if wait > 0:
            time.sleep(min(wait, 0.05))
            if due > time.perf_counter():
                return None
        out = []
        stamp = (time.perf_counter_ns() // 1000 & 0xFFFFFFFF).to_bytes(4, "little")
        for _ in range(8):
            b = bytearray(self.blocks[self.i % len(self.blocks)])
            b[8:12] = (self.sent & 0xFFFFFFFF).to_bytes(4, "little")     # continuous seq
            b[32:36] = stamp                                            # t_first_us
            b[36:40] = stamp                                            # t_done_us
            out.append(bytes(b))
            self.i += 1
            self.sent += 1
        return b"".join(out)

    def set_mode(self, mode: int) -> None:
        self.__init__(self.std.name, mode)

    def status(self):
        return None

    def close(self) -> None:
        pass


class BridgeSource:
    label = "Bridge"

    def __init__(self, mode: int) -> None:
        try:
            from .usb_link import Bridge, LinkError
        except ImportError as e:
            raise SourceError(str(e)) from None
        self._err = LinkError
        try:
            self.dev = Bridge()
            self.dev.set_mode(mode)
            self.dev.set_power(True)        # C5 boots; the lease below keeps it on
        except LinkError as e:
            raise SourceError(str(e)) from None
        self._renewed = time.perf_counter()
        self.c5_on = True
        self.last_status = None
        self.rtt_ms = 0.0

    def read(self) -> bytes | None:
        try:
            now = time.perf_counter()
            if now - self._renewed >= 1.0:  # renew well inside the P4's lease
                st = self.dev.status()
                self.rtt_ms = (time.perf_counter() - now) * 1000
                self.last_status = st
                self.c5_on = bool(st and st.c5_power)
                self._renewed = now
            return self.dev.read()
        except self._err as e:
            raise SourceError(str(e)) from None

    def set_mode(self, mode: int) -> None:
        self.dev.set_mode(mode)

    def command(self, line: str) -> None:
        try:
            self.dev.c5_command(line)
        except self._err as e:
            raise SourceError(str(e)) from None

    def status(self):
        try:
            return self.dev.status()
        except self._err:
            return None

    def close(self) -> None:
        try:
            self.dev.set_power(False)       # the lease would end it anyway, in 5 s
        except self._err:
            pass
        self.dev.close()


@dataclass
class Stats:
    source: str = ""
    mode: str = ""
    rate_ms: float = 0.0        # raw bus, MS/s, from the P4's own count
    mb_s: float = 0.0
    drops_rx: int = 0
    drops_usb: int = 0
    gaps: int = 0
    fields_s: float = 0.0
    std: str = ""
    signal: str = "no data"
    lock: float = 0.0
    color: bool = False
    error: str = ""


class Pipeline(threading.Thread):
    def __init__(self, make_source, standard: str = "auto", color: bool = True) -> None:
        super().__init__(name="pipeline", daemon=True)
        self.make_source = make_source
        self.decoder = Decoder(standard, color)
        self.stats = Stats()
        self.latest: np.ndarray | None = None
        self.frame_no = 0
        self._stop = threading.Event()
        self._mode_req: int | None = None
        self._times: deque = deque(maxlen=60)
        self.meter = Meter()
        self.windows: deque = deque(maxlen=3600)    # one per second, newest last; memory only

    def stop(self) -> None:
        self._stop.set()

    def request_mode(self, mode: int) -> None:
        self._mode_req = mode

    def run(self) -> None:
        st = self.stats
        try:
            src = self.make_source()
        except SourceError as e:
            st.error = str(e)
            return
        st.source = src.label
        last_seq = None
        bytes_n, t_rate = 0, time.perf_counter()
        try:
            while not self._stop.is_set():
                if self._mode_req is not None:
                    src.set_mode(self._mode_req)
                    self._mode_req = None
                    self.decoder.reset()
                    last_seq = None
                data = src.read()
                now = time.perf_counter()
                if now - t_rate >= 1.0:
                    st.mb_s = bytes_n / (now - t_rate) / 1e6
                    bytes_n, t_rate = 0, now
                    st.signal = self.decoder.state.signal if st.mb_s > 0 else "no data"
                if self.meter.tick(getattr(src, "last_status", None), getattr(src, "rtt_ms", 0.0),
                                   st.mb_s, (st.drops_rx, st.drops_usb), st.gaps):
                    self.windows.append(self.meter.window)
                if not data:
                    continue
                bytes_n += len(data)
                parts, rate = [], 0.0
                for off in range(0, len(data) - proto.BLOCK_BYTES + 1, proto.BLOCK_BYTES):
                    blk = memoryview(data)[off:off + proto.BLOCK_BYTES]
                    h = proto.parse_header(blk)
                    if h is None:
                        st.gaps += 1
                        self.decoder.reset()
                        parts, last_seq = [], None
                        continue
                    if h.mode == proto.MODE_T:
                        last_seq = h.seq
                        continue
                    if h.gap or (last_seq is not None and h.seq != (last_seq + 1) & 0xFFFFFFFF):
                        if parts:
                            self._decode(np.concatenate(parts), rate)
                        parts = []
                        st.gaps += 1
                        self.decoder.reset()
                    last_seq = h.seq
                    self.meter.block(h)
                    st.mode = proto.MODE_NAMES[h.mode]
                    st.drops_rx, st.drops_usb = h.drops_rx, h.drops_usb
                    st.rate_ms = h.rate_hz / 1e6
                    rate = h.rate_hz / proto.HALF_RATE_FACTOR
                    pay = np.frombuffer(blk, np.uint8, h.payload_bytes, proto.HEADER_BYTES)
                    parts.append(proto.unpack_half(h.mode, pay))
                if parts and rate:
                    self._decode(np.concatenate(parts), rate)
        except SourceError as e:
            st.error = str(e)
        finally:
            src.close()
            self.decoder.close()

    def _decode(self, x: np.ndarray, rate: float) -> None:
        fields = self.decoder.feed(x, rate)
        for f in fields:
            self.meter.field(f.decode_ms / 1000.0, f.line_lock)
            self.latest = bob(f)
            self.frame_no += 1
            now = time.perf_counter()
            self._times.append(now)
            st = self.stats
            st.std, st.lock, st.color = f.std.name, f.line_lock, f.color
            st.signal = "locked"
            if len(self._times) > 1:
                st.fields_s = (len(self._times) - 1) / (self._times[-1] - self._times[0])
