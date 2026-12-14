"""The bridge as one complex I/Q stream at any rate and centre, shared by the SDR++
server and the rtl_tcp server.

The P4 always sends the raw pads (RI8, 40 MS/s, 40 MB/s); everything else is done
here: 40 MS/s goes out as is, lower rates through dsp.Channelizer with the C5's LO
moved off the band (dsp.lo_offset) so its DC spike is not in the picture.

The C5 is on only between start() and stop(). Settings made while stopped are
applied at start().
"""

from __future__ import annotations

import queue
import threading
import time

import numpy as np

from . import bands, dsp, proto
from .pipeline import BridgeSource, SourceError

WIDTH_AUTO = 0


class IqStream:
    def __init__(self, log=print, make_source=None) -> None:
        self.log = log
        self.make_source = make_source or BridgeSource
        self.rate = 20_000_000
        self.fc: float | None = None
        self.gain: int | None = None            # None: as the C5 has it
        self.lane: int | None = None
        self.width = WIDTH_AUTO                 # 0 auto, else 20 or 40 MHz
        self.dc_hold = True
        self.dc_out = True                      # offset tuning
        self.src = None
        self.lost = 0
        self._last_seq: int | None = None
        self._q: queue.Queue = queue.Queue(maxsize=256)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._chan: dsp.Channelizer | None = None
        self._lo_hz = 0

    # -- settings

    @property
    def running(self) -> bool:
        return self.src is not None

    @property
    def raw(self) -> bool:
        return self.rate >= dsp.FS_IN

    def width_mhz(self) -> int:
        if self.width:
            return self.width
        reach = dsp.lo_offset(self.rate) + self.rate / 2 if self.dc_out else self.rate / 2
        return 40 if reach > 9_000_000 or self.raw else 20      # 20 MHz filter: about +-10 MHz

    def set_rate(self, rate: int) -> None:
        self.rate = dsp.FS_IN if rate >= dsp.FS_IN else dsp.snap_rate(rate)
        if self.running:
            self._command(f"W {self.width_mhz()}")
            self._retune()

    def tune(self, hz: float) -> tuple[bool, str]:
        ok, note = bands.check(int(round(hz)))
        if ok:
            self.fc = hz
            if self.running:
                self._retune()
        return ok, note

    def radio(self, line: str) -> None:
        """G, L, W or D, kept for the next start and sent now if running."""
        key, val = line.split()
        if key == "G":
            self.gain = int(val)
        elif key == "L":
            self.lane = int(val)
        elif key == "W":
            self.width = int(val)
            line = f"W {self.width_mhz()}"
        elif key == "D":
            self.dc_hold = bool(int(val))
        if self.running:
            self._command(line)

    def _command(self, line: str) -> None:
        with self._lock:
            if self.src is None:
                return
            try:
                self.src.command(line)
            except SourceError as e:
                self.log(f"iq: ERROR {e}")

    def _retune(self) -> None:
        """LO = centre + offset, on the C5's 1 kHz grid; the channelizer takes the rest."""
        if self.fc is None:
            shift = 0.0                         # untuned: the centre of whatever the C5 has
        else:
            off = dsp.lo_offset(self.rate) if self.dc_out else 0
            mhz, khz = bands.split(int(round(self.fc + off)))
            self._lo_hz = mhz * 1_000_000 + khz * 1000
            self._command(f"F {mhz}")
            self._command(f"O {khz}")
            shift = self.fc - self._lo_hz
        old, self._chan = self._chan, None if self.raw else dsp.Channelizer(self.rate, shift)
        if old:
            old.close()

    # -- running

    def start(self) -> bool:
        if self.running:
            return True
        try:
            src = self.make_source(proto.MODE_RI8)
        except SourceError as e:
            self.log(f"iq: ERROR {e}")
            return False
        self._stop.clear()
        self._q = queue.Queue(maxsize=256)
        self.lost, self._last_seq = 0, None
        with self._lock:
            self.src = src
        self._command(f"W {self.width_mhz()}")
        for line in ([] if self.gain is None else [f"G {self.gain}"]) + \
                    ([] if self.lane is None else [f"L {self.lane}"]) + [f"D {int(self.dc_hold)}"]:
            self._command(line)
        self._retune()
        threading.Thread(target=self._reader, args=(src,), daemon=True, name="iq-usb").start()
        return True

    def stop(self) -> None:
        self._stop.set()
        with self._lock:
            src, self.src = self.src, None
        if src is not None:
            src.close()
        if self._chan:
            self._chan.close()
            self._chan = None

    def _reader(self, src) -> None:
        """USB in its own thread, so a slow DSP step never stalls the bus. Sequence gaps
        count from 2.5 s after the first block: blocks the P4 held from before this
        start arrive first, with older numbers (as in the SDR view, 2026-10-24)."""
        settled = None
        while not self._stop.is_set():
            try:
                with self._lock:
                    if self.src is not src:
                        return
                    data = src.read()
            except SourceError as e:
                self.log(f"iq: ERROR {e}")
                return
            if not data:
                continue
            mv = memoryview(data)
            for off in range(0, len(data) - proto.BLOCK_BYTES + 1, proto.BLOCK_BYTES):
                h = proto.parse_header(mv[off:off + proto.BLOCK_BYTES])
                if not h or h.mode != proto.MODE_RI8:
                    continue
                now = time.monotonic()
                if settled is None:
                    settled = now + 2.5          # C5 boot and the P4 command replay at 1.5 s
                if (now > settled and self._last_seq is not None
                        and h.seq != (self._last_seq + 1) & 0xFFFFFFFF):
                    self.lost += (h.seq - self._last_seq - 1) & 0xFFFFFFFF
                self._last_seq = h.seq
                try:
                    self._q.put(np.frombuffer(data, np.uint8, h.payload_bytes, off + proto.HEADER_BYTES),
                                timeout=0.5)
                except queue.Full:
                    self.lost += 1

    def read(self, timeout: float = 0.25):
        """("i8", interleaved int8) at 40 MS/s, ("c64", complex64) below, or None."""
        try:
            parts = [self._q.get(timeout=timeout)]
        except queue.Empty:
            return None
        while len(parts) < 32:
            try:
                parts.append(self._q.get_nowait())
            except queue.Empty:
                break
        raw = np.concatenate(parts)
        chan = self._chan
        if chan is None:
            return ("i8", dsp.ri8_to_i8(raw)) if self.raw else None
        try:
            y = chan.process(dsp.ri8_to_c64(raw))
        except RuntimeError:                    # retuned or stopped under us: the pool is gone
            return None
        return ("c64", y) if len(y) else None
