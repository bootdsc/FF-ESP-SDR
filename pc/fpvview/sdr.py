"""SDR side: raw I/Q from the C5 through the bridge, as spectra. Headless.

The P4 sends int8 I/Q at the bus rate over 4 (S10) or 8 (S5). Each spectrum row
is the average power of consecutive Hann-windowed FFTs over 1/rows_per_s of
signal, in dB, zero frequency centred. Rows are kept in memory only.
"""

from __future__ import annotations

import threading
import time
from collections import deque

import numpy as np

from . import proto
from .pipeline import SourceError


class SdrDemoSource:
    """Synthetic I/Q blocks: two carriers at fixed RF (2438.2 and 2433.9 MHz) over
    noise, seen from the LO the F and O commands set, quantized like the C5 pads."""

    label = "SDR demo"
    TONES = ((2_438_200_000, 0.25), (2_433_900_000, 0.08))

    def __init__(self, mode: int = proto.MODE_S10, bus_hz: int = 40_000_000) -> None:
        self.mode, self.bus_hz = mode, bus_hz
        self.fs = bus_hz / proto.MODE_DECIMATION[mode]
        self.n = (proto.PAYLOAD_BYTES // 5 * 4 if mode == proto.MODE_S20 else
                  proto.PAYLOAD_BYTES if mode == proto.MODE_RI8 else proto.PAYLOAD_BYTES // 2)
        self.t0, self.sent = time.perf_counter(), 0
        self.freq_mhz, self.offset_khz = 2437, 0
        self._build()

    def _build(self) -> None:
        self.k = 0
        self.rng = np.random.default_rng(5)
        self.loop = [self._block() for _ in range(60)]     # precomputed: generating live is too slow

    def _block(self) -> bytes:
        t = (self.k + np.arange(self.n)) / self.fs
        self.k += self.n
        lo = self.freq_mhz * 1_000_000 + self.offset_khz * 1000
        x = sum(a * np.exp(2j * np.pi * (f - lo) * t) for f, a in self.TONES)
        burst = (self.k // 200000) % 3 == 0                    # a bursty "packet" signal
        if burst:
            x = x + 0.15 * (self.rng.standard_normal(self.n) + 1j * self.rng.standard_normal(self.n))
        x = x + 0.03 * (self.rng.standard_normal(self.n) + 1j * self.rng.standard_normal(self.n))
        if self.mode == proto.MODE_S20:
            pay = proto.pack_s20(x)
        elif self.mode == proto.MODE_RI8:
            i = np.clip(np.round(x.real * 8), -8, 7).astype(np.int64) & 15
            q = np.clip(np.round(x.imag * 8), -8, 7).astype(np.int64) & 15
            pay = (i << 4 | q).astype(np.uint8).tobytes()
        else:
            iq = np.empty(2 * self.n, np.int8)
            iq[0::2] = np.clip(np.round(x.real * 128), -128, 127)
            iq[1::2] = np.clip(np.round(x.imag * 128), -128, 127)
            pay = iq.tobytes()
        h = proto.Header(proto.MAGIC, proto.VERSION, self.mode, 0, self.sent & 0xFFFFFFFF,
                         len(pay), self.n, 0, 0, self.bus_hz, bits_seen=0xFF, c5_power=1)
        self.sent += 1
        return proto.pack_header(h) + pay.ljust(proto.PAYLOAD_BYTES, b"\0")

    def read(self) -> bytes | None:
        due = self.t0 + self.sent * self.n / self.fs
        if due > time.perf_counter():
            time.sleep(min(due - time.perf_counter(), 0.02))
            return None
        out = []
        for _ in range(4):
            b = bytearray(self.loop[self.sent % len(self.loop)])
            b[8:12] = (self.sent & 0xFFFFFFFF).to_bytes(4, "little")
            out.append(bytes(b))
            self.sent += 1
        return b"".join(out)

    def command(self, line: str) -> None:
        key, _, val = line.partition(" ")
        if key == "F":
            self.freq_mhz, self.offset_khz = int(val), 0     # the C5 clears its offset on a retune
        elif key == "O":
            self.offset_khz = int(val)
        else:
            return
        self._build()

    def set_mode(self, mode: int) -> None:
        self.__init__(mode, self.bus_hz)

    def close(self) -> None:
        pass


class SdrPipeline(threading.Thread):
    DC_KHZ = 78                 # either side of zero frequency: the C5's own LO and DC residue

    def __init__(self, make_source, fft: int = 1024, rows_per_s: int = 25, keep_rows: int = 1200) -> None:
        super().__init__(name="sdr", daemon=True)
        self.make_source = make_source
        self.rows_per_s = rows_per_s        # read per row, so the GUI may change it while running
        self.rows: deque = deque(maxlen=keep_rows)      # newest last, dB, centred; cleared on an FFT size change
        self.row_no = 0
        self.fs = 0.0
        self.freq_mhz = 0
        self.offset_khz = 0
        self.mb_s = 0.0
        # Gaps and drops count from 0.5 s after the first row. The P4's own drop
        # counters run from its boot, and a cold start drops a few blocks in the
        # first ~100 ms while the PC catches up (measured 2026-10-24).
        self.gaps = 0
        self.drops = (0, 0)
        self._drops0 = (0, 0)
        self._settled = float("inf")
        self.error = ""
        self._buf = np.zeros(0, np.complex64)
        self._set_fft(fft)
        self._fft_req: int | None = None
        self._cmds: deque = deque()
        self._stop = threading.Event()

    @property
    def center_hz(self) -> int:
        return self.freq_mhz * 1_000_000 + self.offset_khz * 1000

    def stop(self) -> None:
        self._stop.set()

    def command(self, line: str) -> None:
        """Queue a C5 command (F <MHz>, O <kHz>, G <index>, W <20|40>, L <lane>, D <0|1>)."""
        self._cmds.append(line)

    def set_fft(self, n: int) -> None:
        self._fft_req = n

    def _set_fft(self, n: int) -> None:
        self.fft = n
        self._win = np.hanning(n).astype(np.float32)
        self._win_power = float((self._win ** 2).sum())
        self._acc = np.zeros(n, np.float64)
        self._acc_n = self._acc_samples = 0
        self.rows.clear()

    def _spectra(self, x: np.ndarray) -> None:
        self._buf = np.concatenate([self._buf, x]) if len(self._buf) else x
        n = len(self._buf) // self.fft
        if not n or not self.fs:
            return
        frames = self._buf[: n * self.fft].reshape(n, self.fft)
        frames = (frames - frames.mean(axis=1, keepdims=True)) * self._win    # DC offset out
        self._buf = self._buf[n * self.fft:]
        p = np.abs(np.fft.fft(frames, axis=1)) ** 2
        self._acc += p.sum(axis=0)
        self._acc_n += n
        self._acc_samples += n * self.fft
        if self._acc_samples >= self.fs / self.rows_per_s:
            row = np.fft.fftshift(self._acc / self._acc_n / self._win_power)
            c = self.fft // 2
            d = min(max(1, round(self.DC_KHZ * 1e3 * self.fft / self.fs)), c - 2)
            row[c - d:c + d + 1] = np.linspace(row[c - d - 1], row[c + d + 1], 2 * d + 3)[1:-1]
            self.rows.append((10 * np.log10(row + 1e-12)).astype(np.float32))
            self.row_no += 1
            if self.row_no == 1:
                self._settled = time.perf_counter() + 0.5
            self._acc[:] = 0
            self._acc_n = self._acc_samples = 0

    def run(self) -> None:
        try:
            src = self.make_source()
        except SourceError as e:
            self.error = str(e)
            return
        last_seq, nbytes, t_rate = None, 0, time.perf_counter()
        try:
            while not self._stop.is_set():
                if self._fft_req:
                    self._set_fft(self._fft_req)
                    self._fft_req = None
                while self._cmds:
                    line = self._cmds.popleft()
                    if line.startswith("F"):
                        self.freq_mhz, self.offset_khz = int(line.split()[1]), 0   # the C5 clears its offset on a retune
                    elif line.startswith("O"):
                        self.offset_khz = int(line.split()[1])
                    src.command(line)
                data = src.read()
                now = time.perf_counter()
                if now - t_rate >= 1.0:
                    self.mb_s, nbytes, t_rate = nbytes / (now - t_rate) / 1e6, 0, now
                if not data:
                    continue
                nbytes += len(data)
                for off in range(0, len(data) - proto.BLOCK_BYTES + 1, proto.BLOCK_BYTES):
                    blk = memoryview(data)[off:off + proto.BLOCK_BYTES]
                    h = proto.parse_header(blk)
                    if h is None or h.mode not in proto.SDR_MODES:
                        continue
                    if h.gap or (last_seq is not None and h.seq != (last_seq + 1) & 0xFFFFFFFF):
                        self.gaps += 1
                        self._buf = np.zeros(0, np.complex64)
                    last_seq = h.seq
                    if time.perf_counter() < self._settled:
                        self._drops0 = (h.drops_rx, h.drops_usb)
                        self.gaps = 0
                    self.drops = (h.drops_rx - self._drops0[0], h.drops_usb - self._drops0[1])
                    if h.rate_hz:
                        self.fs = h.rate_hz / proto.MODE_DECIMATION[h.mode]
                    pay = np.frombuffer(blk, np.uint8, h.payload_bytes, proto.HEADER_BYTES)
                    self._spectra(proto.unpack_iq(h.mode, pay))
        except SourceError as e:
            self.error = str(e)
        finally:
            src.close()

    def peaks(self, count: int = 3, rows: int = 10) -> list[tuple[float, float]]:
        """Strongest bins of the recent average: (MHz from centre, dB)."""
        if not self.rows or not self.fs:
            return []
        recent = [r for r in list(self.rows)[-rows:] if len(r) == self.fft]
        if not recent:
            return []
        avg = np.mean(recent, axis=0)
        idx = np.argsort(avg)[::-1]
        out, used = [], []
        for i in idx:
            if all(abs(i - u) > self.fft // 64 for u in used):
                used.append(i)
                out.append(((i - self.fft / 2) * self.fs / self.fft / 1e6, float(avg[i])))
            if len(out) == count:
                break
        return out
