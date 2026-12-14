"""PC side DSP for the raw 40 MS/s pad stream (P4 mode RI8): one complex sample per
byte, I in the high nibble, Q in the low, signed 4 bit.

Channelizer: overlap-save FFT filter that shifts, low-passes and decimates in one
step. N = 50000 point FFT (800 Hz bins at 40 MS/s), 10001 tap Kaiser low-pass
(transition about 23 kHz), output any rate that is a multiple of 4 kHz. The
centre is moved in whole bins plus a fine rotation for the remainder, so it tunes
to the Hz. Blocks run in a thread pool (scipy.fft releases the GIL).

Offset tuning: the C5's own DC spike and its +-150 kHz hump sit at its LO. The
LO is put just above the wanted band, so the spike falls outside what is sent.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor

import numpy as np
import scipy.fft as sfft
from scipy.signal import firwin

FS_IN = 40_000_000
N = 50_000
OV = 10_000                         # filter length - 1
STEP = N - OV
BIN_HZ = FS_IN / N                  # 800 Hz
RATE_STEP_HZ = int(BIN_HZ * N / OV)  # 4 kHz: OV * nout / N must be whole
DC_GUARD_HZ = 300_000               # C5 DC hump is about +-150 kHz (measured 2026-10-24)

_SEXT = ((np.arange(16) ^ 8) - 8).astype(np.float32)
_B = np.arange(256)
LUT_C64 = ((_SEXT[_B >> 4] + 1j * _SEXT[_B & 15]) / 8).astype(np.complex64)
LUT_I8 = np.stack([_SEXT[_B >> 4] * 16, _SEXT[_B & 15] * 16], axis=1).astype(np.int8)   # I, Q at full scale 128


def ri8_to_c64(raw: np.ndarray) -> np.ndarray:
    return LUT_C64[raw]


def ri8_to_i8(raw: np.ndarray) -> np.ndarray:
    """Interleaved int8 I, Q; value / 128 = full scale +-1. Lossless."""
    return LUT_I8[raw].ravel()


def c64_to_i16(x: np.ndarray) -> np.ndarray:
    """Interleaved int16 I, Q; value / 32768 = full scale +-1."""
    return np.clip(x.view(np.float32) * 32768.0, -32768, 32767).astype(np.int16)


def snap_rate(rate: float) -> int:
    return max(RATE_STEP_HZ, int(round(rate / RATE_STEP_HZ)) * RATE_STEP_HZ)


def lo_offset(rate: int) -> int:
    """LO above the band by half the band plus the DC guard, on a 4 kHz grid (whole
    800 Hz bins and whole kHz for the C5's O command). 0 at the full input rate."""
    if rate >= FS_IN:
        return 0
    off = rate / 2 + DC_GUARD_HZ
    return int(np.ceil(off / 4000) * 4000)


_TAPS: dict[int, np.ndarray] = {}


def _lowpass_fft(rate: int) -> np.ndarray:
    if rate not in _TAPS:
        h = firwin(OV + 1, 0.49 * rate, fs=FS_IN, window=("kaiser", 9.0))
        _TAPS[rate] = sfft.fft(h.astype(np.float32), N).astype(np.complex64)
    return _TAPS[rate]


class Channelizer:
    """40 MS/s complex in, `rate` out, with the input frequency `shift_hz` (relative
    to the input centre) moved to zero."""

    def __init__(self, rate: int, shift_hz: float, workers: int = 4) -> None:
        self.rate = snap_rate(rate)
        nout = self.rate * N // FS_IN
        self.nout, self.drop = nout, OV * nout // N
        self.keep = nout - self.drop
        k0 = int(round(shift_hz / BIN_HZ))
        resid = shift_hz - k0 * BIN_HZ
        j = np.rint(sfft.fftfreq(nout) * nout).astype(np.int64)
        self.idx = (k0 + j) % N
        self.h = (_lowpass_fft(self.rate)[j % N] * (nout / N)).astype(np.complex64)
        m = np.arange(self.keep)
        self.rot = np.exp(-2j * np.pi * resid * m / self.rate).astype(np.complex64)
        self.k0, self.resid = k0, resid
        self.blocks = 0
        self.buf = np.zeros(OV, np.complex64)            # history; the first block starts on zeros
        self.pool = ThreadPoolExecutor(workers) if workers > 1 else None

    def _one(self, s: int) -> np.ndarray:
        X = sfft.fft(self.buf[s:s + N])
        return sfft.ifft(X[self.idx] * self.h)[self.drop:]

    def process(self, x: np.ndarray) -> np.ndarray:
        self.buf = np.concatenate((self.buf, x))
        nb = (len(self.buf) - OV) // STEP
        if nb <= 0:
            return np.zeros(0, np.complex64)
        starts = [i * STEP for i in range(nb)]
        ys = list(self.pool.map(self._one, starts)) if self.pool else [self._one(s) for s in starts]
        g = self.blocks + np.arange(nb, dtype=np.float64)
        turns = (self.k0 * g * STEP / N) % 1.0 + (self.resid * g * self.keep / self.rate) % 1.0
        phase = np.exp(-2j * np.pi * turns).astype(np.complex64)
        out = np.concatenate([y.astype(np.complex64) * (p * self.rot) for y, p in zip(ys, phase)])
        self.blocks += nb
        self.buf = self.buf[nb * STEP:]
        return out

    def close(self) -> None:
        if self.pool:
            self.pool.shutdown(wait=False)
