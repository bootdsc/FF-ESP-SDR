"""Composite video decoder: bus samples in, one picture per field out.

Pipeline per field: slice sync at half the sync depth, measure the line period,
find the field from its broad pulses, lock each line to its hsync edge with a
flywheel for missed edges, clamp to the back porch, scale by the measured sync
depth, then demodulate chroma against each line's own burst (PAL switch from the
burst swing, PAL delay line by averaging line pairs) and resample the active
line to a fixed width. Headless; no tkinter here.
"""

from __future__ import annotations

import time
from collections import deque
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field

import cv2
import numpy as np

from .standards import NTSC, PAL, Standard, by_line_us

WIDTH = 720


@dataclass
class Field:
    image: np.ndarray       # rows x WIDTH x 3, uint8
    second: bool            # starts half a line late (the other field of the frame)
    std: Standard
    line_lock: float        # share of lines whose own sync edge was found
    color: bool
    line_us: float
    decode_ms: float = 0.0  # time spent in _field, on its worker thread


@dataclass
class State:
    signal: str = "no data"     # no data, no signal, no line sync, no field sync, locked
    std: str = ""
    line_us: float = 0.0
    tip: float = 0.0
    blank: float = 0.0
    fields: int = 0
    extra: dict = field(default_factory=dict)


_YUV2RGB = np.array([[1.0, 0.0, 1.140],
                     [1.0, -0.395, -0.581],
                     [1.0, 2.032, 0.0]], np.float32)


def _box2(z: np.ndarray, n: int) -> np.ndarray:
    """Two cascaded centered moving averages of length n along axis 1.
    Complex rows in, rows x cols x 2 float32 (re, im) out."""
    f = np.ascontiguousarray(z, np.complex64).view(np.float32).reshape(z.shape[0], z.shape[1], 2)
    f = cv2.boxFilter(f, -1, (n, 1), borderType=cv2.BORDER_REPLICATE)
    return np.ascontiguousarray(cv2.boxFilter(f, -1, (n, 1), borderType=cv2.BORDER_REPLICATE))


def _box_len(fsc: float, fs: float) -> int:
    """Odd box length with nulls on the subcarrier (luma leaking into the
    baseband) and so on twice it (the mixing image). Odd keeps it centered: half a
    sample of lag would leave subcarrier in the luma after the notch."""
    r = fsc / fs
    best, err = 9, 1.0
    for n in range(5, 22, 2):
        e = abs(n * r - round(n * r))
        if round(n * r) >= 1 and e < err - 1e-3:
            best, err = n, e
    return best


class Decoder:
    def __init__(self, standard: str = "auto", color: bool = True, workers: int = 2) -> None:
        self.standard = standard
        self.color = color
        self.state = State()
        self.pool = ThreadPoolExecutor(workers, "field") if workers > 1 else None
        self.pending: deque = deque()
        self.reset()

    def reset(self) -> None:
        self.pending.clear()        # fields from before a gap are dropped
        self.buf = np.zeros(0, np.float32)
        self.base = 0
        self.odd = None
        self.last_start = -1e18
        self.slice = None
        self.fs = 0.0

    # ---- input ----

    def feed(self, x: np.ndarray, fs: float) -> list[Field]:
        x = np.asarray(x, np.float32)
        if fs > 25e6:                       # work at half rate: pair average
            if self.odd is not None:
                x = np.concatenate([[self.odd], x])
                self.odd = None
            if len(x) % 2:
                self.odd = x[-1]
                x = x[:-1]
            x = 0.5 * (x[0::2] + x[1::2])
            fs = fs / 2
        if self.fs and abs(fs - self.fs) > 0.01 * self.fs:
            self.reset()
        self.fs = fs
        self.buf = np.concatenate([self.buf, x]) if len(self.buf) else x
        return self._run()

    def _grid(self, std: Standard, fs: float, n: int, lw: int) -> dict:
        """Per (standard, rate) constants: pixel grid, row map, oscillators."""
        key = (std.name, fs, n, lw)
        if getattr(self, "_gkey", None) != key:
            us = fs * 1e-6
            w = 2 * np.pi * std.fsc_hz / fs
            grid = std.active_start_us * us + np.arange(WIDTH) * (std.active_us * us / WIDTH)
            self._g = {
                "grid": grid.astype(np.float32),
                "my": np.repeat(np.arange(n, dtype=np.float32)[:, None], WIDTH, axis=1),
                "lo": np.exp(-1j * w * np.arange(lw)).astype(np.complex64),
            }
            self._gkey = key
        return self._g

    # ---- core ----

    def _trim(self, keep_from: int) -> None:
        keep_from = int(max(0, min(keep_from, len(self.buf))))
        self.buf = self.buf[keep_from:]
        self.base += keep_from

    def _run(self) -> list[Field]:
        fs, x, st = self.fs, self.buf, self.state
        us = fs * 1e-6
        field_len = int(312.5 * 64 * us)
        if len(x) < field_len // 2:
            return []
        sub = x[::61]
        tip, hi = np.percentile(sub, 1), np.percentile(sub, 99.5)
        if hi - tip < 4:
            st.signal = "no signal"
            self._trim(len(x) - field_len)
            return []
        sl = self.slice if self.slice is not None and tip < self.slice < hi else tip + 0.12 * (hi - tip)

        low = (x < sl).view(np.int8)
        d = np.diff(low)
        falls = np.flatnonzero(d == 1) + 1
        rises = np.flatnonzero(d == -1) + 1
        j = np.searchsorted(rises, falls)
        ok = j < len(rises)
        falls = falls[ok]
        widths = (rises[j[ok]] - falls) / us
        a, b = x[falls - 1], x[falls]
        tfall = (falls - 1) + (a - sl) / np.maximum(a - b, 1e-6)

        h_t = tfall[(widths > 3.4) & (widths < 6.5)]
        b_t = tfall[widths > 14]
        dh = np.diff(h_t) / us
        dh = dh[(dh > 55) & (dh < 72)]
        if len(dh) < 20:
            st.signal = "no line sync"
            self.slice = None
            self._trim(len(x) - field_len)
            return []
        med = np.median(dh)
        line_us = float(dh[np.abs(dh - med) < 0.01 * med].mean())
        std = PAL if self.standard == "PAL" else NTSC if self.standard == "NTSC" else by_line_us(line_us)
        H = line_us * us

        # Re-centre the slice between measured tip and blank for the next pass.
        hs = h_t[: min(len(h_t), 200)]
        hs = hs[hs + 12 * us < len(x)]
        porch = (hs[:, None] + np.arange(int(std.porch_us[0] * us), int(std.porch_us[1] * us))).astype(np.int64)
        blank = float(np.median(x[porch]))
        tips = float(np.median(x[(hs + 2.0 * us).astype(np.int64)]))
        self.slice = 0.5 * (tips + blank)
        st.std, st.line_us, st.tip, st.blank = std.name, line_us, tips, blank

        if len(b_t) == 0:
            st.signal = "no field sync"
            self._trim(len(x) - field_len)
            return []
        starts = b_t[np.concatenate([[True], np.diff(b_t) > 3 * H])]

        n = std.active_lines
        lw = int(H) + 4
        grid = self._grid(std, fs, n, lw)
        for s in starts:
            if self.base + s <= self.last_start + 4 * H:
                continue
            first = s + std.first_active_after_vsync * H
            end = int(first + (n + 3) * H) + lw
            if end > len(x):
                break
            a = max(0, int(s) - 2)
            hs = h_t[(h_t >= a) & (h_t < end)] - a
            args = (x[a:end], hs, s - a, first - a, H, std, line_us, self.base + a, fs, grid, self.color)
            if self.pool:
                self.pending.append(self.pool.submit(self._field, *args))
            else:
                self.pending.append(self._field(*args))
            self.last_start = self.base + s
            st.signal = "locked"

        later = [s for s in starts if self.base + s > self.last_start + 4 * H]
        keep = later[0] - 2 * H if later else len(x) - 0.6 * field_len
        self._trim(keep)
        return self._collect(block=False)

    def _collect(self, block: bool) -> list[Field]:
        out = []
        while self.pending:
            p = self.pending[0]
            if isinstance(p, Future):
                if not block and not p.done():
                    break
                p = p.result()
            self.pending.popleft()
            if p is not None:
                out.append(p)
                self.state.fields += 1
        return out

    def flush(self) -> list[Field]:
        """Every field still being decoded, in order."""
        return self._collect(block=True)

    def close(self) -> None:
        if self.pool:
            self.pool.shutdown(wait=True, cancel_futures=True)
            self.pool = None

    @staticmethod
    def _field(x, h_t, s, first, H, std: Standard, line_us, base, fs, k, use_color) -> Field | None:
        """One field from its own slice of samples. Pure, so it runs on a worker."""
        t_start = time.perf_counter()
        us = fs * 1e-6
        n = std.active_lines
        k0 = np.searchsorted(h_t, first)
        if k0 >= len(h_t):
            return None
        t0 = h_t[k0]
        second = 0.25 < ((t0 - s) / H) % 1.0 < 0.75

        # Flywheel: each line is predicted from the last one, then snapped to a
        # found edge if one is close; a missed edge keeps the prediction.
        seg = h_t[k0:max(k0 + 1, np.searchsorted(h_t, t0 + (n + 1) * H))].tolist()
        last = len(seg) - 1
        te = [0.0] * n
        hits = 0
        t, j, tol = float(t0), 0, 0.8 * us
        for i in range(n):
            while j < last and seg[j + 1] <= t:
                j += 1
            a, b = seg[j], seg[min(j + 1, last)]
            best = a if abs(a - t) <= abs(b - t) else b
            if abs(best - t) < tol:
                t = best
                hits += 1
            te[i] = t
            t += H
        te = np.array(te)
        lock = hits / n

        lw = int(H) + 4
        i0 = np.floor(te).astype(np.int64)
        frac = te - i0
        idx = np.minimum(i0[:, None] + np.arange(lw)[None, :], len(x) - 1)
        X = x[idx]

        p0, p1 = int(std.porch_us[0] * us), int(std.porch_us[1] * us)
        blank_l = X[:, p0:p1].mean(1)
        tip_l = X[:, int(1.0 * us):int(3.5 * us)].mean(1)
        amp = float(np.median(blank_l - tip_l))
        if amp < 2:
            return None
        Xn = (X - blank_l[:, None]) * (std.sync_v / std.white_v / amp)

        # Active line to WIDTH pixels on each line's own time base.
        mx =(frac[:, None].astype(np.float32) + k["grid"][None, :])
        my = k["my"]

        # The chroma path always runs when there is a burst: the luma notch needs
        # it even with color off, or the subcarrier shows as a dot pattern.
        color = False
        ys = None
        lo = k["lo"]
        L = _box_len(std.fsc_hz, fs)
        zf2 = _box2(Xn * lo[None, :], L)                # n x lw x 2, baseband chroma
        Zf = zf2.view(np.complex64)[:, :, 0]
        b0 = int((std.burst_start_us + 0.3) * us)
        b1 = int((std.burst_start_us + std.burst_cycles * 1e6 / std.fsc_hz - 0.3) * us)
        # Per-line phase of the oscillator at the line's first sample, so burst
        # phases compare across lines (the PAL switch test needs that).
        cyc = np.mod(std.fsc_hz / fs * (base + i0).astype(np.float64), 1.0)
        cline = np.exp(-2j * np.pi * cyc).astype(np.complex64)
        zb = Zf[:, b0:b1].mean(1) * cline
        mag = np.abs(zb)
        nominal = std.burst_v / std.white_v / 2
        if np.median(mag) > 0.3 * nominal:
            # Luma notch at sample rate: subtract the remodulated chroma before
            # resampling. Doing it on the pixel grid leaves subcarrier in the
            # luma, because linear interpolation bends a 4.4 MHz wave at 20 MS/s.
            Yfull = Xn - 2 * (Zf * np.conj(lo)[None, :]).real
            ys = cv2.remap(np.ascontiguousarray(Yfull, np.float32), mx, my, cv2.INTER_LINEAR)
        if ys is not None and use_color:
            theta = np.angle(zb)
            sgn = np.ones(n)
            if std.pal:
                dth = np.angle(np.exp(1j * (theta[1:] - theta[:-1])))
                sgn[1:] = np.where(dth < 0, 1.0, -1.0)
                sgn[0] = -sgn[1]
                psi = theta + sgn * np.pi / 4     # burst swings 90 -+ 45 degrees
            else:
                psi = theta
            g = float(np.clip(nominal / np.median(mag), 0.25, 4.0))
            rot = (np.exp(1j * (np.pi / 2 - psi)) * g).astype(np.complex64) * cline
            # Baseband chroma is smooth, so it resamples cleanly on the pixel grid.
            c = cv2.remap(zf2, mx, my, cv2.INTER_LINEAR).view(np.complex64)[:, :, 0]
            uv = c * rot[:, None]
            U = -2 * uv.imag
            V = 2 * uv.real * sgn[:, None].astype(np.float32)
            if std.pal:             # delay line: average each line with the one above
                U[1:] = 0.5 * (U[1:] + U[:-1])
                V[1:] = 0.5 * (V[1:] + V[:-1])
            rgb = cv2.transform(cv2.merge([ys, U, V]), _YUV2RGB)
            color = True

        if not color:
            if ys is None:          # no burst: a black and white source, nothing to notch
                ys = cv2.remap(np.ascontiguousarray(Xn, np.float32), mx, my, cv2.INTER_LINEAR)
            rgb = cv2.merge([ys, ys, ys])
        np.multiply(rgb, 255.0, out=rgb)
        np.clip(rgb, 0, 255, out=rgb)
        img = rgb.astype(np.uint8)
        return Field(img, bool(second), std, lock, color, line_us, (time.perf_counter() - t_start) * 1000)


def bob(f: Field) -> np.ndarray:
    """Field to a full height frame, half a line lower for the second field."""
    a = f.image
    out = cv2.resize(a, (a.shape[1], 2 * a.shape[0]), interpolation=cv2.INTER_LINEAR)
    if f.second:
        out[1:] = out[:-1].copy()
    return out
