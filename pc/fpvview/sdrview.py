"""SDR picture: spectrum over waterfall as an RGB array, plus axis ticks. No Tk.

The waterfall keeps its own pixels and scrolls one line per new row, so a
frame costs one row of work plus the spectrum, not the whole history.
"""

from __future__ import annotations

import math

import numpy as np

from . import theme

SPECTRUM_SHARE = 0.3        # top of the view; the waterfall takes the rest
AXIS_H = 18                 # frequency labels, between spectrum and waterfall


def rgb(c: str) -> np.ndarray:
    return np.array([int(c[i:i + 2], 16) for i in (1, 3, 5)], np.uint8)


def _ramp() -> np.ndarray:
    """Waterfall colors: lightness only, black through the house greens to light gray."""
    stops = [(0.0, "#000000"), (0.35, theme.Theme.GREEN_DK), (0.7, theme.Theme.GREEN),
             (0.88, theme.Theme.GREEN_GLOW), (1.0, theme.Theme.GRAY_LT)]
    xs = np.array([s[0] for s in stops])
    cols = np.array([rgb(c) for _, c in stops], float)
    t = np.linspace(0, 1, 256)
    return np.stack([np.interp(t, xs, cols[:, k]) for k in range(3)], axis=1).astype(np.uint8)


RAMP = _ramp()


def cols(rows: np.ndarray, cw: int) -> np.ndarray:
    """FFT bins to columns, linear between bins; column 0 is bin 0, the last is the last bin."""
    x = np.linspace(0, rows.shape[1] - 1, cw)
    i0 = x.astype(int)
    i1 = np.minimum(i0 + 1, rows.shape[1] - 1)
    f = (x - i0).astype(np.float32)
    return rows[:, i0] * (1 - f) + rows[:, i1] * f


def x_to_hz(x: float, cw: int, n: int, fs: float, center_hz: int) -> float:
    return center_hz + (x * (n - 1) / max(cw - 1, 1) - n / 2) * fs / n


def hz_to_x(hz: float, cw: int, n: int, fs: float, center_hz: int) -> float:
    return ((hz - center_hz) * n / fs + n / 2) * (cw - 1) / (n - 1)


class View:
    """Display settings and the scrolled waterfall. Levels are dB, as in the rows."""

    def __init__(self) -> None:
        self.avg = 5                # rows averaged into the spectrum trace
        self.auto_floor = True
        self.floor = -20.0          # dB at the bottom of the waterfall ramp (noise near black)
        self.range = 40.0           # dB from floor to full brightness, and the spectrum height
        self.peak_hold = False
        self.reset()

    def reset(self) -> None:
        self._wf = None
        self._wf_n = 0
        self._last_row = None
        self._peak = None

    def clear_peak(self) -> None:
        self._peak = None

    def render(self, rows: list, cw: int, ch: int, fs: float, center_hz: int):
        """(rgb array, ticks [(x, label)], grid [(dB, y)], spectrum height)."""
        n = len(rows[-1])
        rows = [r for r in rows if len(r) == n]     # an FFT size change leaves no mixed rows for long
        sh = int(ch * SPECTRUM_SHARE)
        wh = ch - sh - AXIS_H
        if self.auto_floor:
            # Whole rows jump by ~10 dB on hardware, so the median over the last second.
            f = float(np.median(np.percentile(np.array(rows[-25:]), 20, axis=1))) - 4
            self.floor = f if self._wf is None else self.floor + 0.05 * (f - self.floor)
        if self._wf is None or self._wf.shape[:2] != (wh, cw) or self._wf_n != n:
            self._wf = np.zeros((wh, cw, 3), np.uint8)
            self._wf_n = n
            self._peak = None
            new = rows[-wh:]
        else:
            k = next((i for i in range(len(rows) - 1, -1, -1) if rows[i] is self._last_row), -1)
            new = rows[k + 1:][-wh:]
        self._last_row = rows[-1]
        if new:
            m = len(new)
            lev = np.clip((cols(np.array(new), cw) - self.floor) / self.range, 0, 1)
            self._wf[m:] = self._wf[:wh - m]
            self._wf[:m] = RAMP[(lev[::-1] * 255).astype(np.uint8)]

        lo = self.floor - 6                         # the noise sits a little above the bottom
        spec = cols(np.mean(rows[-self.avg:], axis=0)[None], cw)[0]
        img = np.zeros((ch, cw, 3), np.uint8)
        grid = [(db, int(round((sh - 1) * (1 - (db - lo) / self.range))))
                for db in range(int(math.ceil(lo / 10)) * 10, int(lo + self.range) + 1, 10)]
        img[[y for _, y in grid], :] = rgb(theme.Theme.BORDER)
        yy = np.arange(sh)[:, None]
        top = self._y(spec, lo, sh)
        img[:sh][yy >= top] = rgb(theme.Theme.GREEN_DK)
        if self.peak_hold:
            self._peak = spec if self._peak is None or len(self._peak) != cw else np.maximum(self._peak, spec)
            self._line(img, yy, self._y(self._peak, lo, sh), theme.Theme.GRAY)
        self._line(img, yy, top, theme.Theme.GREEN_GLOW)
        ticks = self.ticks(cw, n, fs, center_hz)
        for x, _ in ticks:
            img[sh:sh + 4, x] = rgb(theme.Theme.GRAY)
        img[sh + AXIS_H:] = self._wf
        return img, ticks, grid, sh

    def _y(self, spec: np.ndarray, lo: float, sh: int) -> np.ndarray:
        return (sh - 1) * (1 - np.clip((spec - lo) / self.range, 0, 1))

    @staticmethod
    def _line(img: np.ndarray, yy: np.ndarray, top: np.ndarray, color: str) -> None:
        prev = np.concatenate([top[:1], top[:-1]])          # joins neighbours: no gaps on steep sides
        edge = (yy >= np.minimum(top, prev) - 0.75) & (yy <= np.maximum(top, prev) + 0.75)
        img[:len(yy)][edge] = rgb(color)

    @staticmethod
    def ticks(cw: int, n: int, fs: float, center_hz: int) -> list[tuple[int, str]]:
        """Round MHz ticks, about one per 90 px, at the column of their FFT bin."""
        if not fs:
            return []
        span = fs / 1e6
        step = next((s for s in (0.1, 0.2, 0.25, 0.5, 1, 2, 2.5, 5, 10, 20) if span / s <= cw / 90), 20)
        digits = 0 if step >= 1 else 1 if step * 10 == int(step * 10) else 2
        c = center_hz / 1e6
        out = []
        k = math.ceil((c - span / 2) / step)
        while k * step <= c + span / 2:
            m = k * step
            x = int(round(hz_to_x(m * 1e6, cw, n, fs, center_hz)))
            if 0 <= x < cw:
                out.append((x, f"{m:.{digits}f}"))
            k += 1
        return out
