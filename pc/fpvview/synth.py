"""Composite test signal, sampled and quantized the way the C5 bus delivers it.

Used by the Demo source and by the tests. Full sync structure (broad and
equalizing pulses at their half-line places), burst, PAL V switch, 75 percent
color bars over a gray ramp, and a box that moves frame to frame.
"""

from __future__ import annotations

import numpy as np

from . import proto
from .standards import NTSC, PAL, Standard

# Code levels on the 6 bit bus: sync tip, blank, white. Unverified against C5VRX;
# the decoder measures them and does not depend on these.
CODE_TIP = 2.0
CODE_SPAN = 60.0

BARS = [  # 75 percent bars, R G B
    (0.75, 0.75, 0.75), (0.75, 0.75, 0.0), (0.0, 0.75, 0.75), (0.0, 0.75, 0.0),
    (0.75, 0.0, 0.75), (0.75, 0.0, 0.0), (0.0, 0.0, 0.75), (0.0, 0.0, 0.0),
]


def _slots(std: Standard) -> list[str]:
    """Half-line slot types for one frame. H normal first half, h normal second
    half, E equalizing, B broad, b blank half."""
    s: list[str] = []
    if std.pal:
        s += ["B"] * 5 + ["E"] * 5                      # lines 1-5
        s += ["H", "h"] * 305                           # lines 6-310
        s += ["E"] * 5 + ["B"] * 5 + ["E"] * 5 + ["b"]  # lines 311-318
        s += ["H", "h"] * 304                           # lines 319-622
        s += ["H", "E"] + ["E"] * 4                     # lines 623-625
    else:
        s += ["E"] * 6 + ["B"] * 6 + ["E"] * 6          # lines 1-9
        s += ["H", "h"] * 253                           # lines 10-262
        s += ["H"] + ["E"] * 6 + ["B"] * 6 + ["E"] * 6 + ["b"]  # 263-272
        s += ["H", "h"] * 253                           # lines 273-525
    assert len(s) == 2 * std.lines, len(s)
    return s


def _active_rows(std: Standard) -> dict[int, int]:
    """Frame line (1 based) to picture row within its field."""
    rows = {}
    if std.pal:
        for k in range(std.active_lines):
            rows[23 + k] = k
            rows[336 + k] = k
    else:
        for k in range(std.active_lines):
            rows[21 + k] = k
            rows[284 + k] = k
    return rows


def picture(std: Standard, x: np.ndarray, row: np.ndarray, frame: int) -> np.ndarray:
    """RGB in 0..1 at horizontal position x (0..1) and field row."""
    n = std.active_lines
    rgb = np.zeros(x.shape + (3,), np.float32)
    top = row < (2 * n) // 3
    bar = np.clip((x * 8).astype(int), 0, 7)
    rgb[top] = np.asarray(BARS, np.float32)[bar[top]]
    ramp = np.clip(x, 0, 1)
    rgb[~top] = ramp[~top, None]
    bx = 0.1 + 0.05 * (frame % 16)
    box = (~top) & (x > bx) & (x < bx + 0.1) & (row > (5 * n) // 6) & (row < n - 8)
    rgb[box] = (1.0, 1.0, 1.0)
    return rgb


def frame_volts(std: Standard, fs: float, frame: int, t0: float = 0.0) -> np.ndarray:
    """One frame of composite video in volts above blank, sampled at fs from t0 s."""
    line_s = std.line_us * 1e-6
    half_s = line_s / 2
    n = int(round(std.lines * line_s * fs))
    t = t0 + np.arange(n, dtype=np.float64) / fs
    tf = t - t0
    slot = np.minimum((tf // half_s).astype(np.int64), 2 * std.lines - 1)
    tau = (tf - slot * half_s) * 1e6                    # us into the slot
    line = slot // 2 + 1
    kinds = np.array([ord(c) for c in _slots(std)], np.int64)[slot]

    v = np.zeros(n, np.float64)
    low = np.zeros(n, bool)
    low |= (kinds == ord("H")) & (tau < std.hsync_us)
    low |= (kinds == ord("E")) & (tau < std.eq_us)
    low |= (kinds == ord("B")) & (tau < std.line_us / 2 - std.hsync_us)
    v[low] = -std.sync_v

    w = 2 * np.pi * std.fsc_hz * t
    # PAL switch alternates every line without a break, so across frames too.
    vsw = np.where((frame * std.lines + line) % 2 == 0, 1.0, -1.0) if std.pal else np.ones(n)

    burst_end = std.burst_start_us + std.burst_cycles * 1e6 / std.fsc_hz
    burst = (kinds == ord("H")) & (tau >= std.burst_start_us) & (tau < burst_end)
    if std.pal:
        bwave = std.burst_v * (-np.sin(w) + vsw * np.cos(w)) / np.sqrt(2)
    else:
        bwave = -std.burst_v * np.sin(w)
    v[burst] += bwave[burst]

    rows_map = _active_rows(std)
    row = np.full(n, -1, np.int64)
    lines_u = np.unique(line)
    lut = np.full(std.lines + 2, -1, np.int64)
    for ln in lines_u:
        lut[ln] = rows_map.get(int(ln), -1)
    row = lut[line]
    tline = np.where(kinds == ord("h"), tau + std.line_us / 2, tau)
    x = (tline - std.active_start_us) / std.active_us
    act = (row >= 0) & (x >= 0) & (x < 1) & ((kinds == ord("H")) | (kinds == ord("h")))
    rgb = picture(std, x[act], row[act], frame)
    r, g, b = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    u = 0.492 * (b - y)
    vv = 0.877 * (r - y)
    comp = y + u * np.sin(w[act]) + vsw[act] * vv * np.cos(w[act])
    v[act] = comp * std.white_v
    # Finite rise time, roughly a 6 MHz video path at 40 MS/s. A perfect step
    # would hide subsample edge errors that real video exposes.
    return np.convolve(v, np.array([1, 4, 6, 4, 1]) / 16, mode="same")


def to_codes(volts: np.ndarray, std: Standard, noise: float = 0.0,
             rng: np.random.Generator | None = None) -> np.ndarray:
    span = std.sync_v + std.white_v
    c = CODE_TIP + (volts + std.sync_v) / span * CODE_SPAN
    if noise:
        rng = rng or np.random.default_rng(1)
        c = c + rng.normal(0, noise, c.shape)
    return np.clip(np.round(c), 0, 63).astype(np.uint8)


def blocks(codes: np.ndarray, mode: int, rate_hz: int, seq0: int = 0) -> list[bytes]:
    """Bus samples to device blocks, exactly as the P4 packs them."""
    raw = codes[: len(codes) // 8 * 8].astype(np.uint32)
    if mode == proto.MODE_A6:
        out_bytes, per_unit = 6, 8
        packed = proto.pack6(raw)
    elif mode == proto.MODE_B8:
        out_bytes, per_unit = 4, 4
        packed = (((raw[0::2] & 63) + (raw[1::2] & 63)) << 1).astype(np.uint8).tobytes()
    elif mode == proto.MODE_C6:
        out_bytes, per_unit = 3, 4
        packed = proto.pack6(((raw[0::2] & 63) + (raw[1::2] & 63)) >> 1)
    elif mode == proto.MODE_R8:
        out_bytes, per_unit = 8, 8
        packed = raw.astype(np.uint8).tobytes()
    else:
        raise ValueError(mode)
    unit_bytes = out_bytes
    chunk = proto.PAYLOAD_BYTES // unit_bytes * unit_bytes
    res = []
    seq = seq0
    for i in range(0, len(packed) - chunk + 1, chunk):
        pay = packed[i:i + chunk]
        units = len(pay) // out_bytes
        r0 = i // out_bytes * 8                     # raw samples behind this block
        lv = codes[r0:r0 + units * 8] & 63
        diff = np.bitwise_or.reduce(lv[1:] ^ lv[:-1]) if len(lv) > 1 else 0
        h = proto.Header(proto.MAGIC, proto.VERSION, mode, 0, seq & 0xFFFFFFFF, len(pay),
                         units * per_unit, 0, 0, rate_hz,
                         level_min=int(lv.min()), level_max=int(lv.max()),
                         level_mean_x4=int(lv.mean() * 4), bits_seen=int(diff), free_blocks=6)
        res.append(proto.pack_header(h) + pay + bytes(proto.PAYLOAD_BYTES - len(pay)))
        seq += 1
    return res


def demo_blocks(std: Standard, mode: int = proto.MODE_A6, frames: int = 8,
                fs: float = 40e6, noise: float = 0.6) -> list[bytes]:
    """A seamless loop of `frames` frames, as device blocks."""
    rng = np.random.default_rng(7)
    line_s = std.line_us * 1e-6
    frame_s = std.lines * line_s
    parts = [to_codes(frame_volts(std, fs, k, k * frame_s), std, noise, rng) for k in range(frames)]
    codes = np.concatenate(parts)
    per_block = {proto.MODE_A6: proto.PAYLOAD_BYTES // 6 * 8, proto.MODE_B8: proto.PAYLOAD_BYTES // 4 * 8,
                 proto.MODE_C6: proto.PAYLOAD_BYTES // 3 * 8, proto.MODE_R8: proto.PAYLOAD_BYTES}[mode]
    codes = codes[: len(codes) // per_block * per_block]
    return blocks(codes, mode, int(fs))


STANDARDS = {"PAL": PAL, "NTSC": NTSC}
