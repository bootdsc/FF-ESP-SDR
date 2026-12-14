"""Synthetic PAL and NTSC through the P4 packing, the wire unpack and the decoder.

    python -B tests\\test_decode.py

Checks line lock, standard, field parity alternation, color bars within
tolerance, and decode time per field. Last line is the verdict.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import proto, synth                     # noqa: E402
from fpvview.cvbs import WIDTH, Decoder               # noqa: E402
from fpvview.standards import NTSC, PAL               # noqa: E402

TOL = 32            # per channel, 0..255
TEXTURE = 6.0       # std dev inside a flat bar, 0..255; the noise floor is about 2


def run(std, mode, noise=0.6, ppm=40.0, color=True):
    fs = 40e6 * (1 + ppm * 1e-6)                      # C5 crystal off nominal
    frame_s = std.lines * std.line_us * 1e-6
    rng = np.random.default_rng(3)
    codes = np.concatenate([synth.to_codes(synth.frame_volts(std, fs, k, k * frame_s), std, noise, rng)
                            for k in range(3)])
    codes = codes[int(37.3 * std.line_us * fs * 1e-6):]  # join mid-frame, as a real stream does
    blocks = synth.blocks(codes, mode, int(fs))
    dec = Decoder(color=color)
    fields, spent = [], 0.0
    for i in range(0, len(blocks), 8):
        chunk = []
        rate = 0
        for blk in blocks[i:i + 8]:
            h = proto.parse_header(blk)
            assert h is not None
            pay = np.frombuffer(blk, np.uint8, h.payload_bytes, proto.HEADER_BYTES)
            chunk.append(proto.unpack_payload(h.mode, pay))
            rate = h.rate_hz / proto.MODE_DECIMATION[h.mode]
        t = time.perf_counter()
        got = dec.feed(np.concatenate(chunk), rate)
        spent += time.perf_counter() - t
        fields += got
    t = time.perf_counter()
    fields += dec.flush()
    spent += time.perf_counter() - t
    dec.close()
    return fields, dec, spent


def check(std, mode) -> list[str]:
    fields, dec, spent = run(std, mode)
    name = f"{std.name} {proto.MODE_NAMES[mode]}"
    errs = []
    if len(fields) < 4:
        return [f"{name}: {len(fields)} fields, state {dec.state.signal}"]
    if any(f.std is not std for f in fields):
        errs.append(f"{name}: standard {fields[0].std.name}")
    lock = min(f.line_lock for f in fields)
    if lock < 0.99:
        errs.append(f"{name}: line lock {lock:.3f}")
    par = [f.second for f in fields]
    if any(a == b for a, b in zip(par, par[1:])):
        errs.append(f"{name}: field parity does not alternate {par}")
    if not all(f.color for f in fields):
        errs.append(f"{name}: color killer on")
    worst = 0
    for f in fields[1:]:
        row = f.image[std.active_lines // 3]
        for bi, want in enumerate(synth.BARS):
            x0, x1 = int((bi + 0.3) * WIDTH / 8), int((bi + 0.7) * WIDTH / 8)
            got = row[x0:x1].astype(float).mean(0)
            worst = max(worst, float(np.max(np.abs(got - np.array(want) * 255))))
    if worst > TOL:
        errs.append(f"{name}: bar error {worst:.0f} of {TOL}")
    # Texture inside flat bars: leftover subcarrier shows up as a pattern here.
    tex = 0.0
    for f in fields[1:]:
        band = f.image[std.active_lines // 4: std.active_lines // 2].astype(float)
        for bi in range(8):
            x0, x1 = int((bi + 0.25) * WIDTH / 8), int((bi + 0.75) * WIDTH / 8)
            tex = max(tex, float(band[:, x0:x1].std(axis=(0, 1)).max()))
    if tex > TEXTURE:
        errs.append(f"{name}: texture in flat bars {tex:.1f} of {TEXTURE}")
    ms = 1000 * spent / max(1, len(fields))
    print(f"  {name}: {len(fields)} fields, lock {lock:.3f}, bar error {worst:.0f}, "
          f"texture {tex:.1f}, {ms:.1f} ms per field")
    return errs


def check_mono(std) -> list[str]:
    """Color off still notches the subcarrier: flat bars stay flat."""
    fields, dec, _ = run(std, proto.MODE_A6, color=False)
    name = f"{std.name} mono"
    if len(fields) < 4:
        return [f"{name}: {len(fields)} fields"]
    tex = 0.0
    for f in fields[1:]:
        band = f.image[std.active_lines // 4: std.active_lines // 2].astype(float)
        for bi in range(8):
            x0, x1 = int((bi + 0.25) * WIDTH / 8), int((bi + 0.75) * WIDTH / 8)
            tex = max(tex, float(band[:, x0:x1].std(axis=(0, 1)).max()))
    print(f"  {name}: {len(fields)} fields, texture {tex:.1f}")
    return [f"{name}: texture in flat bars {tex:.1f} of {TEXTURE}"] if tex > TEXTURE else []


def main() -> int:
    errs, n = [], 0
    for std in (PAL, NTSC):
        for mode in (proto.MODE_A6, proto.MODE_B8, proto.MODE_C6):
            n += 1
            errs += check(std, mode)
        n += 1
        errs += check_mono(std)
    for e in errs:
        print("  FAIL", e)
    bad = len({e.split(":")[0] for e in errs})
    print(f"{'PASS' if not errs else 'FAIL'} {n - bad}/{n} passed")
    return 1 if errs else 0


if __name__ == "__main__":
    raise SystemExit(main())
