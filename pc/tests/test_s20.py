"""S20 wire format: a line by line port of p4/main/main.c pk_s20 against plain pair
sums of signed nibbles, through proto.unpack_s20_int8; and pack_s20 round trip.

    python -B tests\\test_s20.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import proto      # noqa: E402

M = 0xFFFFFFFF


def pk_s20(s: bytes) -> bytes:
    """main.c pk_s20, 32 bit arithmetic kept."""
    out = bytearray()
    for off in range(0, len(s), 8):
        a = int.from_bytes(s[off:off + 4], "little") ^ 0x88888888
        b = int.from_bytes(s[off + 4:off + 8], "little") ^ 0x88888888
        qa, ia = a & 0x0F0F0F0F, (a >> 4) & 0x0F0F0F0F
        qb, ib = b & 0x0F0F0F0F, (b >> 4) & 0x0F0F0F0F
        qa = ((qa + (qa >> 8)) & M) & 0x001F001F
        ia = ((ia + (ia >> 8)) & M) & 0x001F001F
        qb = ((qb + (qb >> 8)) & M) & 0x001F001F
        ib = ((ib + (ib >> 8)) & M) & 0x001F001F
        s0, s1 = (qa & 31) | (ia & 31) << 5, (qa >> 16) | (ia >> 16) << 5
        s2, s3 = (qb & 31) | (ib & 31) << 5, (qb >> 16) | (ib >> 16) << 5
        v = ((s0 | s1 << 10 | s2 << 20) & M) | s3 << 30
        out += v.to_bytes(5, "little")
    return bytes(out)


def main() -> int:
    rng = np.random.default_rng(1)
    pads = rng.integers(0, 256, 8 * 4000, dtype=np.uint8)
    pads[:16] = [0x77, 0x77, 0x88, 0x88, 0x07, 0x70, 0x80, 0x08] * 2   # extremes
    sext = ((np.arange(16) ^ 8) - 8)
    i_ref = (sext[pads >> 4].reshape(-1, 2).sum(axis=1)) * 8
    q_ref = (sext[pads & 15].reshape(-1, 2).sum(axis=1)) * 8
    got = proto.unpack_s20_int8(np.frombuffer(pk_s20(pads.tobytes()), np.uint8))
    errs = []
    if not (np.array_equal(got[0::2], i_ref) and np.array_equal(got[1::2], q_ref)):
        bad = int(np.argmax((got[0::2] != i_ref) | (got[1::2] != q_ref)))
        errs.append(f"pk_s20 sample {bad}: I {got[2 * bad]} vs {i_ref[bad]}, Q {got[2 * bad + 1]} vs {q_ref[bad]}")
    z = (rng.integers(-16, 15, 4000) + 1j * rng.integers(-16, 15, 4000)) / 16
    back = proto.unpack_iq(proto.MODE_S20, np.frombuffer(proto.pack_s20(z), np.uint8))
    if not np.allclose(back, z):
        errs.append("pack_s20 round trip")
    for e in errs:
        print("  FAIL", e)
    print(f"{'PASS' if not errs else 'FAIL'} s20 format, {len(i_ref)} samples")
    return 1 if errs else 0


if __name__ == "__main__":
    raise SystemExit(main())
