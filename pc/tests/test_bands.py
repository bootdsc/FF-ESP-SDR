"""Bookmarks and tuning range: FPV table against the C5 firmware, range rules, F/O split.

    python -B tests\\test_bands.py
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from fpvview import bands  # noqa: E402

RF_C = ROOT.parent / "c5" / "main" / "rf.c"


def main() -> int:
    errs = []
    text = RF_C.read_text(encoding="utf-8")
    table = text.split("s_channels[FPV_BANDS][8] = {")[1].split("};")[0]
    fw = {}
    for name, mhz in re.findall(r'\{"([A-Z])\d", (\d+)\}', table):
        fw.setdefault(name, []).append(int(mhz))
    if fw != bands.FPV:
        errs.append(f"FPV table differs from rf.c: {fw}")
    m = re.search(r"#define RF_OFFSET_MAX_KHZ (\d+)", text)
    if not m or int(m.group(1)) != bands.OFFSET_MAX_KHZ:
        errs.append("RF_OFFSET_MAX_KHZ differs from rf.c")

    # Worked examples: (Hz, allowed, note contains)
    cases = [(1_899_999_000, False, "Blocked"), (1_900_000_000, True, "untested"),
             (2_437_000_000, True, ""), (2_600_000_000, True, "untested"), (2_601_000_000, False, "Blocked"),
             (4_899_000_000, False, "Blocked"), (5_180_000_000, True, "untested"),
             (5_785_000_000, True, "weaker"), (6_000_000_000, True, "untested"), (6_001_000_000, False, "Blocked")]
    for hz, ok, note in cases:
        got_ok, got_note = bands.check(hz)
        if got_ok != ok or (note and note.lower() not in got_note.lower()) or (not note and got_note):
            errs.append(f"check({hz}) = {got_ok}, {got_note!r}")
    if bands.check(2_437_000_000)[1]:
        errs.append("2437 is measured: no note expected")

    # 5785.400 MHz -> F 5785, O 400; 5785.600 -> F 5786, O -400 (offset stays within +-500 kHz)
    for hz, want in ((5_785_400_000, (5785, 400)), (5_785_600_000, (5786, -400)), (2_412_000_000, (2412, 0))):
        if bands.split(hz) != want:
            errs.append(f"split({hz}) = {bands.split(hz)}, want {want}")

    # u32 wrap: 5785 MHz - 2^32 Hz = 1490.032704 MHz comes back as 5785; 2437 stays; 1800 stays (blocked)
    for hz, want in ((5_785_000_000 - (1 << 32), 5_785_000_000), (4_900_000_000 - (1 << 32), 4_900_000_000),
                     (2_437_000_000, 2_437_000_000), (1_800_000_000, 1_800_000_000)):
        if bands.unwrap_u32(hz) != want:
            errs.append(f"unwrap_u32({hz}) = {bands.unwrap_u32(hz)}, want {want}")

    w24 = dict(bands.BOOKMARKS["Wi-Fi 2.4 GHz"])
    if w24["Ch 1"] != 2412 or w24["Ch 13"] != 2472 or w24["Ch 14"] != 2484:
        errs.append(f"2.4 GHz channels {w24}")
    w5 = dict(bands.BOOKMARKS["Wi-Fi 5 GHz"])
    if w5["Ch 36"] != 5180 or w5["Ch 157"] != 5785 or w5["Ch 177"] != 5885:
        errs.append(f"5 GHz channels {w5}")

    for e in errs:
        print("  FAIL", e)
    print(f"{'PASS' if not errs else 'FAIL'} bands, {len(cases) + 8} checks")
    return 1 if errs else 0


if __name__ == "__main__":
    raise SystemExit(main())
