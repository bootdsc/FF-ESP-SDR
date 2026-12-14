"""Tuning range, bookmarks and the frequency split sent to the C5. No Tk.

Range (our spec 2026-10-24): tuning outside 1900-2600 and 4900-6000 MHz is
blocked. Inside, frequencies where we have not yet seen a signal on our boards
tune with a warning. ESPsoup's README (pit711/espsoup-firmware, read 2026-10-24,
their boards) measured exact tuning about 2130-2730 and 4790-5990 MHz and about
20 dB less through the stock tune path above about 5750 MHz; unverified here.
"""

from __future__ import annotations

RANGES_MHZ = [(1900, 2600), (4900, 6000)]
SEEN_MHZ = [(2402, 2482), (5785, 5785)]     # band_sweep.py; local Wi-Fi in the waterfall
WEAK_ABOVE_MHZ = 5750
OFFSET_MAX_KHZ = 2500                       # c5/main/rf.c RF_OFFSET_MAX_KHZ

# Copied from c5/main/rf.c s_channels; tests/test_bands.py fails on drift.
FPV = {
    "R": [5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917],
    "A": [5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725],
    "B": [5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866],
    "E": [5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945],
    "F": [5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880],
    "L": [5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621],
}


def _wifi24() -> list[tuple[str, int]]:
    return [(f"Ch {n}", 2407 + 5 * n) for n in range(1, 14)] + [("Ch 14", 2484)]


def _wifi5() -> list[tuple[str, int]]:
    chans = list(range(36, 65, 4)) + list(range(100, 145, 4)) + list(range(149, 178, 4))
    return [(f"Ch {n}", 5000 + 5 * n) for n in chans]


BOOKMARKS: dict[str, list[tuple[str, int]]] = {
    "Wi-Fi 2.4 GHz": _wifi24(),
    "Wi-Fi 5 GHz": _wifi5(),
    **{f"FPV band {b}": [(f"{b}{i + 1}", f) for i, f in enumerate(fs)] for b, fs in FPV.items()},
}


def check(hz: int) -> tuple[bool, str]:
    """(allowed, note). The note is empty where a signal has been seen here."""
    mhz = hz / 1e6
    if not any(lo <= mhz <= hi for lo, hi in RANGES_MHZ):
        spans = " and ".join(f"{lo}-{hi}" for lo, hi in RANGES_MHZ)
        return False, f"Blocked: tuning is limited to {spans} MHz."
    notes = []
    if not any(lo - 10 <= mhz <= hi + 10 for lo, hi in SEEN_MHZ):
        notes.append("untested here, lock not verified")
    if mhz > WEAK_ABOVE_MHZ:
        notes.append(f"above {WEAK_ABOVE_MHZ} MHz about 20 dB weaker (unverified)")
    text = "; ".join(notes)
    return True, text[:1].upper() + text[1:]


U32 = 1 << 32


def unwrap_u32(hz: int) -> int:
    """rtl_tcp sends frequency as u32 Hz, so 5 GHz arrives wrapped: an SDR app with a
    source offset of -4294967296 Hz sends 5785 MHz as 1490.032704 MHz. Wrapped 4900-6000
    lands on 605-1705 MHz, outside both ranges, so the unwrap is unambiguous."""
    if not check(hz)[0] and check(hz + U32)[0]:
        return hz + U32
    return hz


def split(hz: int) -> tuple[int, int]:
    """Frequency to the C5's F <MHz> plus O <kHz>, offset within +-500 kHz."""
    mhz = int(round(hz / 1e6))
    return mhz, int(round((hz - mhz * 1_000_000) / 1e3))
