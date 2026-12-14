"""PAL and NTSC timing and levels, shared by the decoder and the test generator.

Times in microseconds from the falling edge of horizontal sync. Levels in volts
above blanking. Figures are the broadcast nominals (ITU-R BT.470 / SMPTE 170M);
FPV cameras sit near them, not on them, which is why the decoder measures sync
amplitude and burst instead of trusting these.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Standard:
    name: str
    lines: int              # per frame
    line_us: float
    fsc_hz: float
    hsync_us: float
    eq_us: float            # equalizing pulse width
    burst_start_us: float
    burst_cycles: int
    porch_us: tuple         # back porch window for the black clamp, after the burst
    active_start_us: float
    active_us: float
    front_porch_us: float
    sync_v: float           # sync depth below blank
    white_v: float          # white above blank
    burst_v: float          # burst amplitude, peak
    active_lines: int       # per field, as output
    first_active_after_vsync: float  # lines from the first broad pulse, threshold
    pal: bool

    @property
    def field_hz(self) -> float:
        return 2e6 / (self.lines * self.line_us)


PAL = Standard(
    name="PAL", lines=625, line_us=64.0, fsc_hz=4433618.75,
    hsync_us=4.7, eq_us=2.35, burst_start_us=5.6, burst_cycles=10,
    porch_us=(8.2, 10.0), active_start_us=10.5, active_us=52.0, front_porch_us=1.65,
    sync_v=0.3, white_v=0.7, burst_v=0.15,
    active_lines=288, first_active_after_vsync=21.75, pal=True,
)

NTSC = Standard(
    name="NTSC", lines=525, line_us=63.5556, fsc_hz=3579545.45,
    hsync_us=4.7, eq_us=2.3, burst_start_us=5.3, burst_cycles=9,
    porch_us=(8.0, 9.2), active_start_us=9.4, active_us=52.66, front_porch_us=1.5,
    sync_v=0.2857, white_v=0.7143, burst_v=0.1429,
    active_lines=240, first_active_after_vsync=16.75, pal=False,
)

BY_NAME = {"PAL": PAL, "NTSC": NTSC}


def by_line_us(line_us: float) -> Standard:
    return PAL if line_us > 63.78 else NTSC
