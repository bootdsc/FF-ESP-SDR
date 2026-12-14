"""One-second measurement windows over the bridge stream. Headless.

Fed every block header (with its PC arrival time) and every decoded field; once a
second it closes a window of figures for the console or a log the user starts.
Nothing here writes to disk.

Arrival spread: the P4 and PC clocks are not synchronized and drift apart by
tens of ppm, so the absolute USB delay is unknown. What is measured is, within
each one-second window, how much later the latest block arrived than the
earliest (relative to when the P4 sent each): buffering and stalls. Drift over
one second is microseconds. The status request round trip bounds the floor.
"""

from __future__ import annotations

import time

BUS_NOMINAL_HZ = 40_000_000


def _now_us() -> int:
    return time.perf_counter_ns() // 1000


class Meter:
    def __init__(self) -> None:
        self.window: dict = {}
        self._t0 = time.perf_counter()
        self._reset()

    def _reset(self) -> None:
        self._blocks = 0
        self._lmin, self._lmax, self._lsum, self._lcnt = 255, 0, 0, 0
        self._bits = 0
        self._backlog = 0
        self._free = 255
        self._p4_delay = []
        self._d_min = None
        self._d_max = None
        self._fields = 0
        self._decode_s = 0.0
        self._lock_min = 1.0
        self._rate = 0

    def block(self, h) -> None:
        self._blocks += 1
        self._rate = h.rate_hz
        if h.level_max >= h.level_min:
            self._lmin = min(self._lmin, h.level_min)
            self._lmax = max(self._lmax, h.level_max)
            self._lsum += h.level_mean_x4
            self._lcnt += 1
        self._bits |= h.bits_seen
        self._backlog = max(self._backlog, h.backlog)
        self._free = min(self._free, h.free_blocks)
        self._p4_delay.append(((h.t_done_us - h.t_first_us) & 0xFFFFFFFF) / 1000.0)
        d = (_now_us() - h.t_done_us) & 0xFFFFFFFF          # clock offset plus delay, mod 2^32
        if self._d_min is not None and abs(d - self._d_min) > 1 << 31:
            self._d_min = self._d_max = None                # a clock wrapped mid-window
        self._d_min = d if self._d_min is None else min(self._d_min, d)
        self._d_max = d if self._d_max is None else max(self._d_max, d)

    def field(self, decode_s: float, lock: float) -> None:
        self._fields += 1
        self._decode_s += decode_s
        self._lock_min = min(self._lock_min, lock)

    def tick(self, status=None, rtt_ms: float = 0.0, mb_s: float = 0.0, drops=(0, 0), gaps: int = 0) -> bool:
        """Close the window if a second has passed. True when a new window is ready."""
        now = time.perf_counter()
        if now - self._t0 < 1.0:
            return False
        span = now - self._t0
        self._t0 = now
        rate = self._rate or (status.rate_hz if status else 0)
        w = {
            "bus_hz": rate,
            "bus_ppm": (rate - BUS_NOMINAL_HZ) / BUS_NOMINAL_HZ * 1e6 if rate else 0.0,
            "mb_s": mb_s,
            "blocks_s": self._blocks / span,
            "drops_rx": drops[0],
            "drops_usb": drops[1],
            "gaps": gaps,
            "level": (self._lmin, self._lmax, self._lsum / 4 / self._lcnt) if self._lcnt else None,
            "bits_seen": self._bits,
            "p4_delay_ms": (max(self._p4_delay), sum(self._p4_delay) / len(self._p4_delay)) if self._p4_delay else None,
            "arrival_jitter_ms": (self._d_max - self._d_min) / 1000.0 if self._d_min is not None else None,
            "max_backlog": self._backlog if self._blocks else None,
            "min_free": self._free if self._blocks else None,
            "fields_s": self._fields / span,
            "decode_ms": 1000 * self._decode_s / self._fields if self._fields else None,
            "lock_min": self._lock_min if self._fields else None,
            "rtt_ms": rtt_ms,
        }
        if status is not None:
            w.update({
                "p4_busy_pct": status.pack_busy_permille / 10.0,
                "nodes_s": status.nodes_per_s,
                "usb_xfers_s": status.usb_xfers_per_s,
                "max_usb_gap_ms": status.max_usb_gap_us / 1000.0,
                "p4_min_free": status.min_free_blocks,
                "p4_max_backlog": status.max_backlog,
                "c5_power": status.c5_power,
                "c5_on_s": status.c5_on_s,
                "c5_resets": status.c5_resets,
                "uptime_s": status.uptime_s,
            })
        self.window = w
        self._reset()
        return True


def bits_text(bits: int) -> str:
    """Bus bits 5..0 as seen toggling, e.g. '543210' or '54-210' when bit 3 never moved."""
    return "".join(str(b) if bits >> b & 1 else "-" for b in range(5, -1, -1))


def row(w: dict) -> str:
    def f(v, fmt, none="-"):
        return none if v is None else fmt.format(v)

    lvl = w.get("level")
    p4d = w.get("p4_delay_ms")
    parts = [
        f"bus {w['bus_hz']:>9d} Hz {w['bus_ppm']:+7.1f} ppm",
        f"{w['mb_s']:5.2f} MB/s",
        f"drops {w['drops_rx']}/{w['drops_usb']} gaps {w['gaps']}",
        f"level {lvl[0]:2d}-{lvl[1]:2d} mean {lvl[2]:4.1f}" if lvl else "level -",
        f"bits {bits_text(w['bits_seen'])}",
        f"p4 delay {p4d[0]:4.1f}/{p4d[1]:4.1f} ms" if p4d else "p4 delay -",
        "spread " + f(w.get("arrival_jitter_ms"), "{:5.1f} ms"),
        "rtt " + f(w.get("rtt_ms"), "{:4.1f} ms"),
        "p4 busy " + f(w.get("p4_busy_pct"), "{:4.1f}%"),
        "usb gap " + f(w.get("max_usb_gap_ms"), "{:4.1f} ms"),
        "free " + f(w.get("p4_min_free"), "{}"),
        "fields " + f"{w['fields_s']:4.1f}/s",
        "decode " + f(w.get("decode_ms"), "{:4.1f} ms"),
        "lock " + f(w.get("lock_min"), "{:.2f}"),
        "c5 " + ("on " + str(w.get("c5_on_s", 0)) + " s" if w.get("c5_power") else "off"),
    ]
    return "  ".join(parts)
