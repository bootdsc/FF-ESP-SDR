"""Demo source through the threaded pipeline, real time, headless.

    python -B tests\\test_pipeline.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import proto                                  # noqa: E402
from fpvview.pipeline import DemoSource, Pipeline          # noqa: E402


def one(std: str, mode: int) -> str | None:
    p = Pipeline(lambda: DemoSource(std, mode))
    p.start()
    end = time.perf_counter() + 15  # the demo precomputes its frames first
    while p.frame_no < 5 and time.perf_counter() < end:
        time.sleep(0.05)
    f0, t0 = p.frame_no, time.perf_counter()
    time.sleep(3.0)
    rate = (p.frame_no - f0) / (time.perf_counter() - t0)
    st = p.stats
    p.stop()
    p.join(3)
    want = 50 if std == "PAL" else 59.94
    print(f"  {std} {proto.MODE_NAMES[mode]}: {rate:.1f} fields/s of {want}, {st.mb_s:.1f} MB/s, "
          f"{st.signal}, lock {st.lock:.2f}, gaps {st.gaps}")
    if st.error:
        return st.error
    if rate < 0.95 * want:
        return f"{std} {proto.MODE_NAMES[mode]} only {rate:.1f} fields/s"
    if st.gaps:
        return f"{std} gaps {st.gaps}"
    if p.latest is None or p.latest.shape != ((576 if std == "PAL" else 480), 720, 3):
        return f"{std} frame shape {None if p.latest is None else p.latest.shape}"
    return None


def main() -> int:
    errs = [e for e in (one("PAL", proto.MODE_A6), one("NTSC", proto.MODE_A6),
                        one("PAL", proto.MODE_C6)) if e]
    for e in errs:
        print("  FAIL", e)
    print(f"{'PASS' if not errs else 'FAIL'} {3 - len(errs)}/3 passed")
    return 1 if errs else 0


if __name__ == "__main__":
    raise SystemExit(main())
