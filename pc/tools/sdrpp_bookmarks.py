"""Write fpvview.bands.BOOKMARKS into SDR++'s Frequency Manager config, one list per group.

    python -B tools\\sdrpp_bookmarks.py CONFIG_DIR

SDR++ must be closed: it rewrites its config on exit. Lists of the same name are
replaced; other lists are kept. Mode RAW (7), so selecting a bookmark only tunes.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fpvview import bands  # noqa: E402

RAW = 7
BANDWIDTH = 2_000_000


def main() -> int:
    path = Path(sys.argv[1]) / "frequency_manager_config.json"
    conf = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    lists = conf.setdefault("lists", {})
    for group, marks in bands.BOOKMARKS.items():
        lists[group] = {"showOnWaterfall": True, "bookmarks": {
            f"{name} {mhz}": {"frequency": float(mhz * 1_000_000), "bandwidth": float(BANDWIDTH), "mode": RAW}
            for name, mhz in marks if bands.check(mhz * 1_000_000)[0]}}
    conf["selectedList"] = "Wi-Fi 2.4 GHz"
    conf.setdefault("bookmarkDisplayMode", 1)
    path.write_text(json.dumps(conf, indent=4), encoding="utf-8")
    print(f"PASS wrote {len(bands.BOOKMARKS)} lists, "
          f"{sum(len(v['bookmarks']) for k, v in lists.items() if k in bands.BOOKMARKS)} bookmarks")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
