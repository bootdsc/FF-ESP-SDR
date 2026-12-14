"""proto.py must match p4/main/proto.h, the one source of the wire format.

    python -B tests\\test_proto.py
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from fpvview import proto      # noqa: E402

HEADER = ROOT.parent / "p4" / "main" / "proto.h"
DESC = ROOT.parent / "p4" / "main" / "usb_desc.c"

PAIRS = {
    "C5VU_MAGIC": "MAGIC", "C5VU_VERSION": "VERSION", "C5VU_BLOCK_BYTES": "BLOCK_BYTES",
    "C5VU_HEADER_BYTES": "HEADER_BYTES", "C5VU_VID": "VID", "C5VU_PID": "PID",
    "C5VU_REQ_SET_MODE": "REQ_SET_MODE", "C5VU_REQ_GET_STATUS": "REQ_GET_STATUS",
    "C5VU_REQ_MS_OS_20": "REQ_MS_OS_20", "C5VU_FLAG_GAP": "FLAG_GAP",
    "C5VU_REQ_SET_POWER": "REQ_SET_POWER", "C5VU_LEASE_MS": "LEASE_MS",
    "C5VU_STATUS_BYTES": "STATUS_BYTES", "C5VU_LEVEL_SAMPLE": "LEVEL_SAMPLE",
    "C5VU_REQ_C5_CMD": "REQ_C5_CMD", "C5VU_MODE_S10": "MODE_S10", "C5VU_MODE_S5": "MODE_S5",
    "C5VU_MODE_RI8": "MODE_RI8", "C5VU_MODE_LA": "MODE_LA", "C5VU_LA_HZ": "LA_HZ",
    "C5VU_REQ_SET_PARAM": "REQ_SET_PARAM", "C5VU_REQ_GET_PARAM": "REQ_GET_PARAM",
    "C5VU_REQ_OTA_BEGIN": "REQ_OTA_BEGIN", "C5VU_REQ_OTA_DATA": "REQ_OTA_DATA", "C5VU_REQ_OTA_END": "REQ_OTA_END",
    "C5VU_REQ_C5_FLASH": "REQ_C5_FLASH", "C5VU_REQ_UART_TX": "REQ_UART_TX", "C5VU_REQ_UART_RX": "REQ_UART_RX",
    "C5VU_REQ_UART_BAUD": "REQ_UART_BAUD", "C5VU_CHUNK": "CHUNK", "C5VU_P_COUNT": "P_COUNT",
    "C5VU_MODE_A6": "MODE_A6", "C5VU_MODE_B8": "MODE_B8", "C5VU_MODE_C6": "MODE_C6",
    "C5VU_MODE_R8": "MODE_R8", "C5VU_MODE_T": "MODE_T", "C5VU_MODE_COUNT": "MODE_COUNT",
    "C5VU_MODE_S20": "MODE_S20",
}


def main() -> int:
    text = HEADER.read_text(encoding="utf-8")
    defs = {m.group(1): int(m.group(2).rstrip("u"), 0)
            for m in re.finditer(r"#define\s+(\w+)\s+(0x[0-9A-Fa-f]+u?|\d+u?)\b", text)}
    errs = []
    for c, py in PAIRS.items():
        if c not in defs:
            errs.append(f"{c} missing from proto.h")
        elif defs[c] != getattr(proto, py):
            errs.append(f"{c} = {defs[c]} but proto.{py} = {getattr(proto, py)}")

    fields = re.search(r"\{([^{}]*)\}\s*c5vu_header_t;", text).group(1)
    names = re.findall(r"uint\d+_t\s+(\w+);", fields)
    if names != list(proto.Header.__dataclass_fields__):
        errs.append(f"header fields {names} vs {list(proto.Header.__dataclass_fields__)}")
    sfields = re.search(r"\{([^{}]*)\}\s*c5vu_status_t;", text).group(1)
    snames = re.findall(r"uint\d+_t\s+(\w+);", sfields)
    if snames != list(proto.Status.__dataclass_fields__):
        errs.append(f"status fields {snames} vs {list(proto.Status.__dataclass_fields__)}")

    guid = re.search(r"Interface GUID (\{[0-9A-F-]+\})", DESC.read_text(encoding="utf-8")).group(1)
    if guid != proto.INTERFACE_GUID:
        errs.append(f"GUID {guid} vs {proto.INTERFACE_GUID}")
    chars = "".join(re.findall(r"'(.)', 0", DESC.read_text(encoding="utf-8").split("U16_TO_U8S_LE(0x0050)")[1]))
    if chars != proto.INTERFACE_GUID:
        errs.append(f"GUID bytes spell {chars}")

    pdefs = {m.group(1).lower(): int(m.group(2))
             for m in re.finditer(r"#define\s+C5VU_P_(\w+)\s+(\d+)", text) if m.group(1) != "COUNT"}
    if pdefs != proto.PARAMS:
        errs.append(f"params {pdefs} vs {proto.PARAMS}")

    for e in errs:
        print("  FAIL", e)
    print(f"{'PASS' if not errs else 'FAIL'} proto drift, {len(PAIRS) + 4} checks")
    return 1 if errs else 0


if __name__ == "__main__":
    raise SystemExit(main())
