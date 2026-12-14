# Licences

Each part keeps its own licence. How you combine them is up to you.

| Part | Origin | Licence | Changes here |
|---|---|---|---|
| everything not listed below: `p4/` (except the TinyUSB component), `pc/`, `docs/`, root files | ours | MIT, see `LICENSE` | |
| `c5/` (C5 firmware, its docs and pictures) | C5VRX by Twotoz, commit in `c5/UPSTREAM_COMMIT.txt` | GPL-3.0-only, see `c5/LICENSE` | `fork_pins.h`, `fork_cmd.c`, pin moves, bus clock out |
| `p4/components/espressif__tinyusb` | TinyUSB (hathach), as packaged by Espressif | MIT, see its `LICENSE` | `dcd_dwc2.c` `dfifo_alloc`: deeper bulk IN TX FIFO under `CFG_TUD_DWC2_IN_FIFO_PACKETS` |
| `pc/fpvview/sdrpp_server.py` | none copied; protocol written from reading SDR++ (AlexandreRouma/SDRPlusPlus, GPL-3.0) | MIT, ours | |

Not in this repository: ESP-IDF (Apache-2.0), SDR++ (GPL-3.0), esptool (GPL-2.0).
Install them yourself.

A firmware image built from `c5/` is GPL-3.0-only. The P4 firmware and the PC app
talk to it over wires and USB, as separate programs.
