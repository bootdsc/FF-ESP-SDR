# FF-ESP-SDR

A 40 MS/s SDR from two ESP32 boards. An ESP32-C5 receives 1.9 to 2.6 GHz and 4.9 to
6.0 GHz, an ESP32-P4 carries the raw I/Q to a PC over high speed USB at 40 MB/s, and
the PC filters it down to whatever rate SDR++ or an rtl_tcp app asks for.

| item | value |
|---|---|
| window | up to 40 MS/s complex, 4 bit I and 4 bit Q |
| USB | 44.7 MB/s measured on the link, 40 MB/s sustained with no blocks lost |
| apps | SDR++ (tested), rtl_tcp clients such as GNU Radio and Gqrx (not tested) |
| boards | Seeed XIAO ESP32-C5, Waveshare ESP32-P4-Pico, 13 wires for the SDR |

## The USB speedup

The P4's USB link started at 36.5 MB/s, too slow for 40 MS/s. Two firmware changes
took it to 44.7 MB/s:

1. The bulk IN hardware FIFO made 4 packets deep instead of 2, a small patch to
   TinyUSB's DWC2 driver. Nearly all of the gain.
2. The next transfer started from the USB interrupt instead of the TinyUSB task.
   A few tenths of a MB/s.

[`docs/USB-THROUGHPUT.md`](docs/USB-THROUGHPUT.md) explains it with code and
measurements, and covers getting more out of any ESP32's USB: the C5 and S3 Serial/JTAG
ring buffers, S3 OTG transfer sizes, and how to measure a link apart from its source.
It is written so you can hand it to an AI assistant as context.

## How it works

[`docs/HOW-THE-SDR-WORKS.md`](docs/HOW-THE-SDR-WORKS.md): the chain from antenna to
SDR++, the C5 command set, P4 capture modes and block format, the PC channelizer,
wiring, and known limits.

## Layout

| folder | what | build |
|---|---|---|
| `c5/` | C5 firmware, a fork of C5VRX | ESP-IDF 6.0.2 exactly; `c5\build.cmd` |
| `p4/` | P4 bridge firmware: capture and USB | ESP-IDF 5.5; `p4\build.cmd` |
| `pc/` | PC app and servers, Python | numpy, scipy, Pillow; `pc\run.bat` |
| `docs/` | the two notes above | |

Set `IDF_PATH` to the right ESP-IDF before running a build script. The first P4
flash uses its USB-C port (`p4\flash.cmd COMn`). After that the P4 updates itself
over the high speed cable (`p4\update_via_hs.cmd`) and flashes the C5 for you
(`c5\flash_via_p4.cmd`). For those, set `ESPTOOL_PYTHON` to a Python with esptool.

SDR++: `pc\sdrpp.bat` starts the server and SDR++ together (set `SDRPP_DIR` to your
SDR++ folder). rtl_tcp: `pc\rtl_tcp.bat`, port 1234.

Plug in one USB cable at a time. The C5's 5V is tied to the P4's VSYS, and both
cables at once can kill a board.

## Licences

Our code and docs: MIT, see [`LICENSE`](LICENSE). Free for any use, commercial or
private; keep the copyright notice. `c5/` stays GPL-3.0-only from C5VRX, and the
TinyUSB component stays MIT. Details in [`THIRD_PARTY.md`](THIRD_PARTY.md).

## Credits

C5VRX by Twotoz: the C5 receiver this builds on. TinyUSB by hathach. SDR++ by
Alexandre Rouma.

Designed by Bootdsc, encabulated by Claude.
