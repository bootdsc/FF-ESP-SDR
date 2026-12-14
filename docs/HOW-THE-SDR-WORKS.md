# How the ESP32-C5 plus P4 SDR works

An ESP32-C5 receives, an ESP32-P4 carries the samples to a PC over high speed USB,
and the PC does all the filtering. SDR++ uses it like any other SDR (tested). Other
apps that speak rtl_tcp, such as GNU Radio and Gqrx, should work too (not tested).

Every number is from our own boards, October 2026, unless it says "unverified" or
"arithmetic". The USB speedup has its own note: `USB-THROUGHPUT.md`, section 6.

| item | value |
|---|---|
| tuning | 1900 to 2600 and 4900 to 6000 MHz (limits we set in software) |
| widest window | 40 MS/s complex; the C5's 40 MHz filter ends at about +-20 MHz |
| sample | 4 bit I and 4 bit Q (sign plus 3 bits each), one byte |
| rates offered to SDR apps | 40, 20, 10, 5, 2.5, 1.25 MS/s |
| USB | USB 2.0 high speed bulk, WinUSB, no driver install on Windows |

## 1. The chain

    antenna
      -> XIAO ESP32-C5 radio, C5VRX fork firmware
      -> 8 pads of raw I/Q plus a 40 MHz clock pad, 3.3 V, short wires
      -> ESP32-P4 (Waveshare P4-Pico): PARLIO RX, DMA, 64 KiB blocks
      -> high speed USB, vendor bulk endpoint, 512 byte packets
      -> PC: reader thread, channelizer, SDR++ server or rtl_tcp server

The C5 alone cannot do this: its only USB is the full speed Serial/JTAG port, about
1 MB/s at best, and 40 MS/s at one byte a sample is 40 MB/s.

## 2. The C5: radio and pads

- Firmware is a fork of C5VRX (Twotoz, GPL-3.0-only), an analog FPV video receiver
  for the XIAO ESP32-C5. C5VRX drives the receiver's raw I/Q onto the modem debug
  pads at all times. The fork adds a bus clock out and a command line.
- The pads carry sign plus 3 ADC bits for I and for Q. Command `L` picks which 3
  bits: coarse (ADC bits 6 to 8), fine, or ultrafine (ADC bits 4 to 6, default).
- The 40 MHz clock comes out on the MTMS back pad (PARLIO TX clock).
- The pads change at 80 MHz. The P4 samples one clock edge, so it sees 40 MS/s.
  It samples on the falling edge: on the rising edge 1.4 % of samples jumped 8
  steps or more, on the falling edge 73 parts per million.
- The P4 sends one way text commands into the C5's BOOT pad, UART at 115200:

| command | effect |
|---|---|
| `S` | SDR mode: the C5's own gain and tracking loops pause; the host sets them |
| `V` | video mode: C5VRX's own loops run |
| `F <MHz>` | tune; locks on the 2.4 and 5 GHz Wi-Fi bands, elsewhere not guaranteed |
| `O <kHz>` | fine offset, +-2500 kHz |
| `G <index>` | gain table index |
| `W <20\|40>` | analog bandwidth class |
| `D <0\|1>` | DC hold: C5VRX's tables (1, default) or the radio library's codes (0) |
| `L <0..2>` | which ADC bits reach the pads |

The P4 keeps the last of each command and replays them 1.5 s after the C5's clock
starts, so a C5 reset does not lose the settings.

- Power: the P4 holds the C5's EN pad. The C5 runs only while the PC renews a
  5 second lease; the PC app renews it each second and switches it off on close.
- The C5 can be flashed through the P4: the P4 holds BOOT low, releases EN and
  relays the C5's UART over USB control transfers to esptool.

## 3. The P4: capture and blocks

- PARLIO RX, 8 bit, clocked by the C5's 40 MHz pad, DMA into internal RAM. No CPU
  touches the raw samples until packing.
- Modes, chosen by the PC:

| mode | rate | USB load | payload |
|---|---|---|---|
| RI8 | 40 MS/s | 40 MB/s | raw pad byte: Q bits 0 to 3, I bits 4 to 7 |
| S20 | 20 MS/s | 25 MB/s | neighbouring pairs summed, 5+5 bits, 4 samples in 5 bytes |
| S10 | 10 MS/s | 20 MB/s | 4 sample boxcar, int8 I and Q |
| S5 | 5 MS/s | 10 MB/s | 8 sample boxcar, int8 I and Q |
| T | none | link test | byte counter, no capture |
| LA | 160 MHz | | logic analyser: clock line and 7 pads, for wiring checks |

The SDR app servers always ask for RI8 and filter on the PC (section 5). The P4's
boxcar modes let some out of band signal alias in; the PC uses a proper low-pass.

- One block is 65,024 bytes, one USB transfer of 127 packets of 512 bytes. A 56 byte
  header starts each block: magic `C5VU`, version, mode, sequence number, capture
  drops, USB drops, measured bus rate, P4 timestamps, bus levels and which bits
  toggled (a wiring check).
- Everything else goes over vendor control requests: mode, status, C5 power, C5
  commands, runtime parameters, P4 firmware update, C5 flash relay.
- An MS OS 2.0 descriptor makes Windows bind WinUSB itself.

Wire format: `p4/main/proto.h` is the one source; `pc/fpvview/proto.py` mirrors it and
`pc/tests/test_proto.py` fails on drift.

## 4. The USB speedup

The link went from 36.5 to 44.7 MB/s on the counter test, and the raw 40 MS/s
stream from dropping blocks to none lost. Two firmware changes made it:

1. The big one: the bulk IN hardware FIFO made 4 packets deep instead of 2, a local
   patch in TinyUSB's DWC2 driver. Almost all of the gain.
2. The small one: the next USB transfer started from the transfer complete
   interrupt instead of a hop through the TinyUSB task, plus the firmware built at
   -O2. On its own it added a few tenths of a MB/s.

Both rest on a pool of 3 blocks sent by DMA with no copy, and on the PC keeping 8
large reads always queued. Code, figures and the patch: `USB-THROUGHPUT.md`,
section 6.

## 5. The PC

- `usb_link.py`: WinUSB through ctypes, nothing to install. 8 overlapped reads of
  8 blocks each always in flight, RAW_IO on. If a previous program quit mid
  transfer, the stream re-aligns on the block magic at a 512 byte boundary.
- `iqstream.py` and `dsp.py`: one stream shared by both servers. Lower rates go
  through an overlap-save FFT channelizer (50,000 point, 800 Hz bins, 10,001 tap
  Kaiser low-pass), any rate in 4 kHz steps, tuned to the hertz. Cost: about 0.56 s
  of one core per second of 40 MS/s on a Ryzen 7 5800H.
- Offset tuning: the C5 is tuned rate/2 plus 300 kHz above the wanted centre,
  so its DC spike falls outside the band shown. At filtered rates the centre sits
  0.1 to 0.3 dB over the median; at raw 40 MS/s there is no room to move it and the
  spike stands about 45 dB.
- `sdrpp_server.py`: the SDR++ server protocol on port 5259, written from reading
  SDR++'s source, no code copied. 64 bit frequency, so 5 GHz works directly.
- `rtl_tcp.py`: rtl_tcp on port 1234. Its frequency field is 32 bit, so 5 GHz is
  sent wrapped: in SDR++ set the source offset to -4294967296 Hz.
- Delivered rates measured through the SDR++ server: 40.00, 20.12, 10.05, 5.01,
  2.50, 1.25 MS/s.

## 6. Wiring, SDR lines only

| P4-Pico | XIAO C5 |
|---|---|
| GPIO15 | MTMS |
| GPIO17 | D0 |
| GPIO18 | D1 |
| GPIO19 | D2 |
| GPIO21 | D3 |
| GPIO22 | D10 |
| GPIO23 | MTDO |
| GPIO26 | MTDI |
| GPIO27 | MTCK |
| GPIO16 | EN |
| GPIO32 | BOOT |
| VSYS | 5V |
| GND | GND |

Q is D0 to D3 with D3 the sign; I is D10, MTDO, MTDI, MTCK with MTCK the sign.
MTMS, MTDO, MTDI and MTCK are back pads on the XIAO. Source: `p4/main/board.h`.

The C5's 5V is tied to the P4's VSYS, so either USB cable powers both boards. Plug
in one USB cable at a time, never both: we have lost a P4-Pico to USB mix-ups.

## 7. Known limits

- Levels: gain and pad lane barely change the pad level, and whole rows jump about
  10 dB. The pads behave as if level normalized. Unexplained.
- The C5's gain and DC tables were characterised at 5.8 GHz; elsewhere they are
  used as is.
- One block is lost at each start at 40 MHz width, inside the C5's boot window.
- Above 5750 MHz about 20 dB weaker: ESPsoup README, their boards, unverified.
- 80 MS/s (both clock edges) was checked and not built: 80 MB/s is past high speed
  bulk, and the C5's filter ends at +-20 MHz anyway.

## 8. Where the code is

| part | files |
|---|---|
| C5 fork | `c5/main/fork_cmd.c`, `c5/main/fork_pins.h` |
| P4 capture and USB | `p4/main/capture.c`, `p4/main/link.c`, `p4/main/proto.h`, `p4/main/board.h` |
| USB speedup | `p4/main/tusb/tusb_config.h`, `p4/components/espressif__tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c` |
| PC | `pc/fpvview/usb_link.py`, `iqstream.py`, `dsp.py`, `sdrpp_server.py`, `rtl_tcp.py` |

Licences: `c5/` stays GPL-3.0-only (C5VRX). The TinyUSB component is MIT. Details in
`THIRD_PARTY.md`.
