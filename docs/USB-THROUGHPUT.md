# More bytes per second through an ESP32's USB

Written for an AI assistant helping someone stream SDR samples (or any bulk data)
between an ESP32 and a PC. Every number is from our own boards, October and
November 2026, unless it says "theoretical" or "not measured". Read section 1 first:
it decides which of the rest applies.

## 1. Which USB the chip has decides the ceiling

| chip | USB hardware | speed | read |
|---|---|---|---|
| ESP32-C5 | USB Serial/JTAG only, no OTG | full speed, 12 Mbit/s | sections 3 to 8 |
| ESP32-S3 | USB Serial/JTAG and USB OTG | full speed | sections 3 to 5, 7 |
| ESP32-P4 | high speed OTG port (the one we used) | 480 Mbit/s | section 6 |

Source for C5 and S3: ESP-IDF v6.0.2 `components/soc/<chip>/include/soc/soc_caps.h`.
esp32c5 defines `SOC_USB_SERIAL_JTAG_SUPPORTED` and not `SOC_USB_OTG_SUPPORTED`;
esp32s3 defines both.

Full speed bulk moves 64 byte packets, at most 19 per 1 ms frame: 1,216,000 bytes
a second, theoretical (USB 2.0 specification, table 5-9). Real links land below
that. So a C5 on its own USB cannot carry megasamples of 8 bit I/Q, whatever the
buffers. Sample rates a C5 alone can reach, arithmetic only:

| link rate | int8 I + int8 Q (2 bytes a sample) | 4 bit I + 4 bit Q (1 byte a sample) |
|---|---|---|
| 712 kB/s (our S3 Serial/JTAG, measured, PC to board) | 356 kS/s | 712 kS/s |
| 1,216 kB/s (full speed bulk, theoretical) | 608 kS/s | 1.2 MS/s |

## 2. The rule behind every fix

The host polls a bulk endpoint. Bandwidth is lost whenever the host asks and the
device has nothing staged, or the device has data and the host has no read posted.
Every change below closes one of those gaps:

- big transfers, so per transfer overhead and wake ups are rare;
- several transfers or chunks in flight at each end, so the next is ready before
  the last finishes;
- a hardware FIFO deep enough to stage packets ahead of the bus;
- the next transfer queued from the completion interrupt, not a task;
- nothing else sharing the data path (logs, console, copies), and code built at -O2.

## 3. USB Serial/JTAG: the driver's ring buffers

The ESP-IDF driver (`esp_driver_usb_serial_jtag`, v6.0.2) keeps one byte ring
buffer per direction. Defaults from `USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT()`:
`tx_buffer_size = 256`, `rx_buffer_size = 256`. The interrupt moves at most 64
bytes (one packet) per call between the ring and the hardware FIFO. A 256 byte
ring covers about 0.2 ms at full speed, so any pause on either side stalls the
producer or drops data. Raising the ring is the first change; it costs internal RAM.

```c
#include "driver/usb_serial_jtag.h"

usb_serial_jtag_driver_config_t u = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
u.rx_buffer_size = 40960;   /* what we use for PC -> board (section 4) */
u.tx_buffer_size = 2048;    /* raise this one for board -> PC (SDR)    */
usb_serial_jtag_driver_install(&u);
```

## 4. What we run: video frames PC to board on Serial/JTAG (XIAO ESP32-S3)

An e-paper video player sends compressed frames from the PC to an ESP32-S3 over
USB Serial/JTAG. The receive path is a credit window:

- the driver's receive ring is 40,960 bytes;
- the board grants room one 8 KiB chunk at a time by sending one byte, 0x06;
- the PC sends only what it was granted, in 8 KiB writes, and counts the 0x06
  bytes it reads back as credits;
- up to 4 chunks (32 KiB) are granted ahead; the ring stays larger than the window,
  because the driver drops whatever does not fit in its ring.

| window | throughput | stalls on the same clip | total stall time |
|---|---|---|---|
| 3 chunks | 631 kB/s | 165 | 3.0 s |
| 4 chunks | 712 kB/s | 110 | 1.2 s |

The ring could not grow further: internal RAM had 35.8 KB free at idle.

Board side, in outline:

```c
#define RXCHUNK  8192
#define RXWINDOW 4

static bool read_paced(uint8_t *dst, uint32_t n)
{
    uint32_t got = 0, granted = 0;
    while (got < n) {
        while (granted < n && granted - got < RXWINDOW * RXCHUNK) {
            uint8_t ack = 0x06;
            usb_serial_jtag_write_bytes(&ack, 1, pdMS_TO_TICKS(20));
            granted += (n - granted > RXCHUNK) ? RXCHUNK : n - granted;
        }
        uint32_t want = (n - got > RXCHUNK) ? RXCHUNK : n - got;
        if (!read_exact(dst + got, want)) return false;  /* loops usb_serial_jtag_read_bytes */
        got += want;
    }
    return true;
}
```

PC side: open the port with DTR and RTS both off. On our S3, opening this port with
pyserial's defaults reset the board. The C5 uses the same peripheral; not tested there.

## 5. Board to PC on Serial/JTAG, for an SDR on a bare C5

Same idea reversed. We have not measured this direction on Serial/JTAG; treat it
as the plan, and measure (section 7).

1. `tx_buffer_size` as large as internal RAM allows (16 to 32 KiB is a start).
2. The capture task writes whole blocks with `usb_serial_jtag_write_bytes(buf, len, 0)`
   and counts any shortfall as dropped samples. Capture never waits on USB.
3. A small header per block: magic, sequence number, drop counter. The PC then
   counts losses instead of guessing, and re-aligns on the magic after a restart.
4. Nothing else on that port while streaming. Move the console to a UART or turn
   logging off. The C5VRX project documents `fflush(stdout)` blocking a task
   indefinitely through `usb_serial_jtag_wait_tx_done()` when no host was reading.
5. Pack samples into the fewest bits (section 1 table). We use 4 bit I plus 4 bit Q
   in one byte, and 5+5 bit pairs (4 samples in 5 bytes) at lower rates.
6. Build at -O2. Our sample packing at -Og took 100% CPU and dropped about 1000
   captures a second; -O2 fixed it.
7. PC: one thread that only reads, in large reads, into a queue; DSP elsewhere.

If the chip has OTG (S3, not C5), its own full speed bulk port beat Serial/JTAG
on the same board, 8 MB from the PC with TinyUSB CDC:

| transfer size | throughput |
|---|---|
| 64 B | 498 kB/s |
| 2048 B | 907 kB/s |
| 2048 B, USB DMA on | 908 kB/s |
| 4096 B, 8 KB FIFO | 921 kB/s |
| Serial/JTAG, same board | 712 kB/s |

Transfer size is the big lever there: 64 to 2048 bytes nearly doubled it.

## 6. Past full speed: where the megasamples came from

A C5 alone stops near 1 MB/s. To stream the C5's full 40 MHz window we moved the data
off the C5: it drives its I/Q on 8 pads (sign plus 3 bits each for I and Q, one byte
a sample) with a 40 MHz clock, an ESP32-P4 reads that with PARLIO RX, and the P4
sends it over high speed USB bulk (vendor class, WinUSB on the PC, TinyUSB on the P4).

That link went from 36.5 to 44.7 MB/s (counter test), and the raw 40 MS/s stream
(40 MB/s) from dropping blocks to 40.05 MB/s with 0 USB drops.

| change | effect measured |
|---|---|
| one USB transfer per 65,024 byte block: 127 packets of 512 B; a TinyUSB transfer length is 16 bit, so 64 KiB is the cap | baseline 36.5 MB/s |
| 3 blocks in a pool, DMA straight from the block, no copy (a 4th left no RAM for the capture ring) | part of baseline |
| next transfer started in the transfer complete interrupt, not after a hop through the TinyUSB task (that hop idled the bus about 0.5 ms per 64 KiB at -Og), plus the firmware at -O2 | 36.5 to 36.8 MB/s |
| bulk IN TX FIFO 4 packets deep instead of 2 (local TinyUSB patch, below) | 36.8 to 44.7 MB/s |
| PC: 8 overlapped `WinUsb_ReadPipe` calls always queued, 8 blocks (520,192 B) each, pipe policy `RAW_IO` on, size clipped to `MAXIMUM_TRANSFER_SIZE` | in place for every figure above; not measured alone |

The FIFO patch is in TinyUSB's DWC2 driver as vendored by the Espressif component
(`espressif__tinyusb`, `src/portable/synopsys/dwc2/dcd_dwc2.c`, function
`dfifo_alloc`, after the TX FIFO size is computed). `CFG_TUD_DWC2_IN_FIFO_PACKETS`
is our own macro, not upstream; the patch must be re-applied if the component updates.

```c
#ifdef CFG_TUD_DWC2_IN_FIFO_PACKETS
    if (epnum != 0) {
      const uint16_t deep = (uint16_t) (tu_div_ceil(packet_size, 4) * CFG_TUD_DWC2_IN_FIFO_PACKETS);
      if (deep > fifo_size && _dcd_data.dfifo_top >= deep + dwc2->grxfsiz) {
        fifo_size = deep;   /* used only if it fits */
      }
    }
#endif
```

```c
/* tusb_config.h */
#define CFG_TUD_DWC2_DMA_ENABLE       1
#define CFG_TUD_DWC2_IN_FIFO_PACKETS  4   /* 2 KiB of the HS core's 4 KiB */
```

Restart from the interrupt, using the app class driver's `xfer_isr` hook:

```c
static bool drv_xfer_isr(uint8_t rhport, uint8_t ep, xfer_result_t result, uint32_t n)
{
    if (ep != s_ep) return false;
    BaseType_t woken = pdFALSE;
    uint8_t *done = s_inflight, *b;
    s_inflight = NULL;
    if (s_open && xQueueReceiveFromISR(s_ready, &b, &woken) == pdTRUE) {
        s_inflight = b;
        if (!usbd_edpt_xfer(rhport, s_ep, b, BLOCK_BYTES)) {
            s_inflight = NULL;
            xQueueSendFromISR(s_free, &b, &woken);
        }
    }
    if (done) xQueueSendFromISR(s_free, &done, &woken);
    portYIELD_FROM_ISR(woken);
    return true;
}
```

The same three ideas (deeper hardware FIFO, bigger transfers, restart from the
interrupt) apply to any DWC2 OTG port, including the S3's full speed one.

## 7. Measure the link apart from the source

- Give the firmware a test mode that sends a counter pattern with no capture. The
  PC checks the sequence and prints MB/s and gaps. That is the link's ceiling.
- Our first "ceiling" of 29.5 MB/s was the P4 too slow writing its own pattern, not
  USB. Make the pattern cheap or pre-fill it.
- Report per second: bytes, blocks lost for want of a free buffer, lowest free
  buffer count, longest gap between back to back transfers. A full pool with gaps
  is the link; an empty pool is the source.

## 8. Checklist for a C5 SDR

1. Decide the rate from section 1: bits per sample times sample rate must sit under
   about 700 kB/s on Serial/JTAG.
2. Raise `tx_buffer_size`; write whole blocks with timeout 0; count drops.
3. Block header with magic, sequence, drop counter.
4. Console and logs off the data port; -O2.
5. Pack to the fewest bits; filter and decimate on the C5 only if CPU allows.
6. PC reader thread with large reads; DTR and RTS off on open.
7. Counter test first, then real samples.
8. Need more than about 1 MB/s: the C5's USB cannot do it. Move the samples to a
   chip with high speed USB (section 6).
