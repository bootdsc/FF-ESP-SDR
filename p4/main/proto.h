/* Wire protocol between the P4 bridge and the PC decoder. This file is the one
 * source; pc/proto.py mirrors it and pc/tests/test_proto.py fails on drift. */
#pragma once
#include <stdint.h>

#define C5VU_MAGIC          0x55563543u /* "C5VU" little endian */
#define C5VU_VERSION        2
/* One USB transfer per block, as large as TinyUSB allows (16 bit length): 127
 * full 512 byte packets. Fewer, larger transfers keep the link steady. */
#define C5VU_BLOCK_BYTES    65024
#define C5VU_HEADER_BYTES   56          /* payload stays a multiple of 24: every mode packs whole units */
#define C5VU_PAYLOAD_BYTES  (C5VU_BLOCK_BYTES - C5VU_HEADER_BYTES)
#define C5VU_STATUS_BYTES   64

#define C5VU_VID            0x1209
#define C5VU_PID            0x0001

/* Vendor requests, device recipient. */
#define C5VU_REQ_SET_MODE   0x10    /* OUT, wValue = mode */
#define C5VU_REQ_GET_STATUS 0x11    /* IN, C5VU_STATUS_BYTES, c5vu_status_t; renews the lease */
#define C5VU_REQ_SET_POWER  0x12    /* OUT, wValue 1 = C5 on, 0 = off. Also renews the lease */
#define C5VU_REQ_C5_CMD     0x13    /* OUT, data = one C5 command line (no newline), up to 47 bytes */
#define C5VU_REQ_SET_PARAM  0x14    /* OUT, 8 bytes: u16 id, u16 0, i32 value. RAM only: defaults at power-up */
#define C5VU_REQ_GET_PARAM  0x15    /* IN, 4 bytes i32, wValue = id */
#define C5VU_REQ_OTA_BEGIN  0x30    /* OUT, 4 bytes u32 image size: P4 firmware update into the other slot */
#define C5VU_REQ_OTA_DATA   0x31    /* OUT, up to C5VU_CHUNK bytes, in order */
#define C5VU_REQ_OTA_END    0x32    /* OUT, no data: check, select, reboot in 300 ms */
#define C5VU_REQ_C5_FLASH   0x40    /* OUT, wValue 1: C5 into download mode, serial relay on; 0: back to run */
#define C5VU_REQ_UART_TX    0x41    /* OUT, up to C5VU_CHUNK bytes to the C5 ROM loader */
#define C5VU_REQ_UART_RX    0x42    /* IN, up to wLength bytes from the C5 ROM loader (0 if none) */
#define C5VU_REQ_UART_BAUD  0x43    /* OUT, wValue = baud / 100 */
#define C5VU_CHUNK          4096

/* Runtime parameters (SET_PARAM / GET_PARAM). */
#define C5VU_P_CMD_ATTACH       0   /* command line: 0 after the C5 clocks (default), 1 at host mount, 2 never */
#define C5VU_P_CMD_OPEN_DRAIN   1   /* 1 open drain (default), 0 push-pull */
#define C5VU_P_FREE_RUN         2   /* 1: no host since power-up leaves the C5 free (default) */
#define C5VU_P_FREE_RUN_MS      3   /* 3000 */
#define C5VU_P_LEASE_MS         4   /* 5000 */
#define C5VU_P_NO_CLOCK_KICK_S  5   /* 60; 0 = never */
#define C5VU_P_REPLAY_MS        6   /* 1500 */
#define C5VU_P_PULLS_WHEN_OFF   7   /* 1 pull the bus low while the C5 is off (default), 0 none */
#define C5VU_P_CAPTURE_SRC      8   /* -1 by mode (default), 0 video bus, 1 I/Q pads */
#define C5VU_P_SAMPLE_EDGE      9   /* -1 by source (default: video rising, I/Q falling), 0 rising, 1 falling; next capture start */
#define C5VU_P_C5_FORCE         10  /* -1 lease (default), 0 held off, 1 on regardless of lease */
#define C5VU_P_CAPTURE_RESTART  11  /* write 1: restart capture now */
#define C5VU_P_PRE_RELEASE_US   12  /* 1000: pulls off this long before EN is released */
#define C5VU_P_COUNT            13
#define C5VU_REQ_MS_OS_20   0x20    /* MS OS 2.0 descriptor set, wIndex 7 */

/* The C5 stays on only while the host renews its lease (SET_POWER or
 * GET_STATUS) at least this often; otherwise the P4 holds it in reset. */
#define C5VU_LEASE_MS       5000

#define C5VU_FLAG_GAP       0x01    /* samples were lost before this block */

/* Payload formats. 6 bit packs: 4 samples in 3 bytes, s0 | s1<<6 | s2<<12 | s3<<18,
 * little endian. Payload is always a whole number of 8 raw sample units. */
#define C5VU_MODE_A6        0   /* 40 MS/s, 6 bit packed, 30 MB/s */
#define C5VU_MODE_B8        1   /* 20 MS/s, pair sum << 1, 8 bit, 20 MB/s */
#define C5VU_MODE_C6        2   /* 20 MS/s, pair average, 6 bit packed, 15 MB/s */
#define C5VU_MODE_R8        3   /* 40 MS/s raw bus byte, 40 MB/s, debug */
#define C5VU_MODE_T         4   /* byte counter, no capture, USB test */
/* SDR modes capture the C5's raw I/Q pads (4 bit I and Q, signed, 40 MS/s) and
 * put the C5 in SDR mode. Payload: int8 I, int8 Q, interleaved. */
#define C5VU_MODE_S10       5   /* 10 MS/s complex, 4 sample boxcar, 20 MB/s */
#define C5VU_MODE_S5        6   /* 5 MS/s complex, 8 sample boxcar, 10 MB/s */
#define C5VU_MODE_RI8       7   /* raw I/Q pad byte, 40 MS/s, 40 MB/s, debug: Q bits 0-3, I bits 4-7 */
/* Logic analyzer: the P4 samples on its own 160 MHz clock (4 per bus clock),
 * bit 0 = the C5 bus clock line, bits 1-7 = I/Q pads 0-6. Blocks are
 * contiguous inside; USB drops whole blocks between them. */
#define C5VU_MODE_LA        8
/* 20 MS/s complex, adjacent pad pairs summed, 25 MB/s. Per sample 10 bits: Q sum
 * bits 0-4, I sum bits 5-9, each offset by 16 (0..30 = -16..14); 4 samples in 5
 * bytes, s0 | s1<<10 | s2<<20 | s3<<30, little endian. */
#define C5VU_MODE_S20       9
#define C5VU_MODE_COUNT     10
#define C5VU_LA_HZ          160000000

/* Bus statistics in a header come from the first C5VU_LEVEL_SAMPLE raw bytes of
 * every capture node in the block: a sample, not every byte. */
#define C5VU_LEVEL_SAMPLE   64

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint8_t  mode;
    uint8_t  flags;
    uint32_t seq;           /* block counter, wraps */
    uint32_t payload_bytes;
    uint32_t samples;       /* samples in this payload after decimation */
    uint32_t drops_rx;      /* capture nodes lost, cumulative */
    uint32_t drops_usb;     /* blocks lost for want of a free USB buffer, cumulative */
    uint32_t rate_hz;       /* raw bus samples per second, last second */
    /* v2: timing and bus health */
    uint32_t t_first_us;    /* P4 clock, low 32 bits: capture node of the first sample finished */
    uint32_t t_done_us;     /* P4 clock: block handed to USB */
    uint8_t  level_min;     /* raw 6 bit bus codes, sampled */
    uint8_t  level_max;
    uint16_t level_mean_x4;
    uint8_t  bits_seen;     /* bit i set: bus bit i toggled in the sample (wiring check) */
    uint8_t  c5_power;
    uint8_t  backlog;       /* capture nodes waiting when the block finished */
    uint8_t  free_blocks;   /* USB blocks free at that moment */
    uint32_t nodes_total;   /* capture nodes since P4 boot, wraps */
    uint32_t reserved;
} c5vu_header_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint8_t  mode;
    uint8_t  mounted;
    uint32_t seq;
    uint32_t usb_bytes_per_s;
    uint32_t c5_power;      /* 0 off (held in reset), 1 on */
    uint32_t drops_rx;
    uint32_t drops_usb;
    uint32_t rate_hz;
    /* v2: headroom, since the previous status read */
    uint16_t pack_busy_permille;    /* P4 packing core busy share, last second */
    uint16_t nodes_per_s;           /* capture interrupts, last second */
    uint8_t  min_free_blocks;       /* lowest USB free blocks seen */
    uint8_t  max_backlog;           /* deepest capture backlog seen */
    uint8_t  c5_resets;             /* no-clock resets since boot */
    uint8_t  reserved8;
    uint32_t max_usb_gap_us;        /* longest wait between USB transfers while data was queued */
    uint32_t uptime_s;
    uint32_t c5_on_s;               /* seconds the C5 has been on, this power cycle */
    uint32_t usb_xfers_per_s;
    uint32_t reserved0;
    uint32_t reserved1;
} c5vu_status_t;

_Static_assert(sizeof(c5vu_header_t) == C5VU_HEADER_BYTES, "header size");
_Static_assert(sizeof(c5vu_status_t) == C5VU_STATUS_BYTES, "status size");
_Static_assert(C5VU_PAYLOAD_BYTES % 24 == 0, "payload must pack whole units in every mode");
