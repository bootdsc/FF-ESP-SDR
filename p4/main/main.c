/* c5-fpv-usb P4 bridge: C5 video bus in on PARLIO RX, 64 KiB blocks out on high
 * speed USB. Core 1 packs; core 0 runs USB, the capture ISR and the console.
 * Console (UART0, 2 Mbaud): a b c r t pick the mode, one status line a second. */
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "c5ctl.h"
#include "capture.h"
#include "params.h"
#include "esp_ota_ops.h"
#include "link.h"
#include "proto.h"

static const char *TAG = "main";

static const uint8_t k_out_bytes[C5VU_MODE_COUNT] = {6, 4, 3, 8, 0, 4, 2, 8, 8, 5};   /* per 8 raw samples */
static const uint8_t k_out_samples[C5VU_MODE_COUNT] = {8, 4, 4, 8, 0, 2, 1, 8, 8, 4};
static const char *const k_mode_name[C5VU_MODE_COUNT] = {"A6", "B8", "C6", "R8", "T", "S10", "S5", "RI8", "LA",
                                                         "S20"};

static bool mode_is_iq(uint8_t m)
{
    return m == C5VU_MODE_S10 || m == C5VU_MODE_S5 || m == C5VU_MODE_RI8 || m == C5VU_MODE_LA ||
           m == C5VU_MODE_S20;
}

static volatile uint8_t s_mode = C5VU_MODE_A6;
static volatile uint32_t s_seq, s_drops_rx, s_drops_usb, s_rate_hz, s_usb_rate;

/* Headroom figures for the status request. */
static volatile uint32_t s_busy_us;             /* packing time, running total */
static volatile uint16_t s_busy_permille, s_nodes_per_s;
static volatile uint32_t s_usb_xfers_per_s;
static volatile uint8_t s_max_backlog;          /* since the last status read */

/* Packer state, core 1 only. */
static uint8_t *s_blk;
static uint32_t s_pos, s_samples;
static uint8_t s_flags = C5VU_FLAG_GAP;
static bool s_starving;
static uint8_t s_carry[8] __attribute__((aligned(4)));   /* read as words by the I/Q packers */
static uint32_t s_ncarry;

/* Per-block timing and bus statistics, core 1 only. */
static uint32_t s_slot_t_us, s_t_first_us;
static uint8_t s_backlog;
static uint8_t s_lmin = 0xFF, s_lmax, s_bits, s_prev;
static uint32_t s_lsum, s_lcnt;

static void level_sample(const uint8_t *p, uint32_t n, uint8_t mask)
{
    if (n > C5VU_LEVEL_SAMPLE) n = C5VU_LEVEL_SAMPLE;
    for (uint32_t i = 0; i < n; i++) {
        uint8_t v = p[i] & mask;
        if (v < s_lmin) s_lmin = v;
        if (v > s_lmax) s_lmax = v;
        s_bits |= v ^ s_prev;
        s_prev = v;
        s_lsum += v;
    }
    s_lcnt += n;
}

static void pk_a6(const uint8_t *s, uint8_t *d, uint32_t k)
{
    for (; k; k--, s += 8, d += 6) {
        uint32_t a = (s[0] & 63u) | (s[1] & 63u) << 6 | (s[2] & 63u) << 12 | (s[3] & 63u) << 18;
        uint32_t b = (s[4] & 63u) | (s[5] & 63u) << 6 | (s[6] & 63u) << 12 | (s[7] & 63u) << 18;
        d[0] = a; d[1] = a >> 8; d[2] = a >> 16;
        d[3] = b; d[4] = b >> 8; d[5] = b >> 16;
    }
}

static void pk_b8(const uint8_t *s, uint8_t *d, uint32_t k)
{
    for (; k; k--, s += 8, d += 4) {
        d[0] = ((s[0] & 63u) + (s[1] & 63u)) << 1;
        d[1] = ((s[2] & 63u) + (s[3] & 63u)) << 1;
        d[2] = ((s[4] & 63u) + (s[5] & 63u)) << 1;
        d[3] = ((s[6] & 63u) + (s[7] & 63u)) << 1;
    }
}

static void pk_c6(const uint8_t *s, uint8_t *d, uint32_t k)
{
    for (; k; k--, s += 8, d += 3) {
        uint32_t a = ((s[0] & 63u) + (s[1] & 63u)) >> 1;
        uint32_t b = ((s[2] & 63u) + (s[3] & 63u)) >> 1;
        uint32_t c = ((s[4] & 63u) + (s[5] & 63u)) >> 1;
        uint32_t e = ((s[6] & 63u) + (s[7] & 63u)) >> 1;
        uint32_t w = a | b << 6 | c << 12 | e << 18;
        d[0] = w; d[1] = w >> 8; d[2] = w >> 16;
    }
}

static void pk_r8(const uint8_t *s, uint8_t *d, uint32_t k)
{
    memcpy(d, s, 8 * k);
}

/* Word-wide nibble sums. XOR 0x8 turns each signed nibble (-8..7) into 0..15;
 * the multiply by 0x01010101 adds the four bytes of a masked word into the top
 * byte (max 60, no carry out). Subtract 4 x 8 to get back the signed sum. */
static inline void sum4(uint32_t w, int *i, int *q)
{
    w ^= 0x88888888u;
    *q = (int)(((w & 0x0F0F0F0Fu) * 0x01010101u) >> 24) - 32;
    *i = (int)((((w >> 4) & 0x0F0F0F0Fu) * 0x01010101u) >> 24) - 32;
}

/* 4 sample boxcar: 8 pad bytes in, 2 complex samples out (int8 I, Q). */
static void pk_s10(const uint8_t *s, uint8_t *d, uint32_t k)
{
    const uint32_t *w = (const uint32_t *)s;    /* DMA nodes are 64 byte aligned */
    for (; k; k--, w += 2, d += 4) {
        int i0, q0, i1, q1;
        sum4(w[0], &i0, &q0);
        sum4(w[1], &i1, &q1);
        d[0] = (uint8_t)(i0 * 4); d[1] = (uint8_t)(q0 * 4);    /* -32..28 -> -128..112 */
        d[2] = (uint8_t)(i1 * 4); d[3] = (uint8_t)(q1 * 4);
    }
}

/* 8 sample boxcar: 8 pad bytes in, 1 complex sample out. */
static void pk_s5(const uint8_t *s, uint8_t *d, uint32_t k)
{
    const uint32_t *w = (const uint32_t *)s;
    for (; k; k--, w += 2, d += 2) {
        int i0, q0, i1, q1;
        sum4(w[0], &i0, &q0);
        sum4(w[1], &i1, &q1);
        d[0] = (uint8_t)((i0 + i1) * 2); d[1] = (uint8_t)((q0 + q1) * 2);    /* -64..56 -> -128..112 */
    }
}

/* Pair sums: 8 pad bytes in, 4 complex samples of 5+5 bits out in 5 bytes.
 * After XOR 0x8 each nibble is 0..15; x + (x >> 8) adds byte 1 into byte 0 and
 * byte 3 into byte 2 (max 30, no carry), and the mask keeps those two sums. */
static void pk_s20(const uint8_t *s, uint8_t *d, uint32_t k)
{
    const uint32_t *w = (const uint32_t *)s;
    for (; k; k--, w += 2, d += 5) {
        uint32_t a = w[0] ^ 0x88888888u, b = w[1] ^ 0x88888888u;
        uint32_t qa = a & 0x0F0F0F0Fu, ia = (a >> 4) & 0x0F0F0F0Fu;
        uint32_t qb = b & 0x0F0F0F0Fu, ib = (b >> 4) & 0x0F0F0F0Fu;
        qa = (qa + (qa >> 8)) & 0x001F001Fu;
        ia = (ia + (ia >> 8)) & 0x001F001Fu;
        qb = (qb + (qb >> 8)) & 0x001F001Fu;
        ib = (ib + (ib >> 8)) & 0x001F001Fu;
        uint32_t s0 = (qa & 31u) | (ia & 31u) << 5, s1 = (qa >> 16) | (ia >> 16) << 5;
        uint32_t s2 = (qb & 31u) | (ib & 31u) << 5, s3 = (qb >> 16) | (ib >> 16) << 5;
        uint64_t v = s0 | s1 << 10 | s2 << 20 | (uint64_t)s3 << 30;
        d[0] = v; d[1] = v >> 8; d[2] = v >> 16; d[3] = v >> 24; d[4] = v >> 32;
    }
}

typedef void (*pack_fn)(const uint8_t *, uint8_t *, uint32_t);
static const pack_fn k_pack[C5VU_MODE_COUNT] = {pk_a6, pk_b8, pk_c6, pk_r8, NULL, pk_s10, pk_s5, pk_r8, pk_r8,
                                                pk_s20};

static bool new_block(void)
{
    s_blk = link_take(0);
    if (!s_blk) {
        if (!s_starving) s_drops_usb++;
        s_starving = true;
        s_flags |= C5VU_FLAG_GAP;
        return false;
    }
    s_starving = false;
    s_t_first_us = s_slot_t_us;
    return true;
}

static void finish_block(uint8_t mode)
{
    c5vu_header_t h = {
        .magic = C5VU_MAGIC,
        .version = C5VU_VERSION,
        .mode = mode,
        .flags = s_flags,
        .seq = s_seq++,
        .payload_bytes = s_pos,
        .samples = s_samples,
        .drops_rx = s_drops_rx,
        .drops_usb = s_drops_usb,
        .rate_hz = s_rate_hz,
        .t_first_us = s_t_first_us,
        .t_done_us = (uint32_t)esp_timer_get_time(),
        .level_min = s_lcnt ? s_lmin : 0,
        .level_max = s_lmax,
        .level_mean_x4 = s_lcnt ? (uint16_t)(s_lsum * 4u / s_lcnt) : 0,
        .bits_seen = s_bits,
        .c5_power = c5ctl_on(),
        .backlog = s_backlog,
        .free_blocks = (uint8_t)link_free_count(),
        .nodes_total = cap_head,
    };
    memcpy(s_blk, &h, sizeof(h));
    link_send(s_blk);
    s_blk = NULL;
    s_pos = s_samples = 0;
    s_flags = 0;
    s_lmin = 0xFF;
    s_lmax = s_bits = 0;
    s_lsum = s_lcnt = 0;
}

static void restart_block(void)
{
    s_pos = s_samples = 0;
    s_ncarry = 0;
    s_flags |= C5VU_FLAG_GAP;
}

/* Packs n whole 8 sample units. On USB starvation the rest is dropped. */
static void units(uint8_t mode, const uint8_t *src, uint32_t n)
{
    const uint32_t ob = k_out_bytes[mode];
    while (n) {
        if (!s_blk && !new_block()) return;
        uint32_t k = (C5VU_PAYLOAD_BYTES - s_pos) / ob;
        if (k > n) k = n;
        k_pack[mode](src, s_blk + C5VU_HEADER_BYTES + s_pos, k);
        src += 8 * k;
        n -= k;
        s_pos += ob * k;
        s_samples += k_out_samples[mode] * k;
        if (s_pos + ob > C5VU_PAYLOAD_BYTES) finish_block(mode);
    }
}

static void feed(uint8_t mode, const uint8_t *src, uint32_t n)
{
    if (s_ncarry) {
        while (s_ncarry < 8 && n) { s_carry[s_ncarry++] = *src++; n--; }
        if (s_ncarry < 8) return;
        units(mode, s_carry, 1);
        s_ncarry = 0;
    }
    units(mode, src, n / 8);
    src += n & ~7u;
    for (n &= 7u; n; n--) s_carry[s_ncarry++] = *src++;
}

static void test_block(void)
{
    static uint8_t counter;
    uint8_t *b = s_blk ? s_blk : link_take(pdMS_TO_TICKS(10));   /* reuse one held from a mode switch */
    if (!b) return;
    uint8_t *p = b + C5VU_HEADER_BYTES;
    for (uint32_t i = 0; i < C5VU_PAYLOAD_BYTES; i++) p[i] = counter++;
    s_blk = b;
    s_pos = s_samples = C5VU_PAYLOAD_BYTES;
    s_t_first_us = (uint32_t)esp_timer_get_time();
    finish_block(C5VU_MODE_T);
}

static void pack_task(void *arg)
{
    (void)arg;
    uint32_t tail = cap_head;
    uint8_t mode = s_mode;
    for (;;) {
        uint8_t req = link_req_mode;
        if (req != 0xFF) {
            link_req_mode = 0xFF;
            if (req != mode) {
                mode = req;
                s_mode = req;
                restart_block();
            }
        }

        if (mode == C5VU_MODE_T) {
            tail = cap_head;
            if (link_mounted()) test_block();
            else vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
        int64_t t0 = esp_timer_get_time();
        uint32_t head = __atomic_load_n(&cap_head, __ATOMIC_ACQUIRE);
        if (!link_mounted()) {
            tail = head;
            continue;
        }
        if (head - tail > CAP_NODES - 4) {      /* DMA has lapped us */
            s_drops_rx += head - tail - 1;
            tail = head - 1;
            restart_block();
        }
        while (tail != head) {
            uint32_t lag = head - tail;
            s_backlog = lag > 255 ? 255 : (uint8_t)lag;
            if (s_backlog > s_max_backlog) s_max_backlog = s_backlog;
            cap_slot_t sl = cap_slots[tail & (CAP_SLOTS - 1)];
            tail++;
            s_slot_t_us = sl.t_us;
            if (!s_blk && !new_block()) {
                s_ncarry = 0;
                continue;
            }
            level_sample(sl.data, sl.len, mode_is_iq(mode) ? 0xFFu : 63u);
            feed(mode, sl.data, sl.len);
        }
        s_busy_us += (uint32_t)(esp_timer_get_time() - t0);
    }
}

void link_fill_status(c5vu_status_t *st)
{
    *st = (c5vu_status_t){
        .magic = C5VU_MAGIC,
        .version = C5VU_VERSION,
        .mode = s_mode,
        .mounted = link_mounted(),
        .seq = s_seq,
        .usb_bytes_per_s = s_usb_rate,
        .c5_power = c5ctl_on(),
        .drops_rx = s_drops_rx,
        .drops_usb = s_drops_usb,
        .rate_hz = s_rate_hz,
        .pack_busy_permille = s_busy_permille,
        .nodes_per_s = s_nodes_per_s,
        .min_free_blocks = link_take_min_free(),
        .max_backlog = s_max_backlog,
        .c5_resets = c5ctl_resets(),
        .max_usb_gap_us = link_take_max_gap_us(),
        .uptime_s = (uint32_t)(esp_timer_get_time() / 1000000),
        .c5_on_s = c5ctl_on_seconds(),
        .usb_xfers_per_s = s_usb_xfers_per_s,
    };
    s_max_backlog = 0;
}

static void console_poll(void)
{
    int c = getchar();
    if (c == EOF) return;
    if (c == 'p') {                 /* bench: toggle C5 power; the lease still applies */
        c5ctl_set(!c5ctl_on());
        return;
    }
    const char *keys = "abcrtsqi";  /* A6 B8 C6 R8 T S10 S5 RI8 */
    const char *k = strchr(keys, c);
    if (k && c) link_req_mode = (uint8_t)(k - keys);
}

void app_main(void)
{
    params_init();
    c5ctl_init();                   /* first: the C5 stays in reset until the host asks */
    esp_ota_mark_app_valid_cancel_rollback();
    TaskHandle_t packer;
    xTaskCreatePinnedToCore(pack_task, "pack", 4096, NULL, 10, &packer, 1);

    esp_err_t err = link_start();
    if (err != ESP_OK) ESP_LOGE(TAG, "ERROR usb: %s", esp_err_to_name(err));
    err = capture_start(packer, CAP_SRC_VIDEO);
    if (err != ESP_OK) ESP_LOGE(TAG, "ERROR capture: %s (mode t still works)", esp_err_to_name(err));

    uint32_t last_cap = cap_bytes, last_usb = link_bytes_sent, last_busy = s_busy_us;
    uint32_t last_nodes = cap_head, last_xfers = link_xfers;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        console_poll();
        /* Video modes read the DAC bus, SDR modes the I/Q pads; the C5 follows.
         * Param CAPTURE_SRC overrides; CAPTURE_RESTART restarts (new sample edge). */
        uint8_t m = s_mode;
        if (m != C5VU_MODE_T && !c5ctl_flashing()) {
            int32_t forced = g_param[C5VU_P_CAPTURE_SRC];
            cap_src_t want = forced >= 0 ? (cap_src_t)forced
                           : m == C5VU_MODE_LA ? CAP_SRC_LA : mode_is_iq(m) ? CAP_SRC_IQ : CAP_SRC_VIDEO;
            bool restart = g_param[C5VU_P_CAPTURE_RESTART] != 0;
            if (restart) g_param[C5VU_P_CAPTURE_RESTART] = 0;
            if (!capture_running() || capture_source() != want || restart) {
                if (capture_source() != want && want != CAP_SRC_LA) c5ctl_cmd(want == CAP_SRC_IQ ? "S" : "V");
                err = capture_start(packer, want);
                if (err != ESP_OK) ESP_LOGE(TAG, "ERROR capture start: %s", esp_err_to_name(err));
            }
        }
        if (xTaskGetTickCount() - last < pdMS_TO_TICKS(1000)) continue;
        last += pdMS_TO_TICKS(1000);
        uint32_t cap = cap_bytes, usb = link_bytes_sent, busy = s_busy_us, nodes = cap_head, xfers = link_xfers;
        s_rate_hz = cap - last_cap;
        s_usb_rate = usb - last_usb;
        s_busy_permille = (uint16_t)((busy - last_busy) / 1000u);    /* us in 1 s -> permille */
        s_nodes_per_s = (uint16_t)(nodes - last_nodes);
        s_usb_xfers_per_s = xfers - last_xfers;
        last_cap = cap;
        last_usb = usb;
        last_busy = busy;
        last_nodes = nodes;
        last_xfers = xfers;
        c5ctl_tick(s_rate_hz, link_mounted());
        printf("rate %lu Hz  mode %s  usb %lu.%02lu MB/s  host %s  c5 %s  busy %u.%u%%  drop rx %lu usb %lu\n",
               (unsigned long)s_rate_hz, k_mode_name[s_mode],
               (unsigned long)(s_usb_rate / 1000000), (unsigned long)(s_usb_rate / 10000 % 100),
               link_mounted() ? "yes" : "no", c5ctl_on() ? "on" : "off",
               s_busy_permille / 10, s_busy_permille % 10,
               (unsigned long)s_drops_rx, (unsigned long)s_drops_usb);
    }
}
