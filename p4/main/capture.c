/* PARLIO RX clocked by the C5's own 40 MHz TX clock, from one of two pin sets:
 * the 6 bit video DAC bus, or the C5's 8 raw I/Q pads. One infinite transaction
 * over a ring of DMA nodes; each finished node is posted to the consumer as a
 * slot. The consumer detects overrun from the slot count. */
#include "capture.h"
#include "board.h"
#include "c5ctl.h"
#include "params.h"
#include "driver/gpio.h"
#include "driver/parlio_rx.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "cap";

cap_slot_t cap_slots[CAP_SLOTS];
volatile uint32_t cap_head;
volatile uint32_t cap_bytes;

static TaskHandle_t s_consumer;
static parlio_rx_unit_handle_t s_unit;
static parlio_rx_delimiter_handle_t s_delim;
static uint8_t *s_ring;
static cap_src_t s_src;

static const int k_pins[3][8] = {
    [CAP_SRC_VIDEO] = {PIN_BUS_D0, PIN_BUS_D1, PIN_BUS_D2, PIN_BUS_D3, PIN_BUS_D4, PIN_BUS_D5, -1, -1},
    [CAP_SRC_IQ] = {PIN_IQ_0, PIN_IQ_1, PIN_IQ_2, PIN_IQ_3, PIN_IQ_4, PIN_IQ_5, PIN_IQ_6, PIN_IQ_7},
    [CAP_SRC_LA] = {PIN_BUS_CLK, PIN_IQ_0, PIN_IQ_1, PIN_IQ_2, PIN_IQ_3, PIN_IQ_4, PIN_IQ_5, PIN_IQ_6},
};

static bool IRAM_ATTR on_partial(parlio_rx_unit_handle_t unit, const parlio_rx_event_data_t *ev, void *arg)
{
    uint32_t h = cap_head;
    cap_slots[h & (CAP_SLOTS - 1)].data = ev->data;
    cap_slots[h & (CAP_SLOTS - 1)].len = ev->recv_bytes;
    cap_slots[h & (CAP_SLOTS - 1)].t_us = (uint32_t)esp_timer_get_time();
    __atomic_store_n(&cap_head, h + 1, __ATOMIC_RELEASE);
    cap_bytes += ev->recv_bytes;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_consumer, &woken);
    return woken == pdTRUE;
}

static void teardown(void)
{
    if (!s_unit) return;
    parlio_rx_soft_delimiter_start_stop(s_unit, s_delim, false);
    parlio_rx_unit_disable(s_unit);
    parlio_del_rx_delimiter(s_delim);
    parlio_del_rx_unit(s_unit);
    s_unit = NULL;
    s_delim = NULL;
}

cap_src_t capture_source(void)
{
    return s_src;
}

bool capture_running(void)
{
    return s_unit != NULL;
}

void capture_stop(void)
{
    teardown();
}

esp_err_t capture_start(TaskHandle_t consumer, cap_src_t src)
{
    s_consumer = consumer;
    const size_t ring_bytes = CAP_NODE_BYTES * CAP_NODES;
    if (!s_ring) s_ring = heap_caps_aligned_calloc(64, 1, ring_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!s_ring) return ESP_ERR_NO_MEM;
    teardown();

    parlio_rx_unit_config_t cfg = {
        .trans_queue_depth = 2,
        .max_recv_size = ring_bytes,
        .dma_burst_size = 32,
        .data_width = 8,
        .clk_src = PARLIO_CLK_SRC_EXTERNAL,
        .ext_clk_freq_hz = BUS_CLK_HZ,
        .exp_clk_freq_hz = BUS_CLK_HZ,
        .clk_in_gpio_num = PIN_BUS_CLK,
        .clk_out_gpio_num = -1,
        .valid_gpio_num = -1,
        .flags.free_clk = 1,
    };
    for (int i = 0; i < 8; i++) cfg.data_gpio_nums[i] = k_pins[src][i];
    if (src == CAP_SRC_LA) {                    /* the P4's own clock: the bus clock is a data line here */
        cfg.clk_src = PARLIO_CLK_SRC_DEFAULT;
        cfg.ext_clk_freq_hz = 0;
        cfg.exp_clk_freq_hz = C5VU_LA_HZ;
        cfg.clk_in_gpio_num = -1;
        cfg.flags.free_clk = 0;
    }
    esp_err_t err = parlio_new_rx_unit(&cfg, &s_unit);
    if (err != ESP_OK) return err;
    /* Bus pulls belong to c5ctl (low while the C5 is off, none while it boots);
     * the driver's GPIO setup above may have reset them, so hand back. */
    c5ctl_refresh_pulls();

    /* The soft delimiter ends a frame by length. 16 nodes per frame keeps every
     * EOF on a node boundary, so every slot is a whole node. */
    parlio_rx_soft_delimiter_config_t dcfg = {
        /* Default by source (measured 2026-10-24): video changes on the clock's
         * falling edge, so sample rising; the I/Q pads change near rising
         * (1.4% bad samples there, 73 ppm on falling), so sample falling. */
        .sample_edge = (g_param[C5VU_P_SAMPLE_EDGE] < 0 ? src == CAP_SRC_IQ : g_param[C5VU_P_SAMPLE_EDGE])
                       ? PARLIO_SAMPLE_EDGE_NEG : PARLIO_SAMPLE_EDGE_POS,
        .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
        .eof_data_len = CAP_NODE_BYTES * 16,
        .timeout_ticks = 0,
    };
    err = parlio_new_rx_soft_delimiter(&dcfg, &s_delim);
    if (err != ESP_OK) return err;

    parlio_rx_event_callbacks_t cbs = { .on_partial_receive = on_partial };
    err = parlio_rx_unit_register_event_callbacks(s_unit, &cbs, NULL);
    if (err != ESP_OK) return err;
    err = parlio_rx_unit_enable(s_unit, true);
    if (err != ESP_OK) return err;
    err = parlio_rx_soft_delimiter_start_stop(s_unit, s_delim, true);
    if (err != ESP_OK) return err;

    parlio_receive_config_t rcfg = { .delimiter = s_delim, .flags.partial_rx_en = 1 };
    err = parlio_rx_unit_receive(s_unit, s_ring, ring_bytes, &rcfg);
    if (err == ESP_OK) {
        s_src = src;
        ESP_LOGI(TAG, "receiving %s, %u nodes of %u bytes", src == CAP_SRC_IQ ? "I/Q" : "video",
                 (unsigned)CAP_NODES, (unsigned)CAP_NODE_BYTES);
    }
    return err;
}
