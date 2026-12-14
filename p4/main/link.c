/* High speed USB device: one bulk IN endpoint fed with whole 64 KiB blocks by
 * DMA, straight from the pool, no copy. Transfers start only in the TinyUSB task:
 * link_send() defers a kick into it, and each completion starts the next. */
#include <string.h>
#include "link.h"
#include "c5ctl.h"
#include "params.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "usb_desc.h"
#include "tusb.h"
#include "device/usbd_pvt.h"
#include "esp_private/usb_phy.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "link";

volatile uint32_t link_bytes_sent;
volatile uint32_t link_xfers;
volatile uint8_t link_req_mode = 0xFF;

static volatile uint8_t s_min_free = 0xFF;
static volatile uint32_t s_max_gap_us;
static int64_t s_last_done_us;
static bool s_back_to_back;     /* the transfer in flight was queued before the last one ended */

static QueueHandle_t s_free, s_ready;
static uint8_t *s_inflight;
static uint8_t s_rhport, s_ep;
static volatile bool s_open;
static usb_phy_handle_t s_phy;
static c5vu_status_t s_status;

static void start_next(void *arg)
{
    (void)arg;
    uint8_t *b;
    if (s_inflight || !s_open || xQueueReceive(s_ready, &b, 0) != pdTRUE) return;
    s_inflight = b;
    if (!usbd_edpt_xfer(s_rhport, s_ep, b, C5VU_BLOCK_BYTES)) {
        s_inflight = NULL;
        xQueueSend(s_free, &b, 0);
    }
}

static void drain(void)
{
    uint8_t *b;
    if (s_inflight) {
        xQueueSend(s_free, &s_inflight, 0);
        s_inflight = NULL;
    }
    while (xQueueReceive(s_ready, &b, 0) == pdTRUE) xQueueSend(s_free, &b, 0);
}

/* ---- app class driver ---- */

static void drv_init(void) {}
static bool drv_deinit(void) { return true; }

static void drv_reset(uint8_t rhport)
{
    (void)rhport;
    s_open = false;
    drain();
}

static uint16_t drv_open(uint8_t rhport, tusb_desc_interface_t const *itf, uint16_t max_len)
{
    if (itf->bInterfaceClass != TUSB_CLASS_VENDOR_SPECIFIC) return 0;
    uint16_t len = sizeof(tusb_desc_interface_t) + sizeof(tusb_desc_endpoint_t);
    if (max_len < len) return 0;
    tusb_desc_endpoint_t const *ep = (tusb_desc_endpoint_t const *)tu_desc_next(itf);
    if (ep->bDescriptorType != TUSB_DESC_ENDPOINT || !usbd_edpt_open(rhport, ep)) return 0;
    s_rhport = rhport;
    s_ep = ep->bEndpointAddress;
    s_open = true;
    start_next(NULL);
    return len;
}

static bool drv_control(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req)
{
    (void)rhport; (void)stage; (void)req;
    return false;
}

static bool drv_xfer(uint8_t rhport, uint8_t ep, xfer_result_t result, uint32_t n)
{
    (void)rhport; (void)result; (void)n;
    return ep == s_ep;                          /* handled in drv_xfer_isr */
}

/* Completion in the USB interrupt: the next block goes out at once instead of
 * after a hop through the TinyUSB task (about 0.5 ms idle per 64 KiB at -Og,
 * measured 2026-10-24). The interrupt and the TinyUSB task share core 0, and a
 * completion can only fire while a transfer is in flight, so start_next() in the
 * task never races this. */
static bool drv_xfer_isr(uint8_t rhport, uint8_t ep, xfer_result_t result, uint32_t n)
{
    (void)rhport;
    if (ep != s_ep) return false;
    BaseType_t woken = pdFALSE;
    uint8_t *done = s_inflight, *b;
    s_inflight = NULL;
    bool waiting = s_open && xQueueReceiveFromISR(s_ready, &b, &woken) == pdTRUE;
    if (waiting) {
        s_inflight = b;
        if (!usbd_edpt_xfer(s_rhport, s_ep, b, C5VU_BLOCK_BYTES)) {
            s_inflight = NULL;
            xQueueSendFromISR(s_free, &b, &woken);
        }
    }
    int64_t now = esp_timer_get_time();
    if (done) {
        if (result == XFER_RESULT_SUCCESS) link_bytes_sent += n;
        link_xfers++;
        xQueueSendFromISR(s_free, &done, &woken);
    }
    /* Only intervals where data was already waiting measure the link, not the source. */
    if (s_back_to_back && s_last_done_us) {
        uint32_t gap = (uint32_t)(now - s_last_done_us);
        if (gap > s_max_gap_us) s_max_gap_us = gap;
    }
    s_last_done_us = now;
    s_back_to_back = waiting;
    portYIELD_FROM_ISR(woken);
    return true;
}

uint32_t link_free_count(void)
{
    return s_free ? uxQueueMessagesWaiting(s_free) : 0;
}

uint8_t link_take_min_free(void)
{
    uint8_t m = s_min_free;
    s_min_free = 0xFF;
    return m == 0xFF ? (uint8_t)link_free_count() : m;
}

uint32_t link_take_max_gap_us(void)
{
    uint32_t g = s_max_gap_us;
    s_max_gap_us = 0;
    return g;
}

static const usbd_class_driver_t s_driver = {
#if CFG_TUSB_DEBUG >= 2
    .name = "c5vu",
#endif
    .init = drv_init,
    .deinit = drv_deinit,
    .reset = drv_reset,
    .open = drv_open,
    .control_xfer_cb = drv_control,
    .xfer_cb = drv_xfer,
    .xfer_isr = drv_xfer_isr,
    .sof = NULL,
};

usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *count)
{
    *count = 1;
    return &s_driver;
}

/* ---- vendor requests (device recipient) ---- */

static uint8_t s_xbuf[C5VU_CHUNK + 1] __attribute__((aligned(4)));   /* control data, both ways */
static esp_ota_handle_t s_ota;
static const esp_partition_t *s_ota_part;
static uint32_t s_ota_left;

static void reboot_cb(void *arg)
{
    (void)arg;
    esp_restart();
}

/* OUT requests carrying data: act once it has all arrived. */
static bool out_data_done(uint8_t bRequest, uint16_t len)
{
    switch (bRequest) {
    case C5VU_REQ_C5_CMD:
        s_xbuf[len] = 0;
        c5ctl_cmd((const char *)s_xbuf);
        return true;
    case C5VU_REQ_SET_PARAM: {
        uint16_t id;
        int32_t value;
        memcpy(&id, s_xbuf, 2);
        memcpy(&value, s_xbuf + 4, 4);
        return params_set(id, value);
    }
    case C5VU_REQ_OTA_BEGIN: {
        uint32_t size;
        memcpy(&size, s_xbuf, 4);
        s_ota_part = esp_ota_get_next_update_partition(NULL);
        if (!s_ota_part || size > s_ota_part->size) return false;
        if (esp_ota_begin(s_ota_part, OTA_WITH_SEQUENTIAL_WRITES, &s_ota) != ESP_OK) return false;
        s_ota_left = size;
        ESP_LOGI(TAG, "update: %lu bytes into %s", (unsigned long)size, s_ota_part->label);
        return true;
    }
    case C5VU_REQ_OTA_DATA:
        if (!s_ota_part || len > s_ota_left) return false;
        if (esp_ota_write(s_ota, s_xbuf, len) != ESP_OK) return false;
        s_ota_left -= len;
        return true;
    case C5VU_REQ_UART_TX:
        return c5ctl_uart_write(s_xbuf, len) == len;
    default:
        return false;
    }
}

static bool takes_out_data(uint8_t bRequest)
{
    return bRequest == C5VU_REQ_C5_CMD || bRequest == C5VU_REQ_SET_PARAM || bRequest == C5VU_REQ_OTA_BEGIN ||
           bRequest == C5VU_REQ_OTA_DATA || bRequest == C5VU_REQ_UART_TX;
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req)
{
    if (req->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR) return false;
    if (takes_out_data(req->bRequest)) {
        if (stage == CONTROL_STAGE_SETUP) {
            if (req->wLength == 0 || req->wLength > C5VU_CHUNK) return false;
            return tud_control_xfer(rhport, req, s_xbuf, req->wLength);
        }
        if (stage == CONTROL_STAGE_DATA) return out_data_done(req->bRequest, req->wLength);
        return true;
    }
    if (stage != CONTROL_STAGE_SETUP) return true;
    switch (req->bRequest) {
    case C5VU_REQ_GET_PARAM: {
        if (req->wValue >= C5VU_P_COUNT) return false;
        int32_t v = g_param[req->wValue];
        memcpy(s_xbuf, &v, 4);
        return tud_control_xfer(rhport, req, s_xbuf, 4);
    }
    case C5VU_REQ_OTA_END: {
        if (!s_ota_part || s_ota_left || esp_ota_end(s_ota) != ESP_OK ||
            esp_ota_set_boot_partition(s_ota_part) != ESP_OK) {
            s_ota_part = NULL;
            return false;
        }
        ESP_LOGI(TAG, "update: done, rebooting into %s", s_ota_part->label);
        s_ota_part = NULL;
        static esp_timer_handle_t t;
        const esp_timer_create_args_t a = { .callback = reboot_cb, .name = "reboot" };
        if (!t) esp_timer_create(&a, &t);
        esp_timer_start_once(t, 300000);
        return tud_control_status(rhport, req);
    }
    case C5VU_REQ_C5_FLASH:
        if (c5ctl_flash_mode(req->wValue != 0) != ESP_OK) return false;
        return tud_control_status(rhport, req);
    case C5VU_REQ_UART_RX: {
        uint16_t want = req->wLength > C5VU_CHUNK ? C5VU_CHUNK : req->wLength;
        int n = c5ctl_uart_read(s_xbuf, want);
        return tud_control_xfer(rhport, req, s_xbuf, n > 0 ? (uint16_t)n : 0);
    }
    case C5VU_REQ_UART_BAUD:
        c5ctl_uart_baud((uint32_t)req->wValue * 100u);
        return tud_control_status(rhport, req);
    case C5VU_REQ_MS_OS_20:
        if (req->wIndex != 7) return false;
        return tud_control_xfer(rhport, req, (void *)usb_ms_os_20, sizeof(usb_ms_os_20));
    case C5VU_REQ_SET_MODE:
        if (req->wValue >= C5VU_MODE_COUNT) return false;
        link_req_mode = (uint8_t)req->wValue;
        return tud_control_status(rhport, req);
    case C5VU_REQ_SET_POWER:
        c5ctl_set(req->wValue != 0);
        return tud_control_status(rhport, req);
    case C5VU_REQ_GET_STATUS:
        c5ctl_renew();
        link_fill_status(&s_status);
        return tud_control_xfer(rhport, req, &s_status, sizeof(s_status));
    default:
        return false;
    }
}

/* ---- public ---- */

bool link_mounted(void)
{
    return s_open && tud_mounted();
}

uint8_t *link_take(TickType_t wait)
{
    uint8_t *b;
    if (xQueueReceive(s_free, &b, wait) != pdTRUE) {
        s_min_free = 0;
        return NULL;
    }
    uint8_t left = (uint8_t)uxQueueMessagesWaiting(s_free);
    if (left < s_min_free) s_min_free = left;
    return b;
}

void link_send(uint8_t *blk)
{
    if (!s_open) {
        xQueueSend(s_free, &blk, 0);
        return;
    }
    xQueueSend(s_ready, &blk, 0);
    usbd_defer_func(start_next, NULL, false);
}

static void usb_task(void *arg)
{
    (void)arg;
    for (;;) tud_task();
}

esp_err_t link_start(void)
{
    s_free = xQueueCreate(LINK_BLOCKS, sizeof(uint8_t *));
    s_ready = xQueueCreate(LINK_BLOCKS, sizeof(uint8_t *));
    if (!s_free || !s_ready) return ESP_ERR_NO_MEM;
    for (int i = 0; i < LINK_BLOCKS; i++) {
        uint8_t *b = heap_caps_aligned_alloc(64, C5VU_BLOCK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (!b) b = heap_caps_aligned_alloc(64, C5VU_BLOCK_BYTES, MALLOC_CAP_SPIRAM);
        if (!b) return ESP_ERR_NO_MEM;
        xQueueSend(s_free, &b, 0);
    }

    usb_phy_config_t phy = {
        .controller = USB_PHY_CTRL_OTG,
        .target = USB_PHY_TARGET_UTMI,
        .otg_mode = USB_OTG_MODE_DEVICE,
        .otg_speed = USB_PHY_SPEED_HIGH,
    };
    esp_err_t err = usb_new_phy(&phy, &s_phy);
    if (err != ESP_OK) return err;

    const tusb_rhport_init_t init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_HIGH };
    if (!tusb_rhport_init(1, &init)) return ESP_FAIL;   /* P4: port 0 FS, port 1 HS */
    if (xTaskCreatePinnedToCore(usb_task, "usb", 4096, NULL, 6, NULL, 0) != pdPASS) return ESP_ERR_NO_MEM;
    ESP_LOGI(TAG, "high speed device up");
    return ESP_OK;
}
