/* C5 on/off, its command line, and flashing it.
 *
 * Power: the P4 pin is open drain onto the C5's EN pad, which has its own
 * pull-up: low holds the C5 in reset, released lets it boot. The C5 is on only
 * while the host renews its lease, and a C5 that stops clocking is reset.
 * The boards share 5V, so powered through the C5's own USB the P4 sees no host
 * and leaves the C5 free.
 *
 * Flashing: the P4 holds BOOT low through the command line while EN is
 * released (ROM download mode), then relays the ROM loader's UART0 (C5 D6 TX,
 * D7 RX, the P4's video bus pins 4 and 5) to the host. Capture is stopped
 * meanwhile, since those pins carry video otherwise.
 *
 * Timings and policies come from params (host settable). */
#include "c5ctl.h"
#include "board.h"
#include "capture.h"
#include "params.h"
#include "proto.h"
#include <string.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static const char *TAG = "c5";

#define C5_CMD_UART       UART_NUM_1
#define C5_ROM_UART       UART_NUM_2
#define PIN_ROM_TX        PIN_BUS_D3        /* to C5 D7, U0RXD */
#define PIN_ROM_RX        PIN_BUS_D2        /* from C5 D6, U0TXD */

static volatile bool s_on;
static volatile int64_t s_lease_us;
static int s_no_clock_s;
static int64_t s_on_since_us;
static volatile uint8_t s_resets;
static bool s_clocked;
static int64_t s_replay_at_us;
static volatile bool s_flashing;

/* Last command of each kind, replayed in this order once the C5 has booted:
 * mode (S/V), bandwidth, frequency, offset, gain. */
static const char k_kinds[] = "MWFOG";
static char s_last[5][48];

static bool s_cmd_attached;
static void cmd_line(bool attach);

static const int k_bus[] = {PIN_BUS_CLK, PIN_BUS_D0, PIN_BUS_D1, PIN_BUS_D2, PIN_BUS_D3, PIN_BUS_D4, PIN_BUS_D5,
                            PIN_IQ_0, PIN_IQ_1, PIN_IQ_2, PIN_IQ_3, PIN_IQ_4, PIN_IQ_5, PIN_IQ_6, PIN_IQ_7};

/* A C5 in reset floats every pad, so the P4 holds the bus low meanwhile (no noise
 * clocking the capture). The pulls come off before reset is released: the clock
 * lands on the C5's MTMS strapping pad and the I/Q lines on MTDI, D2 and D3,
 * all strapping pins, latched as it leaves reset. */
static void bus_pulls(bool hold_low)
{
    bool low = hold_low && g_param[C5VU_P_PULLS_WHEN_OFF];
    for (size_t i = 0; i < sizeof(k_bus) / sizeof(k_bus[0]); i++)
        gpio_set_pull_mode(k_bus[i], low ? GPIO_PULLDOWN_ONLY : GPIO_FLOATING);
}

static void en(bool released)
{
    gpio_set_level(PIN_C5_RST, released ? 1 : 0);
}

static void drive(bool on)
{
    if (s_cmd_attached) cmd_line(false);     /* released before every boot: BOOT must read high */
    if (on) {
        bus_pulls(false);
        esp_rom_delay_us((uint32_t)g_param[C5VU_P_PRE_RELEASE_US]);
        en(true);
        if (!s_on) s_on_since_us = esp_timer_get_time();
    } else {
        en(false);
        bus_pulls(true);
    }
    s_on = on;
    s_no_clock_s = 0;
    s_clocked = false;
    s_replay_at_us = 0;
}

/* The command line ends on the C5 BOOT pad, which the BOOT button grounds and
 * the C5 board pulls up. Open drain by default: it only ever pulls low, the
 * C5's pull-up makes the high. Attached only once the C5 is clocking (strap
 * already latched; param CMD_ATTACH) and released whenever the C5 goes off. */
static void cmd_line(bool attach)
{
    if (attach && g_param[C5VU_P_CMD_ATTACH] != 2) {
        uart_set_pin(C5_CMD_UART, PIN_C5_CMD_TX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        if (g_param[C5VU_P_CMD_OPEN_DRAIN]) gpio_set_direction(PIN_C5_CMD_TX, GPIO_MODE_OUTPUT_OD);
        gpio_set_pull_mode(PIN_C5_CMD_TX, GPIO_FLOATING);
        s_cmd_attached = true;
    } else {
        gpio_reset_pin(PIN_C5_CMD_TX);
        gpio_set_direction(PIN_C5_CMD_TX, GPIO_MODE_INPUT);
        gpio_set_pull_mode(PIN_C5_CMD_TX, GPIO_FLOATING);
        s_cmd_attached = false;
    }
}

static void send_line(const char *line)
{
    if (!s_cmd_attached) return;
    uart_write_bytes(C5_CMD_UART, line, strlen(line));
    uart_write_bytes(C5_CMD_UART, "\n", 1);
}

void c5ctl_cmd(const char *line)
{
    char kind = line[0] == 'S' || line[0] == 'V' ? 'M' : line[0];
    const char *slot = strchr(k_kinds, kind);
    if (slot && kind) strlcpy(s_last[slot - k_kinds], line, sizeof(s_last[0]));
    if (s_on) send_line(line);
}

void c5ctl_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_C5_RST,
        .mode = GPIO_MODE_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_DISABLE,      /* the C5 board has its own */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    en(false);
    gpio_config(&io);

    const uart_config_t ucfg = {
        .baud_rate = C5_CMD_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(C5_CMD_UART, 256, 256, 0, NULL, 0) != ESP_OK ||
        uart_param_config(C5_CMD_UART, &ucfg) != ESP_OK)
        ESP_LOGE(TAG, "ERROR command line UART setup failed");
    drive(false);
    ESP_LOGI(TAG, "held off");
}

void c5ctl_renew(void)
{
    s_lease_us = esp_timer_get_time();
}

void c5ctl_set(bool on)
{
    c5ctl_renew();
    if (s_flashing) return;
    if (on != s_on) {
        drive(on);
        ESP_LOGI(TAG, "%s by host", on ? "on" : "off");
    }
}

bool c5ctl_on(void)
{
    return s_on;
}

void c5ctl_refresh_pulls(void)
{
    bus_pulls(!s_on);
}

uint8_t c5ctl_resets(void)
{
    return s_resets;
}

uint32_t c5ctl_on_seconds(void)
{
    return s_on ? (uint32_t)((esp_timer_get_time() - s_on_since_us) / 1000000) : 0;
}

/* ---- flashing the C5 through the P4 ---- */

bool c5ctl_flashing(void)
{
    return s_flashing;
}

esp_err_t c5ctl_flash_mode(bool enter)
{
    if (enter == s_flashing) return ESP_OK;
    if (enter) {
        capture_stop();
        drive(false);                           /* EN low, command line released */
        bus_pulls(false);
        gpio_reset_pin(PIN_C5_CMD_TX);          /* BOOT low: open drain, driven 0 */
        gpio_set_direction(PIN_C5_CMD_TX, GPIO_MODE_OUTPUT_OD);
        gpio_set_level(PIN_C5_CMD_TX, 0);
        esp_rom_delay_us(20000);
        en(true);                               /* leaves reset with BOOT low: ROM download mode */
        esp_rom_delay_us(100000);
        gpio_set_direction(PIN_C5_CMD_TX, GPIO_MODE_INPUT);    /* BOOT released */
        const uart_config_t cfg = {
            .baud_rate = 115200,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };
        esp_err_t err = uart_driver_install(C5_ROM_UART, 8192, 8192, 0, NULL, 0);
        if (err == ESP_OK) err = uart_param_config(C5_ROM_UART, &cfg);
        if (err == ESP_OK) err = uart_set_pin(C5_ROM_UART, PIN_ROM_TX, PIN_ROM_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ERROR C5 flash relay: %s", esp_err_to_name(err));
            uart_driver_delete(C5_ROM_UART);
            en(false);
            return err;
        }
        s_on = true;
        s_flashing = true;
        ESP_LOGI(TAG, "C5 in download mode, relay on");
    } else {
        uart_driver_delete(C5_ROM_UART);
        gpio_reset_pin(PIN_ROM_TX);             /* back to capture inputs before the app boots */
        gpio_set_direction(PIN_ROM_TX, GPIO_MODE_INPUT);
        gpio_reset_pin(PIN_ROM_RX);
        gpio_set_direction(PIN_ROM_RX, GPIO_MODE_INPUT);
        s_flashing = false;
        drive(false);                           /* off; the host powers it again when it wants */
        ESP_LOGI(TAG, "relay off, C5 held off");
    }
    return ESP_OK;
}

int c5ctl_uart_write(const uint8_t *data, size_t n)
{
    return s_flashing ? uart_write_bytes(C5_ROM_UART, data, n) : -1;
}

int c5ctl_uart_read(uint8_t *data, size_t max)
{
    return s_flashing ? uart_read_bytes(C5_ROM_UART, data, max, 0) : 0;
}

void c5ctl_uart_baud(uint32_t baud)
{
    if (s_flashing) uart_set_baudrate(C5_ROM_UART, baud);
}

/* ---- once a second ---- */

void c5ctl_tick(uint32_t bus_hz, bool host_mounted)
{
    if (s_flashing) return;
    /* Powered through the C5's own USB there is no host on the P4's port:
     * leave the C5 free so it can run and be flashed directly. The first host
     * to appear takes control, and the C5 goes off until asked. */
    static bool ever_mounted, free_run;
    if (host_mounted && !ever_mounted) {
        ever_mounted = true;
        if (free_run) {
            free_run = false;
            drive(false);
            ESP_LOGI(TAG, "host present: C5 under host control (off until asked)");
        }
    }
    if (!ever_mounted && g_param[C5VU_P_FREE_RUN] &&
        esp_timer_get_time() > (int64_t)g_param[C5VU_P_FREE_RUN_MS] * 1000) {
        if (!free_run) {
            free_run = true;
            drive(true);
            ESP_LOGI(TAG, "no host since power-up: C5 left free (powered through its own USB)");
        }
        return;
    }

    int32_t force = g_param[C5VU_P_C5_FORCE];
    if (force == 0 && s_on) drive(false);
    if (force == 1 && !s_on) drive(true);
    if (!s_on) return;
    if (force != 1 && (!host_mounted ||
        esp_timer_get_time() - s_lease_us > (int64_t)g_param[C5VU_P_LEASE_MS] * 1000)) {
        drive(false);
        ESP_LOGW(TAG, "off: %s", host_mounted ? "host lease expired" : "host gone");
        return;
    }
    /* The bus clock starts just before the C5 opens its command line: attach
     * the line now (strap latched) and replay the host's settings shortly after. */
    if (bus_hz && !s_clocked) {
        s_clocked = true;
        if (g_param[C5VU_P_CMD_ATTACH] == 0) cmd_line(true);
        s_replay_at_us = esp_timer_get_time() + (int64_t)g_param[C5VU_P_REPLAY_MS] * 1000;
    }
    if (host_mounted && g_param[C5VU_P_CMD_ATTACH] == 1 && !s_cmd_attached) cmd_line(true);
    if (s_replay_at_us && esp_timer_get_time() >= s_replay_at_us) {
        s_replay_at_us = 0;
        for (size_t k = 0; k < sizeof(s_last) / sizeof(s_last[0]); k++)
            if (s_last[k][0]) send_line(s_last[k]);
        ESP_LOGI(TAG, "settings replayed");
    }
    s_no_clock_s = bus_hz ? 0 : s_no_clock_s + 1;
    int32_t kick = g_param[C5VU_P_NO_CLOCK_KICK_S];
    if (kick > 0 && s_no_clock_s >= kick) {
        ESP_LOGW(TAG, "no bus clock for %ld s: reset", (long)kick);
        if (s_resets < 255) s_resets++;
        drive(false);
        esp_rom_delay_us(20000);
        drive(true);
    }
}
