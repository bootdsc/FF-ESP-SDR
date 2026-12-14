/* c5-fpv-usb fork: command line from the P4 on the BOOT pad (UART1 RX only).
 * One command per line, results echoed to the USB console (there is no return
 * line to the P4: the P4 and PC see the effect in the I/Q stream).
 *
 *   V            video mode: C5VRX's own control loops run (AFC, gain, sync)
 *   S            SDR mode: control loops paused, tuning and gain are the host's
 *   F <MHz>      tune (SDR mode: any; 2.4 and 5 GHz bands lock)
 *   O <kHz>      fine offset, +-2500
 *   G <index>    gain table index (SDR mode)
 *   W <20|40>    analog bandwidth class
 *   K <key>      any C5VRX console key (output still goes to the C5's USB console)
 *   D <0|1>      DC hold: 1 C5VRX's tables (default, re-applied after every F), 0 radio library codes
 *   L <0..2>     pad bits: 0 coarse (ADC 6-8), 1 fine, 2 ultrafine (ADC 4-6, default)
 */
#include "fork_cmd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "fork_pins.h"
#include "receiver.h"
#include "rf.h"

#define CMD_UART UART_NUM_1

void console_inject(char key);      /* console.c */

static bool s_sdr;
static size_t s_video_index;

void dco_post_gain(uint8_t g);      /* calibration.c: C5VRX's DC hold, tables from 5865 MHz */

/* DC correction. C5VRX holds DC codes from its own tables (measured at 5865 MHz).
 * Measured at 2437 MHz (2026-10-24): its hold, re-applied after the retune,
 * leaves Q about 0.5 steps off zero; the radio library's own codes about 4.
 * So the hold stays on, and every retune re-applies it. */
static bool s_dc_hold = true;
static void dc_hold(bool on)
{
    s_dc_hold = on;
    rf_set_post_gain_hook(on ? dco_post_gain : NULL);
    receiver_set_gain(s_current_gain);      /* releases, re-forces gain, re-runs the hook */
}

static void run(char *line)
{
    char op = line[0];
    long arg = strtol(line + 1, NULL, 10);
    esp_err_t err = ESP_OK;
    switch (op) {
    case 'S':
        if (!s_sdr) {
            s_video_index = rf_channel_index();
            if (!receiver_pause("SDR")) { err = ESP_ERR_INVALID_STATE; break; }
            s_sdr = true;
        }
        break;
    case 'V':
        if (s_sdr) {
            err = rf_tune_any(5865);                /* back to the 5 GHz band */
            if (err == ESP_OK) err = rf_set_channel(s_video_index);
            dc_hold(true);
            receiver_resume();
            s_sdr = false;
        }
        break;
    case 'D':                       /* DC hold: 1 C5VRX tables, 0 radio library codes */
        dc_hold(arg != 0);
        break;
    case 'L':                       /* which ADC bits reach the pads: 0 coarse, 1 fine, 2 ultrafine */
        if (arg < 0 || arg >= RF_LANES) { err = ESP_ERR_INVALID_ARG; break; }
        err = rf_set_lane((unsigned)arg);
        break;
    case 'F':
        if (arg < 1000 || arg > 7000) { err = ESP_ERR_INVALID_ARG; break; }
        err = rf_tune_any((uint16_t)arg);
        if (err == ESP_OK) dc_hold(s_dc_hold);  /* the retune replays vendor rows: re-apply the hold */
        break;
    case 'O':
        rf_set_offset_khz((int)arg);
        break;
    case 'G':
        if (!s_sdr) { err = ESP_ERR_INVALID_STATE; break; }    /* video mode owns the gain */
        receiver_set_gain((uint8_t)arg);
        break;
    case 'K': {                     /* any C5VRX console key, e.g. "K T" for status */
        const char *k = line + 1;
        while (*k == ' ') k++;
        if (!*k) { err = ESP_ERR_INVALID_ARG; break; }
        console_inject(*k);
        break;
    }
    case 'W': {
        rf_filter_t f = rf_filter();
        f.bw20 = arg == 20;
        if (!rf_set_filter(f)) err = ESP_FAIL;
        break;
    }
    default:
        err = ESP_ERR_NOT_SUPPORTED;
    }
    printf("CMD %s %s mode=%s freq=%u\n", line, err == ESP_OK ? "ok" : esp_err_to_name(err),
           s_sdr ? "SDR" : "VIDEO", rf_frequency_mhz());
}

static void cmd_task(void *arg)
{
    (void)arg;
    char line[48];
    size_t n = 0;
    for (;;) {
        uint8_t c;
        if (uart_read_bytes(CMD_UART, &c, 1, portMAX_DELAY) != 1) continue;
        if (c == '\n' || c == '\r') {
            if (n) { line[n] = 0; run(line); n = 0; }
        } else if (n < sizeof(line) - 1 && c >= 0x20 && c < 0x7f) {
            line[n++] = (char)c;
        } else {
            n = 0;          /* noise or overflow: drop the line */
        }
    }
}

void fork_cmd_start(void)
{
    const uart_config_t cfg = {
        .baud_rate = CMD_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(CMD_UART, 256, 0, 0, NULL, 0) != ESP_OK ||
        uart_param_config(CMD_UART, &cfg) != ESP_OK ||
        uart_set_pin(CMD_UART, UART_PIN_NO_CHANGE, CMD_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        printf("CMD line ERROR: UART setup failed\n");
        return;
    }
    xTaskCreate(cmd_task, "fork_cmd", 3072, NULL, 3, NULL);
    printf("CMD line ready on GPIO%d (BOOT pad)\n", CMD_RX_GPIO);
}
