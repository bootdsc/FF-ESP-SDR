#pragma once
#include <stdbool.h>
#include <stdint.h>

/* C5 power through its reset line: held in reset = off (radio and all).
 * Starts off. On needs a host lease renewed within C5VU_LEASE_MS. */
void c5ctl_init(void);
void c5ctl_set(bool on);            /* host request; also renews the lease */
void c5ctl_renew(void);             /* any host status request */
bool c5ctl_on(void);
void c5ctl_refresh_pulls(void);     /* reapply bus pulls after another driver touched the pins */
uint8_t c5ctl_resets(void);         /* no-clock resets since boot */
/* One command line to the C5 over its BOOT pad. The last of each kind (by first
 * letter) is kept and replayed once the C5 has booted after power-on. */
void c5ctl_cmd(const char *line);

/* Flashing the C5 through the P4: download mode plus a serial relay to its ROM loader. */
#include <stddef.h>
#include "esp_err.h"
esp_err_t c5ctl_flash_mode(bool enter);
bool c5ctl_flashing(void);
int c5ctl_uart_write(const uint8_t *data, size_t n);
int c5ctl_uart_read(uint8_t *data, size_t max);
void c5ctl_uart_baud(uint32_t baud);
uint32_t c5ctl_on_seconds(void);    /* this power cycle, 0 when off */
/* Once a second from main: lease expiry, and a reset kick if the C5 has been on
 * without a bus clock for too long. `bus_hz` is the measured clock rate. */
void c5ctl_tick(uint32_t bus_hz, bool host_mounted);
