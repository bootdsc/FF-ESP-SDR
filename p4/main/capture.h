#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CAP_NODE_BYTES  4032u           /* PARLIO_MAX_ALIGNED_DMA_BUF_SIZE on P4 */
#define CAP_NODES       32u             /* 129024 bytes, 3.2 ms at 40 MB/s */
#define CAP_SLOTS       64u             /* power of two, > CAP_NODES */

typedef enum {
    CAP_SRC_VIDEO = 0,                  /* the 6 bit DAC bus */
    CAP_SRC_IQ = 1,                     /* the C5's raw I/Q pads */
    CAP_SRC_LA = 2,                     /* logic analyzer: clock line + I/Q 0-6 on the P4's 160 MHz clock */
} cap_src_t;

typedef struct {
    const uint8_t *data;
    uint32_t len;
    uint32_t t_us;      /* P4 clock, low 32 bits, when the node finished */
} cap_slot_t;

/* Filled by the PARLIO ISR, read by one consumer task. */
extern cap_slot_t cap_slots[CAP_SLOTS];
extern volatile uint32_t cap_head;
extern volatile uint32_t cap_bytes;     /* running total, for the rate */

/* Starts infinite receive from `src`. `consumer` is notified once per node.
 * Calling it again with another source tears down and restarts. */
esp_err_t capture_start(TaskHandle_t consumer, cap_src_t src);
cap_src_t capture_source(void);
bool capture_running(void);
void capture_stop(void);        /* for the C5 flash relay: those pins carry its serial */
