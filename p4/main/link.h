#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "proto.h"

/* 3 x 64 KiB internal (DMA-capable) next to the 126 KiB capture ring; 4 left
 * no room for the ring (measured 2026-10-24). ~6.5 ms of USB stall at 30 MB/s. */
#define LINK_BLOCKS 3

esp_err_t link_start(void);
bool link_mounted(void);

/* A free 64 KiB block, or NULL after `wait` ticks. */
uint8_t *link_take(TickType_t wait);
/* Queue a filled block for sending. Returns it to the pool when not connected. */
void link_send(uint8_t *blk);

extern volatile uint32_t link_bytes_sent;
extern volatile uint32_t link_xfers;        /* completed bulk transfers, running total */
uint32_t link_free_count(void);             /* USB blocks free now */
uint8_t link_take_min_free(void);           /* lowest free count since the last call */
uint32_t link_take_max_gap_us(void);        /* longest back-to-back transfer interval since the last call */
extern volatile uint8_t link_req_mode;      /* written by the PC's SET_MODE request */
void link_fill_status(c5vu_status_t *st);   /* provided by main.c */
