/* TinyUSB config for the bridge: device only, high speed port, DWC2 DMA.
 * No built-in classes; the bulk stream is an app class driver in link.c. */
#pragma once
#include "sdkconfig.h"

#define CFG_TUSB_OS                     OPT_OS_FREERTOS
#define CFG_TUSB_OS_INC_PATH            freertos/
#define CFG_TUSB_DEBUG                  0

#define CFG_TUD_ENABLED                 1
#define CFG_TUD_MAX_SPEED               OPT_MODE_HIGH_SPEED
#define CFG_TUD_ENDPOINT0_SIZE          64
#define CFG_TUD_TASK_QUEUE_SZ           64

/* DMA moves the 64 KiB blocks; the stack cleans the cache before each transfer. */
#define CFG_TUD_DWC2_DMA_ENABLE         1
#define CFG_TUD_MEM_DCACHE_ENABLE       1
/* Local patch in dcd_dwc2.c dfifo_alloc: bulk IN TX FIFO 4 packets deep (2 KiB of
 * the HS core's 4 KiB), instead of 2. */
#define CFG_TUD_DWC2_IN_FIFO_PACKETS    4
#define CFG_TUSB_MEM_DCACHE_LINE_SIZE   CONFIG_CACHE_L1_CACHE_LINE_SIZE
#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN              __attribute__((aligned(CONFIG_CACHE_L1_CACHE_LINE_SIZE)))
