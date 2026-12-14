#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "proto.h"

/* Runtime parameters, set from the host. RAM only: power-up gives defaults. */
extern volatile int32_t g_param[C5VU_P_COUNT];

void params_init(void);
bool params_set(uint16_t id, int32_t value);
