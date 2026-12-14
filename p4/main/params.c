#include "params.h"
#include "esp_log.h"

static const char *TAG = "param";

volatile int32_t g_param[C5VU_P_COUNT];

static const int32_t k_default[C5VU_P_COUNT] = {
    [C5VU_P_CMD_ATTACH] = 0,
    [C5VU_P_CMD_OPEN_DRAIN] = 1,
    [C5VU_P_FREE_RUN] = 1,
    [C5VU_P_FREE_RUN_MS] = 3000,
    [C5VU_P_LEASE_MS] = C5VU_LEASE_MS,
    [C5VU_P_NO_CLOCK_KICK_S] = 60,
    [C5VU_P_REPLAY_MS] = 1500,
    [C5VU_P_PULLS_WHEN_OFF] = 1,
    [C5VU_P_CAPTURE_SRC] = -1,
    [C5VU_P_SAMPLE_EDGE] = -1,
    [C5VU_P_C5_FORCE] = -1,
    [C5VU_P_CAPTURE_RESTART] = 0,
    [C5VU_P_PRE_RELEASE_US] = 1000,
};

void params_init(void)
{
    for (int i = 0; i < C5VU_P_COUNT; i++) g_param[i] = k_default[i];
}

bool params_set(uint16_t id, int32_t value)
{
    if (id >= C5VU_P_COUNT) return false;
    g_param[id] = value;
    ESP_LOGI(TAG, "%u = %ld", id, (long)value);
    return true;
}
