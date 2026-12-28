#pragma once

#include "esp_err.h"
#include <stddef.h>

struct capture_config_t;

namespace capture_backend {

struct Hooks {
    esp_err_t (*allocate_state)(void *ctx, int raw_byte_size);
    void (*configure_bus)(void *ctx, const capture_config_t *cfg);
    bool (*arm_capture)(void *ctx);
};

struct InitConfig {
    void *ctx;
    int gpio_clk_in;
    int bits;
    const capture_config_t *parallel;
    int raw_byte_size;
    const Hooks *hooks;
};

struct Result {
    bool done;
    size_t completed_desc_count;
};

bool init(const InitConfig &cfg);
void set_sample_rate(uint32_t sample_rate_hz);
struct Trigger {
    uint16_t mask;
    uint16_t value;
    uint32_t delay_samples;
};

Result capture(void *ctx, uint32_t divider, bool (*cancelled)(), Trigger trigger);

} // namespace capture_backend
