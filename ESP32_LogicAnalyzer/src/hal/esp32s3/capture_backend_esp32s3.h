#pragma once

#include "../capture_backend_bridge.h"
#include "../capture_backend.h"
#include <stddef.h>

struct capture_config_t;

namespace capture_backend_esp32s3 {

struct Result {
    bool done;
    size_t completed_desc_count;
};

bool init(const capture_backend_bridge::Config &cfg);
void set_sample_rate(uint32_t sample_rate_hz);
void start();
void stop();
bool configure(const capture_config_t *cfg, logic_analyzer_state_t *state);
Result capture(size_t samples, uint32_t timeout_ms, bool (*cancelled)());
Result captureTriggered(size_t samples, capture_backend::Trigger trigger, bool (*cancelled)());

} // namespace capture_backend_esp32s3
