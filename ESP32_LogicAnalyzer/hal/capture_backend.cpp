#include "capture_backend.h"

#include "../LogicAnalyzer.h"
#include "capture_backend_bridge.h"
#include "esp_log.h"
#if defined(CONFIG_IDF_TARGET_ESP32S3)
#include "esp32s3/capture_backend_esp32s3.h"
#include "esp32s3/trigger_window.h"
#endif

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#include "esp_soc_compat.h"
#endif

namespace capture_backend {

namespace {
constexpr const char *CAPTURE_BACKEND_TAG = "capture_backend";
}

bool init(const InitConfig &cfg)
{
    capture_backend_bridge::Config hal_cfg = {};
    hal_cfg.gpio_clk_in = cfg.gpio_clk_in;
    hal_cfg.bits = cfg.bits;

    if (!capture_backend_bridge::init(hal_cfg))
        return false;

    capture_backend_bridge::bind_legacy_context(cfg.ctx);

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    logic_analyzer_state_t *state = nullptr;
    const size_t extra = capture_backend_esp32s3::searchSamples * sizeof(uint16_t);
    if (capture_backend_bridge::allocate_dma_state_buffers(&state, cfg.raw_byte_size + extra) != ESP_OK)
        return false;
    capture_backend_bridge::set_logic_state(cfg.ctx, state);
    if (!capture_backend_esp32s3::configure(cfg.parallel, state))
        return false;
    // Keep the search area out of the advertised SUMP capacity.
    state->dma_sample_count = cfg.raw_byte_size / sizeof(uint16_t);
    return true;
#else
    capture_backend_bridge::LegacyOps legacy_ops = {};
    if (cfg.hooks)
    {
        legacy_ops.dma_desc_init = cfg.hooks->allocate_state;
        legacy_ops.i2s_parallel_setup = cfg.hooks->configure_bus;
        legacy_ops.start_dma_capture = cfg.hooks->arm_capture;
    }

    if (cfg.hooks)
        capture_backend_bridge::bind_legacy_ops(cfg.ctx, legacy_ops);

    if (capture_backend_bridge::dma_desc_init(cfg.raw_byte_size) != ESP_OK)
        return false;

    if (cfg.parallel)
        capture_backend_bridge::i2s_parallel_setup(cfg.parallel);
    return true;
#endif
}

void set_sample_rate(uint32_t sample_rate_hz)
{
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    capture_backend_esp32s3::set_sample_rate(sample_rate_hz);
#else
    (void)sample_rate_hz;
#endif
}

Result capture(void *ctx, uint32_t divider, bool (*cancelled)(), Trigger trigger)
{
    logic_analyzer_state_t *state = capture_backend_bridge::get_logic_state(ctx);
    if (!state)
        return Result{false, 0};

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    const auto samples = capture_backend_bridge::get_capture_byte_count(ctx);
    const auto total = samples + (trigger.mask ? capture_backend_esp32s3::searchSamples : 0);
    const uint32_t timeout_ms = 2000 + uint64_t(total) * (divider + 1) / 100000;
    state->dma_done = false;
    state->dma_desc_cur = 0;
    while (!cancelled()) {
        const auto native = capture_backend_esp32s3::capture(total, timeout_ms, cancelled);
        if (!native.done)
            return Result{false, native.completed_desc_count};
        if (!trigger.mask || capture_backend_esp32s3::selectWindow(
                state->dma_buf, state->dma_sample_per_desc, total, samples,
                trigger.delay_samples, trigger.mask, trigger.value)) {
            state->dma_done = true;
            state->dma_desc_cur = native.completed_desc_count;
            return Result{true, native.completed_desc_count};
        }
        delay(1);
    }
    return Result{false, 0};
#else
    if (!capture_backend_bridge::start_dma_capture())
        return Result{false, 0};
    capture_backend_bridge::start();
    yield();
    I2S0.conf.rx_start = 1;
    delay(100);

    // Wait indefinitely for a trigger while descriptors keep arriving.
    const uint32_t stallMs = 1000 + 2ULL * state->dma_val_per_desc * (divider + 1) / 100000;
    size_t completed = state->dma_desc_cur;
    uint32_t lastProgress = millis();
    while (!state->dma_done)
    {
        const size_t current = state->dma_desc_cur;
        if (current != completed)
        {
            completed = current;
            lastProgress = millis();
        }
        if (cancelled() || (millis() - lastProgress >= stallMs && !state->dma_done))
        {
            esp_intr_disable(state->i2s_intr_handle);
            capture_backend_bridge::stop();
            return Result{false, 0};
        }
        delay(1);
    }

    return Result{state->dma_done, state->dma_desc_cur};
#endif
}

} // namespace capture_backend
