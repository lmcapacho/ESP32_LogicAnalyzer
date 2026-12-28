#include "capture_backend_esp32s3.h"

#if defined(CONFIG_IDF_TARGET_ESP32S3)
#include "trigger_window.h"
#include "../../LogicAnalyzer.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/periph_ctrl.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "hal/dma_types.h"
#include "soc/gdma_periph.h"
#include "soc/gdma_struct.h"
#include "soc/gpio_sig_map.h"
#include "soc/lcd_cam_struct.h"
#include "soc/periph_defs.h"
#include "../esp_soc_compat.h"

namespace capture_backend_esp32s3 {

namespace {
constexpr const char *S3_HAL_TAG = "capture_backend_s3";
constexpr size_t kS3DmaChunkBytes = 4000;
constexpr int kConstOneInput = 0x38;
constexpr int kConstZeroInput = 0x3C;

typedef struct dma_descriptor_align8_s dmadesc_t;
struct dma_descriptor_align8_s {
    struct {
        uint32_t size : 12;
        uint32_t length : 12;
        uint32_t reversed24_27 : 4;
        uint32_t err_eof : 1;
        uint32_t reserved29 : 1;
        uint32_t suc_eof : 1;
        uint32_t owner : 1;
    } dw0;
    void *buffer;
    dmadesc_t *next;
    uint32_t free;
};
static_assert(sizeof(dmadesc_t) == 16, "ESP32-S3 DMA descriptor must be 16 bytes");

capture_backend_bridge::Config s_cfg = {};
bool s_cfg_valid = false;
size_t active_desc = 0;
uint32_t s_sample_rate_hz = 1000000;
bool s_pclk_output_ready = false;

struct S3BackendState {
    dmadesc_t *dma_desc = nullptr;
    capture_dma_elem_t **frame_buf = nullptr;
    size_t dma_desc_count = 0;
    size_t raw_byte_size = 0;
    int dma_num = -1;
    bool dma_ready = false;
    volatile bool capture_done = false;
    size_t completed_desc_count = 0;
    volatile uint32_t eof_count = 0;
    volatile uintptr_t last_eof_desc = 0;
    uint32_t last_first_word = 0;
};

S3BackendState s_s3 = {};

inline void cam_reset_and_fifo()
{
    LCD_CAM.cam_ctrl1.cam_reset = 1;
    LCD_CAM.cam_ctrl1.cam_reset = 0;
    LCD_CAM.cam_ctrl1.cam_afifo_reset = 1;
    LCD_CAM.cam_ctrl1.cam_afifo_reset = 0;
}

bool configure_pclk_output(int gpio)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_1_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = s_sample_rate_hz,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&timer) != ESP_OK)
        return false;

    ledc_channel_config_t channel = {
        .gpio_num = gpio,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 1,
        .hpoint = 0,
    };
    return ledc_channel_config(&channel) == ESP_OK;
}

inline void route_cam_control_idle()
{
    esp_rom_gpio_connect_in_signal(kConstZeroInput, CAM_V_SYNC_IDX, false);
    esp_rom_gpio_connect_in_signal(kConstOneInput, CAM_H_SYNC_IDX, false);
    esp_rom_gpio_connect_in_signal(kConstOneInput, CAM_H_ENABLE_IDX, false);
}

inline void route_cam_control_start()
{
    esp_rom_gpio_connect_in_signal(kConstOneInput, CAM_V_SYNC_IDX, false);
    esp_rom_gpio_connect_in_signal(kConstOneInput, CAM_H_SYNC_IDX, false);
    esp_rom_gpio_connect_in_signal(kConstOneInput, CAM_H_ENABLE_IDX, false);
}

size_t calc_dma_desc_count(size_t raw_byte_size)
{
    return (raw_byte_size + kS3DmaChunkBytes - 1) / kS3DmaChunkBytes;
}

size_t calc_dma_chunk_size(size_t raw_byte_size, size_t index, size_t desc_count)
{
    return index + 1 == desc_count ? raw_byte_size - index * kS3DmaChunkBytes : kS3DmaChunkBytes;
}

void free_frame_storage()
{
    if (s_s3.dma_desc) {
        heap_caps_free(s_s3.dma_desc);
        s_s3.dma_desc = nullptr;
    }
    s_s3.dma_desc_count = 0;
    s_s3.raw_byte_size = 0;
}

esp_err_t ensure_frame_storage(size_t raw_byte_size)
{
    if (raw_byte_size == 0)
        return ESP_ERR_INVALID_ARG;

    const size_t desc_count = calc_dma_desc_count(raw_byte_size);
    if (s_s3.dma_desc &&
        s_s3.dma_desc_count == desc_count && s_s3.raw_byte_size == raw_byte_size)
        return ESP_OK;

    free_frame_storage();

    s_s3.dma_desc_count = desc_count;
    s_s3.raw_byte_size = raw_byte_size;
    s_s3.dma_desc = static_cast<dmadesc_t *>(heap_caps_calloc(desc_count, sizeof(dmadesc_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    return s_s3.dma_desc ? ESP_OK : ESP_ERR_NO_MEM;
}

void configure_dma_descriptors(size_t bytes)
{
    active_desc = calc_dma_desc_count(bytes);
    for (size_t i = 0; i < active_desc; ++i) {
        auto &desc = s_s3.dma_desc[i];
        desc.dw0 = {};
        desc.dw0.size = calc_dma_chunk_size(bytes, i, active_desc);
        desc.dw0.owner = 1;
        desc.buffer = s_s3.frame_buf[i];
        desc.next = i + 1 < active_desc ? &s_s3.dma_desc[i + 1] : nullptr;
    }
}

void gpio_setup_in_s3(int gpio, int sig)
{
    if (gpio < 0)
        return;
    esp_rom_gpio_pad_select_gpio(gpio);
    gpio_set_direction((gpio_num_t)gpio, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)gpio, GPIO_FLOATING);
    esp_rom_gpio_connect_in_signal(gpio, sig, false);
}

bool dma_init_channel()
{
    periph_module_enable(PERIPH_GDMA_MODULE);

    if (s_s3.dma_num >= 0)
        return true;

    for (int x = SOC_GDMA_PAIRS_PER_GROUP - 1; x >= 0; --x) {
        if (GDMA.channel[x].in.link.addr == 0) {
            s_s3.dma_num = x;
            break;
        }
    }
    if (s_s3.dma_num < 0)
        return false;

    GDMA.channel[s_s3.dma_num].in.int_clr.val = ~0U;
    GDMA.channel[s_s3.dma_num].in.int_ena.val = 0;
    GDMA.channel[s_s3.dma_num].in.conf0.val = 0;
    GDMA.channel[s_s3.dma_num].in.conf1.val = 0;
    GDMA.channel[s_s3.dma_num].in.conf0.in_rst = 1;
    GDMA.channel[s_s3.dma_num].in.conf0.in_rst = 0;
    GDMA.channel[s_s3.dma_num].in.conf0.indscr_burst_en = 1;
    GDMA.channel[s_s3.dma_num].in.conf0.in_data_burst_en = 1;
    GDMA.channel[s_s3.dma_num].in.conf1.in_check_owner = 0;
    GDMA.channel[s_s3.dma_num].in.peri_sel.sel = 5;
    return true;
}

} // namespace

static void configure_camera(const capture_config_t *cfg)
{
    if (!cfg)
        return;

    periph_module_enable(PERIPH_LCD_CAM_MODULE);
    LCD_CAM.cam_ctrl.val = 0;
    LCD_CAM.cam_ctrl1.val = 0;
    LCD_CAM.cam_rgb_yuv.val = 0;
    LCD_CAM.lc_dma_int_ena.val = 0;
    LCD_CAM.lc_dma_int_clr.val = 0xFFFFFFFF;

    cam_reset_and_fifo();

    LCD_CAM.cam_ctrl.cam_clk_sel = 3;
    LCD_CAM.cam_ctrl.cam_clkm_div_num = 4;
    LCD_CAM.cam_ctrl.cam_clkm_div_a = 0;
    LCD_CAM.cam_ctrl.cam_clkm_div_b = 0;
    LCD_CAM.cam_ctrl.cam_stop_en = 0;
    LCD_CAM.cam_ctrl.cam_vs_eof_en = 1;
    LCD_CAM.cam_ctrl.cam_update = 1;

    LCD_CAM.cam_ctrl1.cam_clk_inv = 0;
    LCD_CAM.cam_ctrl1.cam_2byte_en = 1;
    LCD_CAM.cam_ctrl1.cam_de_inv = 0;
    LCD_CAM.cam_ctrl1.cam_hsync_inv = 0;
    LCD_CAM.cam_ctrl1.cam_vsync_inv = 0;
    LCD_CAM.cam_ctrl1.cam_vh_de_mode_en = 0;
    LCD_CAM.cam_ctrl1.cam_start = 0;
    LCD_CAM.cam_ctrl1.cam_rec_data_bytelen = 0;

    for (int i = 0; i < 16; ++i)
        gpio_setup_in_s3(cfg->gpio_bus[i], CAM_DATA_IN0_IDX + i);
    s_pclk_output_ready = configure_pclk_output(cfg->gpio_clk_out);
    // Feed LEDC back to CAM_PCLK through the same pad. Route LEDC after setting direction.
    gpio_set_direction((gpio_num_t)cfg->gpio_clk_out, GPIO_MODE_INPUT_OUTPUT);
    esp_rom_gpio_connect_out_signal(cfg->gpio_clk_out, LEDC_LS_SIG_OUT0_IDX, false, false);
    esp_rom_gpio_connect_in_signal(cfg->gpio_clk_out, CAM_PCLK_IDX, false);

    route_cam_control_idle();
    s_s3.dma_ready = s_pclk_output_ready && dma_init_channel();
}

static void start_dma_capture_s3(size_t capture_bytes, bool circular = false)
{
    s_s3.eof_count = 0;
    s_s3.last_eof_desc = 0;
    s_s3.last_first_word = 0;
    s_s3.capture_done = false;
    s_s3.completed_desc_count = 0;

    // Use whole DMA blocks for repeated EOFs. SUMP only sends the requested samples.
    const size_t block_bytes = capture_bytes <= 65536 ? capture_bytes : kS3DmaChunkBytes;
    const size_t dma_bytes = capture_bytes <= 65536 ? capture_bytes :
        calc_dma_desc_count(capture_bytes) * kS3DmaChunkBytes;
    configure_dma_descriptors(dma_bytes);
    if (circular)
        s_s3.dma_desc[active_desc - 1].next = s_s3.dma_desc;
    cam_reset_and_fifo();

    auto &in = GDMA.channel[s_s3.dma_num].in;
    in.int_clr.val = ~0U;
    in.int_ena.val = 0;
    in.conf0.in_rst = 1;
    in.conf0.in_rst = 0;
    in.conf1.in_check_owner = circular;
    in.peri_sel.sel = 5;

    LCD_CAM.cam_ctrl.cam_vs_eof_en = 0;
    LCD_CAM.cam_ctrl1.cam_rec_data_bytelen = block_bytes - 1;
    LCD_CAM.cam_ctrl.cam_update = 1;

    in.link.addr = (reinterpret_cast<uint32_t>(&s_s3.dma_desc[0])) & 0xFFFFF;
    in.link.stop = 0;
    in.link.start = 1;

    LCD_CAM.cam_ctrl1.cam_start = 1;
    delayMicroseconds(10);
    route_cam_control_start();
}

bool init(const capture_backend_bridge::Config &cfg)
{
    s_cfg = cfg;
    s_cfg_valid = true;
    return true;
}

void set_sample_rate(uint32_t sample_rate_hz)
{
    if (sample_rate_hz == 0)
        return;
    s_sample_rate_hz = sample_rate_hz;
    if (ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, s_sample_rate_hz) != ESP_OK)
        s_sample_rate_hz = 0;
}

void start() {}

void stop()
{
    LCD_CAM.cam_ctrl1.cam_start = 0;
    route_cam_control_idle();
    if (s_s3.dma_num >= 0) {
        auto &in = GDMA.channel[s_s3.dma_num].in;
        in.link.stop = 1;
        in.link.start = 0;
        in.link.addr = 0;
        in.int_ena.in_suc_eof = 0;
        in.int_clr.in_suc_eof = 1;
        in.int_ena.in_dscr_empty = 0;
        in.int_clr.in_dscr_empty = 1;
    }
}

bool configure(const capture_config_t *cfg, logic_analyzer_state_t *state)
{
    if (!cfg || !s_cfg_valid || !state || state->dma_buf_width != kS3DmaChunkBytes ||
        state->dma_sample_count * sizeof(uint16_t) != state->dma_desc_count * kS3DmaChunkBytes)
        return false;
    if (ensure_frame_storage(state->dma_sample_count * sizeof(uint16_t)) != ESP_OK)
        return false;

    s_s3.frame_buf = state->dma_buf;
    configure_camera(cfg);
    return s_s3.dma_ready;
}

Result capture(size_t samples, uint32_t timeout_ms, bool (*cancelled)())
{
    const size_t capture_bytes = samples * sizeof(uint16_t);
    if (!s_s3.dma_ready || !s_sample_rate_hz || !capture_bytes ||
        capture_bytes > s_s3.raw_byte_size || capture_bytes % 4)
        return Result{false, 0};

    start_dma_capture_s3(capture_bytes);
    auto &in = GDMA.channel[s_s3.dma_num].in;
    const unsigned long start_ms = millis();
    const volatile auto &last = s_s3.dma_desc[active_desc - 1];
    while ((last.dw0.owner || !in.int_raw.in_suc_eof) &&
           !in.int_raw.in_dscr_err && millis() - start_ms < timeout_ms) {
        if (cancelled()) {
            stop();
            return Result{false, 0};
        }
        delay(1);
    }

    const bool descriptor_error = in.int_raw.in_dscr_err;
    s_s3.eof_count = in.int_raw.in_suc_eof;
    s_s3.last_eof_desc = in.suc_eof_des_addr;
    stop();
    size_t received = 0;
    for (size_t i = 0; i < active_desc; ++i) {
        const volatile auto &d = s_s3.dma_desc[i];
        if (d.dw0.owner || d.dw0.length != d.dw0.size || d.dw0.err_eof)
            break;
        received += d.dw0.length;
        ++s_s3.completed_desc_count;
    }
    s_s3.capture_done = !descriptor_error && s_s3.completed_desc_count == active_desc &&
                        received >= capture_bytes && s_s3.eof_count;
    if (s_s3.capture_done)
        memcpy(&s_s3.last_first_word, s_s3.frame_buf[0], sizeof(uint32_t));
    else
        ESP_LOGW(S3_HAL_TAG, "Incomplete DMA capture: %u/%u bytes", received, capture_bytes);
    return Result{ s_s3.capture_done, s_s3.completed_desc_count };
}

Result captureTriggered(size_t samples, capture_backend::Trigger trigger, bool (*cancelled)())
{
    constexpr size_t width = kS3DmaChunkBytes / sizeof(uint16_t);
    const size_t capacity = s_s3.raw_byte_size / sizeof(uint16_t);
    if (!s_s3.dma_ready || !s_sample_rate_hz || !samples || samples % 2 ||
        samples + width > capacity || cancelled())
        return {false, 0};

    TriggerWindow window(samples, trigger.delay_samples, trigger.mask, trigger.value);
    const uint32_t stallMs = 1000 + 2000 * width / s_sample_rate_hz;
    auto &in = GDMA.channel[s_s3.dma_num].in;
    size_t oldest = 0, next = 0;
    start_dma_capture_s3(s_s3.raw_byte_size, true);
    uint32_t progress = millis();
    bool ready = false;
    bool aborted = false;
    while (!in.int_raw.in_dscr_err && !in.int_raw.in_dscr_empty) {
        if (cancelled()) {
            aborted = true;
            break;
        }
        const volatile auto &d = s_s3.dma_desc[next];
        if (d.dw0.owner) {
            if (millis() - progress >= stallMs)
                break;
            delay(1);
            continue;
        }
        __sync_synchronize();
        if (d.dw0.length != kS3DmaChunkBytes || d.dw0.err_eof || !d.dw0.suc_eof)
            break;
        progress = millis();
        ++s_s3.completed_desc_count;
        if (window.append(s_s3.frame_buf[next], width / 2)) {
            ready = true;
            break;
        }
        if (window.releaseOldest(width)) {
            auto &returned = s_s3.dma_desc[oldest];
            returned.dw0 = {};
            returned.dw0.size = kS3DmaChunkBytes;
            __sync_synchronize();
            static_cast<volatile dmadesc_t &>(returned).dw0.owner = 1;
            oldest = (oldest + 1) % active_desc;
        }
        next = (next + 1) % active_desc;
    }
    const bool overrun = in.int_raw.in_dscr_err || in.int_raw.in_dscr_empty;
    s_s3.eof_count = in.int_raw.in_suc_eof;
    s_s3.last_eof_desc = in.suc_eof_des_addr;
    stop();
    if (aborted || cancelled())
        return {false, s_s3.completed_desc_count};
    if (!ready || overrun) {
#ifdef _DEBUG_MODE_
        Serial_Debug_Port.printf("S3RING %s blocks=%u next=%u\r\n",
            overrun ? "descriptor error/overrun" :
            (millis() - progress >= stallMs ? "stalled" : "invalid block"),
            unsigned(s_s3.completed_desc_count), unsigned(next));
#endif
        return {false, s_s3.completed_desc_count};
    }

    window.linearize(s_s3.frame_buf, active_desc, oldest, width / 2);
    memcpy(&s_s3.last_first_word, s_s3.frame_buf[0], sizeof(uint32_t));
    s_s3.capture_done = true;
    return {true, s_s3.completed_desc_count};
}

DebugSnapshot debug_snapshot()
{
    return DebugSnapshot{
        s_s3.dma_ready,
        s_s3.eof_count,
        s_s3.last_eof_desc,
        s_s3.last_first_word,
    };
}

} // namespace capture_backend_esp32s3

#endif
