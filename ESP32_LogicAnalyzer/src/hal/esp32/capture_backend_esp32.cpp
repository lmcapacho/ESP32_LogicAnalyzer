#include "capture_backend_esp32.h"
#if defined(CONFIG_IDF_TARGET_ESP32)
#include "../esp_soc_compat.h"

namespace capture_backend_esp32 {

bool init(const capture_backend_bridge::Config &cfg)
{
    (void)cfg;
    return true;
}

void start() {}

void stop()
{
    I2S0.int_ena.val = 0;
    I2S0.conf.rx_start = 0;
    I2S0.in_link.stop = 1;
    reset();
    I2S0.int_clr.val = I2S0.int_raw.val;
}

} // namespace capture_backend_esp32
#endif
