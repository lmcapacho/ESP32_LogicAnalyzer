#pragma once

#include <stddef.h>
#include <stdint.h>

namespace capture_backend_esp32s3 {

constexpr size_t searchSamples = 4000;

// One SUMP stage: libsigrok places the marker one sample before read - delay.
template<class Pair>
bool selectWindow(Pair **blocks, size_t pairsPerBlock, size_t captured,
                  size_t requested, size_t delay, uint16_t mask, uint16_t value)
{
    if (!requested || requested > captured || requested % 2 || !pairsPerBlock)
        return false;
    const auto sample = [=](size_t i) -> uint16_t {
        const auto &pair = blocks[i / 2 / pairsPerBlock][i / 2 % pairsPerBlock];
        return i % 2 ? pair.val1 : pair.val2;
    };
    const size_t marker = delay && delay < requested ? requested - delay - 1 : 0;
    for (size_t offset = 0; offset <= captured - requested; ++offset) {
        if (((sample(offset + marker) ^ value) & mask) != 0)
            continue;
        // Shift forward in memory order, including odd offsets across descriptors.
        if (offset) {
            for (size_t i = 0; i < requested; i += 2) {
                auto &pair = blocks[i / 2 / pairsPerBlock][i / 2 % pairsPerBlock];
                const uint16_t first = sample(offset + i);
                const uint16_t second = sample(offset + i + 1);
                pair.val2 = first;
                pair.val1 = second;
            }
        }
        return true;
    }
    return false;
}

} // namespace capture_backend_esp32s3
