#include "../ESP32_LogicAnalyzer/src/hal/esp32s3/trigger_window.h"
#include <cassert>
#include <vector>

using namespace capture_backend_esp32s3;

union Pair {
    struct { uint16_t val2, val1; };
    uint32_t val;
};

static void check(size_t n, size_t delay, size_t offset, uint16_t mask, uint16_t value)
{
    constexpr size_t width = 2000;
    constexpr size_t capacity = 64000 + ringSlackSamples;
    const size_t marker = delay == n ? 0 : n - delay - 1;
    const size_t event = offset + marker;
    std::vector<std::vector<Pair>> storage(capacity / width, std::vector<Pair>(width / 2));
    std::vector<Pair *> blocks;
    for (auto &b : storage)
        blocks.push_back(b.data());
    // Only the one-sample pulse matches every selected channel.
    const auto sample = [&](size_t i) -> uint16_t {
        if (i == event)
            return value;
        const unsigned mismatch = mask == 0x8001 ? (i % 2 ? 1 : 0x8000) : mask;
        return ((i * 2) & ~mask) | (value ^ mismatch);
    };

    TriggerWindow window(n, delay, mask, value);
    size_t oldest = 0, held = 0;
    for (size_t base = 0; ; base += width) {
        assert(held < blocks.size());
        auto *block = blocks[base / width % blocks.size()];
        for (size_t i = 0; i < width; i += 2)
            block[i / 2] = {sample(base + i), sample(base + i + 1)};
        ++held;
        const bool ready = window.append(block, width / 2);
        assert(ready == (base + width >= offset + n));
        if (ready)
            break;
        if (window.releaseOldest(width)) {
            oldest = (oldest + 1) % blocks.size();
            --held;
        }
    }
    window.linearize(blocks.data(), blocks.size(), oldest, width / 2);
    for (size_t i = 0; i < n; ++i) {
        const auto &p = blocks[i / width][i % width / 2];
        assert((i % 2 ? p.val1 : p.val2) == sample(offset + i));
    }
}

int main()
{
    for (size_t n : {1000, 10000, 64000})
        for (size_t delay : {n, n / 2, size_t(4)})
            for (size_t offset : {0, 1, 1999, 2000, 2001, 4000, 95999, 96000, 96001, 288001})
                for (uint16_t value : {0, 1, 0x8000, 0x8001})
                    check(n, delay, offset, 0x8001, value);

    for (uint16_t mask : {1, 2, 0x100, 0x8000})
        for (size_t offset : {0, 1, 2, 1000, 1001, 96000, 288001})
            for (size_t delay : {5000, 10000}) {
                check(10000, delay, offset, mask, 0);
                check(10000, delay, offset, mask, mask);
            }
}
