#include "../ESP32_LogicAnalyzer/hal/esp32s3/trigger_window.h"
#include <cassert>
#include <vector>

using namespace capture_backend_esp32s3;

struct Pair {
    uint16_t val2, val1;
};

static void check(size_t n, size_t delay, size_t offset, uint16_t value)
{
    const size_t total = n + searchSamples;
    const size_t marker = delay == n ? 0 : n - delay - 1;
    std::vector<std::vector<Pair>> storage((total + 1999) / 2000, std::vector<Pair>(1000));
    std::vector<Pair *> blocks;
    for (auto &b : storage)
        blocks.push_back(b.data());
    auto at = [&](size_t i) -> uint16_t & {
        auto &p = blocks[i / 2000][i / 2 % 1000];
        return i % 2 ? p.val1 : p.val2;
    };
    // Alternate which of CH0 and CH15 mismatches; neither alone may trigger.
    for (size_t i = 0; i < total; ++i)
        at(i) = ((i * 2) & 0x7ffe) | (value ^ (i % 2 ? 1 : 0x8000));
    assert(!selectWindow(blocks.data(), 1000, total, n, delay, 0x8001, value));
    at(marker + offset) = value;
    std::vector<uint16_t> expected;
    for (size_t i = 0; i < n; ++i)
        expected.push_back(at(offset + i));
    assert(selectWindow(blocks.data(), 1000, total, n, delay, 0x8001, value));
    for (size_t i = 0; i < n; ++i)
        assert(at(i) == expected[i]);
}

int main()
{
    for (size_t n : {1000, 10000, 64000})
        for (size_t delay : {n, n / 2, size_t(4)})
            for (size_t offset : {0, 1, 1999, 2000, 2001, 4000})
                for (uint16_t value : {0, 1, 0x8000, 0x8001})
                    check(n, delay, offset, value);
}
