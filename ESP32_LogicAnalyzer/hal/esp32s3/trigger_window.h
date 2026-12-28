#pragma once

#include <algorithm>
#include <stddef.h>
#include <stdint.h>

namespace capture_backend_esp32s3 {

// Reserve scheduling slack beyond the longest 64k window.
constexpr size_t ringSlackSamples = 32000;

class TriggerWindow {
public:
    TriggerWindow(size_t requested, size_t delay, uint16_t mask, uint16_t value)
        : count(requested), marker(delay && delay < requested ? requested - delay - 1 : 0),
          mask(mask), value(value & mask) {}

    // Blocks arrive in chronological order. Keep offsets relative to the oldest
    // protected descriptor so an indefinite trigger wait cannot wrap a counter.
    template<class Pair>
    bool append(const Pair *block, size_t pairs)
    {
        const size_t width = pairs * 2;
        if (!matched && held + width > marker) {
            const size_t skip = marker > held ? marker - held : 0;
            const size_t index = findMatch(block, pairs, skip);
            if (index < width) {
                matched = true;
                start = held + index - marker;
            }
        }
        held += width;
        return matched && held >= start + count;
    }

    bool releaseOldest(size_t width)
    {
        if (matched ? start < width : held < marker + width)
            return false;
        held -= width;
        if (matched)
            start -= width;
        return true;
    }

    // After DMA stops, reorder pointers rather than copying the entire ring.
    template<class Pair>
    void linearize(Pair **blocks, size_t blockCount, size_t oldest, size_t pairs) const
    {
        std::rotate(blocks, blocks + oldest, blocks + blockCount);
        if (!start)
            return;
        const auto sample = [=](size_t i) -> uint16_t {
            const auto &p = blocks[i / 2 / pairs][i / 2 % pairs];
            return i % 2 ? p.val1 : p.val2;
        };
        for (size_t i = 0; i < count; i += 2) {
            auto &out = blocks[i / 2 / pairs][i / 2 % pairs];
            const uint16_t first = sample(start + i);
            const uint16_t second = sample(start + i + 1);
            out.val2 = first;
            out.val1 = second;
        }
    }

private:
    template<class Pair>
    size_t findMatch(const Pair *block, size_t pairs, size_t skip) const
    {
        static_assert(sizeof(Pair) == 4, "Expected two packed DMA samples");
        if ((skip & 1) && (block[skip / 2].val1 & mask) == value)
            return skip;

        // S3 stores the earlier sample in the low half of each DMA word.
        const uint32_t both = uint32_t(mask) * 0x10001u;
        const uint32_t expected = uint32_t(value) * 0x10001u;
        const size_t first = (skip + 1) / 2;
        if ((mask & (mask - 1)) == 0) {
            // For a single channel, reject two misses with one comparison.
            const uint32_t misses = both ^ expected;
            for (size_t i = first; i < pairs; ++i) {
                const uint32_t word = block[i].val;
                if ((word & both) != misses)
                    return 2 * i + ((word & mask) != value);
            }
        } else {
            for (size_t i = first; i < pairs; ++i) {
                const auto &p = block[i];
                if ((p.val2 & mask) == value)
                    return 2 * i;
                if ((p.val1 & mask) == value)
                    return 2 * i + 1;
            }
        }
        return 2 * pairs;
    }

    size_t count, marker;
    uint16_t mask, value;
    size_t held = 0, start = 0;
    bool matched = false;
};

} // namespace capture_backend_esp32s3
