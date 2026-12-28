#pragma once

#include <stddef.h>
#include <stdint.h>

// Input is in SUMP transmission order (newest first). Counts precede values.
class SumpRle
{
public:
    using Writer = void (*)(const uint8_t *, size_t);

    SumpRle(uint8_t groups, Writer writer)
        : shift(groups == 2 ? 8 : 0), flag(groups == 3 ? 0x8000 : 0x80), write(writer) {}

    void add(uint16_t sample)
    {
        const uint16_t value = (sample >> shift) & (flag - 1);
        if (length && (value != previous || length == flag))
            finish();
        previous = value;
        ++length;
    }

    void finish()
    {
        if (!length)
            return;
        uint8_t data[4];
        size_t n = 0;
        if (length > 1)
        {
            const uint16_t count = flag | (length - 1);
            data[n++] = count;
            if (flag == 0x8000)
                data[n++] = count >> 8;
        }
        data[n++] = previous;
        if (flag == 0x8000)
            data[n++] = previous >> 8;
        write(data, n);
        length = 0;
    }

private:
    const uint8_t shift;
    const uint16_t flag;
    Writer write;
    uint16_t previous = 0;
    uint16_t length = 0;
};
