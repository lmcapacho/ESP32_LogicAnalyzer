#include "../ESP32_LogicAnalyzer/SumpRle.h"
#include <cassert>
#include <vector>

static std::vector<uint8_t> bytes;

static void check(int groups, int samples, int period)
{
    bytes.clear();
    SumpRle encoder(groups, [](const uint8_t *p, size_t n) {
        bytes.insert(bytes.end(), p, p + n);
    });
    const int flag = groups == 3 ? 0x8000 : 0x80;
    std::vector<uint16_t> expected, decoded;
    for (int i = samples - 1; i >= 0; --i)
    {
        const uint16_t sample = (i / period) % 2 ? 0xffff : 0x1202;
        encoder.add(sample);
        expected.push_back((groups == 2 ? sample >> 8 : sample) & (flag - 1));
    }
    encoder.finish();
    unsigned repeats = 0;
    for (size_t i = 0; i < bytes.size();)
    {
        unsigned word = bytes.at(i++);
        if (groups == 3)
            word |= bytes.at(i++) << 8;
        if (word & flag)
        {
            assert(!repeats);
            repeats = word & (flag - 1);
            assert(repeats);
        }
        else
        {
            decoded.insert(decoded.end(), repeats + 1, word);
            repeats = 0;
        }
    }
    assert(!repeats && decoded == expected);
}

int main()
{
    for (int groups : {1, 2, 3})
        for (int n : {0, 1, 127, 128, 129, 10000, 32767, 32768, 32769, 64000})
            for (int width : {1, 500, 64000})
                check(groups, n, width);
}
