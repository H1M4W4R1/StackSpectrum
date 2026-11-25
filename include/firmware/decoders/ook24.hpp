#pragma once
#include <cstdint>

namespace analyzer {
struct OokFrame {
    uint32_t code;
    uint32_t pulseSamples;
};

class Ook24 {
public:
    bool feed(bool high, uint32_t now, OokFrame& frame);

private:
    bool level = false, inFrame = false;
    uint32_t duration = 0, pulse = 0, unit = 0, code = 0, candidate = 0;
    uint32_t lastPacket = 0, lastFrame = 0;
    uint8_t bits = 0, repeats = 0;
};
}
