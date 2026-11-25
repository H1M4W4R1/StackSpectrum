#pragma once
#include <cstdint>

namespace analyzer {
constexpr uint8_t kOokMinBits = 8;
constexpr uint8_t kOokMaxBits = 64;

struct OokFrame {
    uint64_t code;
    uint32_t pulseSamples;
    uint8_t bits;
};

class OokDecoder {
public:
    explicit OokDecoder(uint8_t frameBits = 0) : frameBits(frameBits) {}
    bool feed(bool high, uint32_t now, OokFrame& frame);

private:
    uint8_t frameBits;
    bool level = false, inFrame = false;
    uint32_t duration = 0, pulse = 0, unit = 0, lastPacket = 0;
    uint64_t code = 0, candidate = 0;
    uint8_t bits = 0, candidateBits = 0, repeats = 0;
};
}
