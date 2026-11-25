#pragma once
#include "firmware/types.hpp"

namespace analyzer {
bool initDsp(void (*onSpectrum)(const Spectrum&), void (*onPacket)(const Packet&));
void resetDsp(const Settings& settings, uint32_t rate);
void processIq(const uint8_t* data, size_t size);
}
