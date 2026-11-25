#pragma once
#include <cstddef>
#include <cstdint>

namespace analyzer::tab5 {
struct AudioStatus {
    uint32_t blocks;
    uint16_t pcmPeak;
    uint8_t codecControl;
    bool amplifier;
};

void beginAudio();
void configureAudio(bool enabled, uint8_t volume);
void pollAudio();
bool submitAudio(const int16_t* samples, size_t count);
void playTestTone();
bool headphonesPresent();
AudioStatus audioStatus();
}
