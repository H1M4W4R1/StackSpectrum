#pragma once
#include <cstddef>
#include <cstdint>

namespace analyzer::tab5 {
enum class AudioOutput : uint8_t { Mute, Speaker, Headphones };

struct AudioStatus {
    uint32_t blocks;
    uint16_t pcmPeak;
    uint8_t codecControl;
    uint8_t codecClock;
    bool amplifier;
};

void beginAudio();
void configureAudio(AudioOutput output, uint8_t volume);
void pollAudio();
bool submitAudio(const int16_t* samples, size_t count);
void playTestTone();
bool headphonesPresent();
AudioStatus audioStatus();
}
