#include "drivers/tab5_audio.hpp"
#include "firmware/types.hpp"

#include <Arduino.h>
#include <M5Unified.h>
#include <algorithm>
#include <atomic>
#include <cmath>

namespace analyzer::tab5 {
namespace {
constexpr uint8_t kChannel = 0;
constexpr uint8_t kAmplifier = 1;
constexpr uint8_t kJackDetect = 7;
constexpr uint8_t kCodecAddress = 0x10;
constexpr uint8_t kDacClock = 0x18;
constexpr uint8_t kDacControl3 = 0x19;
constexpr uint8_t kDacMclk256 = 0x02;
constexpr uint8_t kDacUnmute = 0x20;
constexpr uint8_t kDacMute = 0x24;
bool ready, headphones;
AudioOutput output = AudioOutput::Mute;
uint8_t volume;
std::atomic<bool> pcmEnabled{false};
std::atomic<uint32_t> blocks{0};
std::atomic<uint16_t> peak{0};

void route() {
    const bool enabled = ready && output != AudioOutput::Mute && volume != 0;
    const bool useAmplifier = enabled && output == AudioOutput::Speaker;
    auto& gpio = M5.getIOExpander(0);
    if (!enabled) {
        pcmEnabled.store(false, std::memory_order_release);
        peak.store(0);
        M5.Speaker.setVolume(0);
        M5.Speaker.stop();
    }
    // The speaker amplifier taps the headphone output on Tab5.
    if (!useAmplifier) gpio.digitalWrite(kAmplifier, false);
    if (ready)
        M5.In_I2C.writeRegister8(kCodecAddress, kDacControl3, enabled ? kDacUnmute : kDacMute, 400000);
    if (enabled) {
        // M5Unified squares the master gain. Map percentage to linear PCM gain.
        M5.Speaker.setVolume(lroundf(255 * sqrtf(volume / 100.0f)));
        if (useAmplifier) gpio.digitalWrite(kAmplifier, true);
        pcmEnabled.store(true, std::memory_order_release);
    }
}
}

void beginAudio() {
    M5.Speaker.setVolume(0);
    if (M5.Speaker.isRunning()) M5.Speaker.end();
    auto speaker = M5.Speaker.config();
    speaker.sample_rate = 48000; // Tab5 I2S output rate. M5Unified resamples the 32 kHz PCM.
    speaker.stereo = true; // Drive both ES8388 slots with the mono demodulator output.
    speaker.task_pinned_core = 1;
    M5.Speaker.config(speaker);
    // The P4 I2S driver supplies 256× LRCLK. M5Unified initializes this register to 128×.
    ready = M5.Speaker.begin() && M5.In_I2C.writeRegister8(kCodecAddress, kDacClock, kDacMclk256, 400000);
    auto& gpio = M5.getIOExpander(0);
    gpio.setDirection(kJackDetect, false);
    gpio.setDirection(kAmplifier, true);
    gpio.setHighImpedance(kAmplifier, false);
    headphones = gpio.digitalRead(kJackDetect);
    route();
    Serial.printf("AUDIO ready=%u jack=%u\n", ready, headphones);
}

void configureAudio(AudioOutput selectedOutput, uint8_t level) {
    if (output == selectedOutput && volume == level) return;
    output = selectedOutput;
    volume = level;
    route();
}

void pollAudio() {
    static uint32_t last = 0;
    if (millis() - last < 200) return;
    last = millis();
    bool plugged = false;
    if (!M5.getIOExpander(0).getInputLevel(kJackDetect, &plugged) || plugged == headphones) return;
    headphones = plugged;
    Serial.printf("AUDIO jack=%u\n", headphones);
}

bool submitAudio(const int16_t* samples, size_t count) {
    if (!pcmEnabled.load(std::memory_order_acquire) || M5.Speaker.isPlaying(kChannel) >= 2) return false;
    unsigned amplitude = 0;
    for (size_t i = 0; i < count; ++i) amplitude = std::max(amplitude, static_cast<unsigned>(abs(samples[i])));
    if (!M5.Speaker.playRaw(samples, count, kAudioRate, false, 1, kChannel)) return false;
    peak.store(amplitude, std::memory_order_relaxed);
    blocks.fetch_add(1, std::memory_order_relaxed);
    return true;
}

void playTestTone() {
    if (pcmEnabled.load(std::memory_order_acquire)) M5.Speaker.tone(660, 350, 1);
}

bool headphonesPresent() { return headphones; }

AudioStatus audioStatus() {
    return {blocks.load(), peak.load(), M5.In_I2C.readRegister8(kCodecAddress, kDacControl3, 400000),
            M5.In_I2C.readRegister8(kCodecAddress, kDacClock, 400000),
            M5.getIOExpander(0).getWriteValue(kAmplifier)};
}
}
