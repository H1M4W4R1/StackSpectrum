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
constexpr uint8_t kDacControl3 = 25;
constexpr uint8_t kDacUnmute = 0x20;
constexpr uint8_t kDacMute = 0x24;
bool ready, headphones, requested;
uint8_t volume;
std::atomic<bool> pcmEnabled{false};
std::atomic<uint32_t> blocks{0};
std::atomic<uint16_t> peak{0};

void route() {
    const bool enabled = ready && requested && volume != 0;
    auto& gpio = M5.getIOExpander(0);
    if (!enabled) {
        pcmEnabled.store(false, std::memory_order_release);
        peak.store(0);
        M5.Speaker.setVolume(0);
        M5.Speaker.stop();
    }
    gpio.digitalWrite(kAmplifier, enabled && !headphones);
    if (ready)
        M5.In_I2C.writeRegister8(kCodecAddress, kDacControl3, enabled ? kDacUnmute : kDacMute, 400000);
    if (enabled) {
        // M5Unified squares the master gain. Map percentage to linear PCM gain.
        M5.Speaker.setVolume(lroundf(255 * sqrtf(volume / 100.0f)));
        pcmEnabled.store(true, std::memory_order_release);
    }
}
}

void beginAudio() {
    M5.Speaker.setVolume(0);
    if (M5.Speaker.isRunning()) M5.Speaker.end();
    auto speaker = M5.Speaker.config();
    speaker.sample_rate = kAudioRate;
    speaker.stereo = true; // Drive both ES8388 slots with the mono demodulator output.
    speaker.task_pinned_core = 1;
    M5.Speaker.config(speaker);
    ready = M5.Speaker.begin();
    auto& gpio = M5.getIOExpander(0);
    gpio.setDirection(kJackDetect, false);
    gpio.setDirection(kAmplifier, true);
    headphones = gpio.digitalRead(kJackDetect);
    route();
    Serial.printf("AUDIO ready=%u jack=%u\n", ready, headphones);
}

void configureAudio(bool enabled, uint8_t level) {
    if (requested == enabled && volume == level) return;
    requested = enabled;
    volume = level;
    route();
}

void pollAudio() {
    static uint32_t last = 0;
    if (millis() - last < 200) return;
    last = millis();
    const bool plugged = M5.getIOExpander(0).digitalRead(kJackDetect);
    if (plugged == headphones) return;
    headphones = plugged;
    route();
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
            M5.getIOExpander(0).getWriteValue(kAmplifier)};
}
}
