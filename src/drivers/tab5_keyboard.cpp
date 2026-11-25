#include "drivers/tab5_keyboard.hpp"
#include <Arduino.h>
#include <Wire.h>
#include <algorithm>

namespace analyzer::tab5 {
namespace {
constexpr uint8_t kKeyboardAddress = 0x6d;
constexpr uint8_t kRgbBrightness = 0x03;
constexpr uint8_t kRgbMode = 0x11;
constexpr uint32_t kUnsetColor = UINT32_MAX;
bool keyboardPresent, i2cReady;
bool customRgb;
uint32_t shownColor = kUnsetColor, retryLedAt = 0;

bool keyboardWrite(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(kKeyboardAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool keyboardRead(uint8_t reg, uint8_t* data, uint8_t length) {
    Wire.beginTransmission(kKeyboardAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kKeyboardAddress, length) != length) return false;
    for (int i = 0; i < length; ++i) data[i] = Wire.read();
    return true;
}

void updateLeds(uint32_t color, uint32_t now) {
    if (color == shownColor || static_cast<int32_t>(now - retryLedAt) < 0) return;
    if (!customRgb) customRgb = keyboardWrite(kRgbMode, 1) && keyboardWrite(kRgbBrightness, 20);
    bool ok = customRgb;
    // Each LED has three BGR registers, with a gap between the two LED banks.
    for (const uint8_t base : {0x60, 0x64}) {
        for (unsigned i = 0; i < 3 && ok; ++i) ok = keyboardWrite(base + i, static_cast<uint8_t>(color >> (8 * i)));
    }
    if (ok) shownColor = color;
    else retryLedAt = now + 1000;
}
}

void beginKeyboard() {
    i2cReady = Wire.begin(0, 1, 400000);
    if (i2cReady) Wire.setTimeOut(12);
}

bool hasKeyboard() { return keyboardPresent; }

void pollKeyboard(void (*onKey)(const char*), uint32_t ledColor) {
    if (!i2cReady) return;
    const uint32_t now = millis();
    static uint32_t next = 0;
    if (static_cast<int32_t>(now - next) < 0) return;
    next = now + (keyboardPresent ? 25 : 2000);
    if (!keyboardPresent) {
        Wire.beginTransmission(kKeyboardAddress);
        if (Wire.endTransmission() != 0) return;
        keyboardPresent = keyboardWrite(0x10, 2) && keyboardWrite(0x02, 0) &&
                          keyboardWrite(0x01, 0) && keyboardWrite(0x00, 4);
        if (keyboardPresent) {
            customRgb = false;
            shownColor = kUnsetColor;
            retryLedAt = now;
            next = now + 25;
            updateLeds(ledColor, now);
            Serial.println("KEYBOARD I2C attached at 0x6D");
        }
        return;
    }
    uint8_t count = 0;
    if (!keyboardRead(0x02, &count, 1)) {
        keyboardPresent = false;
        return;
    }
    for (int i = 0; i < std::min(8, static_cast<int>(count)); ++i) {
        uint8_t length = 0, data[18]{};
        if (!keyboardRead(0x40, &length, 1) || length < 2 || length > 17) {
            keyboardWrite(0x02, 0);
            break;
        }
        if (keyboardRead(0x50, data, length)) onKey(reinterpret_cast<const char*>(data + 1));
    }
    if (count <= 8) keyboardWrite(0x01, 0);
    updateLeds(ledColor, now);
}

}
