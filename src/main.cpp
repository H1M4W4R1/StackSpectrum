#include "ui/analyzer_ui.hpp"

#include <Arduino.h>
#include <M5Unified.h>

void setup() {
    Serial.begin(115200);
    auto options = M5.config();
    options.internal_mic = false;
    options.internal_spk = true;
    M5.begin(options);
    analyzer::ui::begin();
}

void loop() { analyzer::ui::update(); }
