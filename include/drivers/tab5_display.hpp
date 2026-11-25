#pragma once
#include <cstdint>

namespace analyzer::tab5 {
constexpr int kWidth = 1280;
constexpr int kHeight = 720;
constexpr uint8_t kRotation = 3;

bool beginDisplay(uint8_t brightness);
void setBacklight(uint8_t brightness);
void captureDisplay();
void injectTouch(int x, int y, int endX, int endY, uint32_t duration);
uint32_t acceleratedFlushes();
}
