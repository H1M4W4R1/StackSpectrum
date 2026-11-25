#pragma once
#include <cstdint>

namespace analyzer::tab5 {
void beginKeyboard();
void pollKeyboard(void (*onKey)(const char*), uint32_t ledColor);
bool hasKeyboard();
}
