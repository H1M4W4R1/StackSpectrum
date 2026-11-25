#pragma once

namespace analyzer::tab5 {
void beginKeyboard();
void pollKeyboard(void (*onKey)(const char*));
bool hasKeyboard();
}
