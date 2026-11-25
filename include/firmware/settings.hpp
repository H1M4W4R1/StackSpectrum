#pragma once
#include "firmware/types.hpp"

namespace analyzer {
Settings loadSettings();
void saveSettings(Settings settings);
}
