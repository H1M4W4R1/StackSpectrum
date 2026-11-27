#pragma once
#include "firmware/types.hpp"

namespace analyzer {
Settings loadSettings(DisplayView& view, PacketReceiverSettings& packet, SweepSettings& sweep);
void saveSettings(Settings settings, DisplayView view, const PacketReceiverSettings& packet, const SweepSettings& sweep);
}
