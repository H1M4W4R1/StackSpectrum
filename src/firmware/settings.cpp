#include "firmware/settings.hpp"
#include "firmware/decoders/ook.hpp"
#include <Preferences.h>
#include <algorithm>
#include <iterator>

namespace analyzer {
namespace { Preferences prefs; }

Settings loadSettings(DisplayView& view, PacketReceiverSettings& packet, SweepSettings& sweep) {
    Settings config;
    prefs.begin("analyzer", false);
    Settings saved{};
    if (prefs.getUInt("schema", 0) == 2 && prefs.getBytesLength("settings") == sizeof(saved)) {
        prefs.getBytes("settings", &saved, sizeof(saved));
        if (saved.rate < std::size(kRates) && saved.step < std::size(kSteps) &&
            saved.frequency >= kMinFrequency && saved.frequency <= kMaxFrequency &&
            static_cast<unsigned>(saved.detector) <= 3 && static_cast<unsigned>(saved.demod) <= 7 && static_cast<unsigned>(saved.decoder) <= 2 &&
            static_cast<unsigned>(saved.limits) <= 3 &&
            saved.range >= 30 && saved.range <= 120 && saved.volume <= 100 &&
            saved.slicer >= 10 && saved.slicer <= 90 && saved.gain >= -1 && saved.gain <= 500 &&
            saved.loraSf >= 7 && saved.loraSf <= 12 && saved.loraBandwidth < std::size(kLoRaBandwidths)) {
            config = saved;
            if (config.ookBits < kOokMinBits || config.ookBits > kOokMaxBits) config.ookBits = 0;
        }
    }
    const auto savedView = prefs.getUChar("view", UINT8_MAX);
    view = savedView <= static_cast<uint8_t>(DisplayView::Both) ? static_cast<DisplayView>(savedView)
         : config.legacyWaterfall ? DisplayView::Both : DisplayView::Spectrum;
    packet = {433920000, config.gain, config.ppm, config.rate, config.step};
    PacketReceiverSettings savedPacket{};
    if (prefs.getBytesLength("packetRx") == sizeof(savedPacket) &&
        prefs.getBytes("packetRx", &savedPacket, sizeof(savedPacket)) == sizeof(savedPacket) &&
        savedPacket.frequency >= kMinFrequency && savedPacket.frequency <= kMaxFrequency &&
        savedPacket.rate < std::size(kRates) && savedPacket.step < std::size(kSteps) &&
        savedPacket.gain >= -1 && savedPacket.gain <= 500 && savedPacket.ppm >= -200 && savedPacket.ppm <= 200) {
        packet = savedPacket;
    }
    SweepSettings savedSweep{};
    if (prefs.getBytesLength("sweep") == sizeof(savedSweep) &&
        prefs.getBytes("sweep", &savedSweep, sizeof(savedSweep)) == sizeof(savedSweep) &&
        savedSweep.start >= kMinFrequency && savedSweep.stop <= kMaxFrequency &&
        savedSweep.start < savedSweep.stop &&
        savedSweep.dwellMs >= kMinSweepDwell && savedSweep.dwellMs <= kMaxSweepDwell) {
        sweep = savedSweep;
    }
    config.frequency = std::clamp(config.frequency, sweep.start, sweep.stop);
    config.muted = true;
    config.generation = 1;
    return config;
}

void saveSettings(Settings saved, DisplayView view, const PacketReceiverSettings& packet, const SweepSettings& sweep) {
    saved.muted = true;
    saved.legacyWaterfall = view != DisplayView::Spectrum;
    prefs.putBytes("settings", &saved, sizeof(saved));
    prefs.putUInt("schema", 2);
    prefs.putUChar("view", static_cast<uint8_t>(view));
    prefs.putBytes("packetRx", &packet, sizeof(packet));
    prefs.putBytes("sweep", &sweep, sizeof(sweep));
}

}
