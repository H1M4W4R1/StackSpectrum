#include "firmware/settings.hpp"
#include <Preferences.h>
#include <iterator>

namespace analyzer {
namespace { Preferences prefs; }

Settings loadSettings() {
    Settings config;
    prefs.begin("analyzer", false);
    Settings saved{};
    if (prefs.getUInt("schema", 0) == 2 && prefs.getBytesLength("settings") == sizeof(saved)) {
        prefs.getBytes("settings", &saved, sizeof(saved));
        if (saved.rate < std::size(kRates) && saved.step < std::size(kSteps) &&
            saved.frequency >= 24000000 && saved.frequency <= 1765000000 &&
            static_cast<unsigned>(saved.detector) <= 3 && static_cast<unsigned>(saved.demod) <= 7 && static_cast<unsigned>(saved.decoder) <= 2 &&
            static_cast<unsigned>(saved.limits) <= 3 &&
            saved.range >= 30 && saved.range <= 120 && saved.volume <= 100 &&
            saved.slicer >= 10 && saved.slicer <= 90 && saved.gain >= -1 && saved.gain <= 500 &&
            saved.loraSf >= 7 && saved.loraSf <= 12 && saved.loraBandwidth < std::size(kLoRaBandwidths)) {
            config = saved;
        }
    }
    config.muted = true;
    config.generation = 1;
    return config;
}

void saveSettings(Settings saved) {
    saved.muted = true;
    saved.reservedOrientation = 3;
    prefs.putBytes("settings", &saved, sizeof(saved));
    prefs.putUInt("schema", 2);
}

}
