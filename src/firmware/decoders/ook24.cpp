#include "firmware/decoders/ook24.hpp"
#include <algorithm>

namespace analyzer {
bool Ook24::feed(bool high, uint32_t now, OokFrame& frame) {
    if (high == level) {
        if (duration < 1000000) ++duration;
        return false;
    }
    bool report = false;
    if (level) pulse = duration;
    else if (pulse) {
        const uint32_t period = pulse + duration;
        if (duration > pulse * 18 && duration < pulse * 48 && pulse >= 8 && pulse <= 80) {
            if (inFrame && bits == 24) {
                repeats = candidate == code && now - lastFrame < 180 ? std::min(255, repeats + 1) : 1;
                candidate = code;
                lastFrame = now;
                if (repeats == 2 && (!lastPacket || now - lastPacket > 170)) {
                    frame = {code, unit};
                    lastPacket = now;
                    report = true;
                }
            }
            unit = pulse;
            inFrame = true;
            bits = 0;
            code = 0;
        } else if (inFrame && bits < 24 && period * 10 > 26 * unit && period * 10 < 58 * unit &&
                   (pulse * 2 > duration * 3 || duration * 2 > pulse * 3)) {
            code = (code << 1) | (pulse > duration);
            ++bits;
        } else inFrame = false;
    }
    level = high;
    duration = 1;
    return report;
}
}
