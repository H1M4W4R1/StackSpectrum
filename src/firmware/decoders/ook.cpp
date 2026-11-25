#include "firmware/decoders/ook.hpp"

namespace analyzer {
bool OokDecoder::feed(bool high, uint32_t now, OokFrame& frame) {
    if (high == level) {
        if (duration < 1000000) ++duration;
        return false;
    }
    bool report = false;
    if (level) pulse = duration;
    else if (pulse) {
        const uint32_t period = pulse + duration;
        if (duration > pulse * 18 && duration < pulse * 48 && pulse >= 8 && pulse <= 80) {
            if (inFrame && (frameBits ? bits == frameBits : bits >= kOokMinBits)) {
                if (candidateBits != bits || candidate != code) repeats = 0;
                candidate = code;
                candidateBits = bits;
                if (repeats < 3) ++repeats;
                if (repeats == 2 && (!lastPacket || now - lastPacket > 170)) {
                    frame = {code, unit, bits};
                    lastPacket = now;
                    report = true;
                }
            } else repeats = 0;
            unit = pulse;
            inFrame = true;
            bits = 0;
            code = 0;
        } else if (inFrame && bits < (frameBits ? frameBits : kOokMaxBits) &&
                   period * 10 > 26 * unit && period * 10 < 58 * unit &&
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
