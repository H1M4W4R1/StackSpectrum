#include "firmware/decoders/lora_rx.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace analyzer {
namespace {
constexpr float kPi = 3.14159265358979323846f;

Complex multiply(Complex a, Complex b) { return {a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re}; }
Complex conjugate(Complex a) { return {a.re, -a.im}; }
float norm(Complex a) { return a.re * a.re + a.im * a.im; }
Complex phasor(float angle) { return {cosf(angle), sinf(angle)}; }

// The LoRa bit-level framing follows Alex Beal's MIT-licensed lr2021-re.
unsigned bit(unsigned number, unsigned shift) { return (number >> shift) & 1; }

uint8_t hamming(unsigned word, unsigned coding) {
    const auto c = [&](unsigned n) { return bit(word, coding + 3 - n); };
    unsigned decoded = c(0) | c(1) << 1 | c(2) << 2 | c(3) << 3;
    if (coding >= 3 && (coding != 4 || __builtin_parity(word))) {
        const unsigned s0 = c(0) ^ c(1) ^ c(2) ^ c(4);
        const unsigned s1 = c(1) ^ c(2) ^ c(3) ^ c(5);
        const unsigned s2 = c(0) ^ c(1) ^ c(3) ^ c(6);
        constexpr unsigned correction[] = {0, 0, 0, 4, 0, 1, 8, 2};
        decoded ^= correction[s0 | s1 << 1 | s2 << 2];
    }
    return decoded;
}

bool headerOk(const uint8_t* h) {
    const unsigned a = h[0], b = h[1], c = h[2];
    const unsigned c4 = __builtin_parity(a);
    const unsigned c3 = bit(a, 3) ^ bit(b, 3) ^ bit(b, 2) ^ bit(b, 1) ^ bit(c, 0);
    const unsigned c2 = bit(a, 2) ^ bit(b, 3) ^ bit(b, 0) ^ bit(c, 3) ^ bit(c, 1);
    const unsigned c1 = bit(a, 1) ^ bit(b, 2) ^ bit(b, 0) ^ bit(c, 2) ^ bit(c, 1) ^ bit(c, 0);
    const unsigned c0 = bit(a, 0) ^ bit(b, 1) ^ __builtin_parity(c);
    return (c4 << 4 | c3 << 3 | c2 << 2 | c1 << 1 | c0) == ((h[3] & 1) << 4 | h[4]);
}

uint16_t crc16(const uint8_t* data, unsigned length) {
    uint16_t crc = 0;
    for (unsigned i = 0; i < length; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int n = 0; n < 8; ++n) crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
    return crc;
}
}

void LoRaReceiver::reset(unsigned spreadingFactor, unsigned width, uint32_t rate, Report report, void* user) {
    notify = report;
    context = user;
    sf = spreadingFactor;
    bandwidth = width;
    inputRate = rate;
    chipsOut = 2 * bandwidth;
    if (sf < 7 || sf > 12 || !bandwidth || chipsOut > rate) {
        chipsOut = 0;
        return;
    }
    chips = 1u << sf;
    symbol = 2 * chips;
    lowRate = chips * 1000 >= 16 * bandwidth;
    for (unsigned i = 0; i < chips; ++i) {
        const float x = static_cast<float>(i) / chips;
        chirp[i] = phasor(kPi * i * (x - 1));
        if (i < chips / 2) twiddle[i] = phasor(-2 * kPi * x);
        unsigned index = i, reverse = 0;
        for (unsigned j = 0; j < sf; ++j) {
            reverse = (reverse << 1) | (index & 1);
            index >>= 1;
        }
        reversed[i] = reverse;
    }
    cursor = integration = 0;
    sum = {};
    searchAgain();
}

int LoRaReceiver::modulo(int bin) const { return bin & (chips - 1); }
int LoRaReceiver::signedBin(int bin) const { return modulo(bin + chips / 2) - static_cast<int>(chips / 2); }

void LoRaReceiver::searchAgain() {
    earlier[0] = earlier[1] = {};
    repeats[0] = repeats[1] = 0;
    window = 0;
    stage = Stage::Preamble;
    next = cursor == 0 ? symbol : cursor + chips;
}

void LoRaReceiver::feed(Complex sample) {
    if (!chipsOut) return;
    // Integrate across fractional boundaries to get exactly two samples per chip.
    const unsigned ticks = std::min(chipsOut, inputRate - integration);
    sum.re += sample.re * ticks;
    sum.im += sample.im * ticks;
    integration += ticks;
    if (integration != inputRate) return;
    history[cursor++ & (kHistory - 1)] = {sum.re / inputRate, sum.im / inputRate};
    integration = chipsOut - ticks;
    sum = {sample.re * integration, sample.im * integration};
    if (static_cast<int32_t>(cursor - next) < 0) return;
    switch (stage) {
        case Stage::Preamble:
        case Stage::Sync:
            lookForPreamble();
            break;
        case Stage::Header:
            if (!alignHeader()) searchAgain();
            break;
        case Stage::Payload:
            readPayload();
            break;
    }
}

LoRaReceiver::Peak LoRaReceiver::dechirp(uint32_t start, bool up, float shift) {
    const Complex shiftStep = phasor(-2 * kPi * shift / chips);
    Complex shiftPhase{1, 0};
    for (unsigned i = 0; i < chips; ++i) {
        const Complex reference = up ? conjugate(chirp[i]) : chirp[i];
        Complex sample = multiply(history[(start + i * 2) & (kHistory - 1)], reference);
        if (shift != 0) {
            sample = multiply(sample, shiftPhase);
            shiftPhase = multiply(shiftPhase, shiftStep);
        }
        fft[reversed[i]] = sample;
    }
    for (unsigned size = 2; size <= chips; size *= 2) {
        const unsigned half = size / 2;
        const unsigned step = chips / size;
        for (unsigned first = 0; first < chips; first += size) {
            for (unsigned i = 0; i < half; ++i) {
                Complex& a = fft[first + i];
                Complex& b = fft[first + i + half];
                const Complex product = multiply(b, twiddle[i * step]);
                b = {a.re - product.re, a.im - product.im};
                a = {a.re + product.re, a.im + product.im};
            }
        }
    }
    Peak peak{};
    for (unsigned i = 0; i < chips; ++i) {
        const float magnitude = norm(fft[i]);
        peak.total += magnitude;
        if (magnitude > peak.power) {
            peak.bin = i;
            peak.power = magnitude;
        }
    }
    return peak;
}

void LoRaReceiver::lookForPreamble() {
    const uint32_t start = cursor - symbol;
    const Peak up = dechirp(start, true);
    next += chips;
    const unsigned phase = window++ % 2;
    if (stage == Stage::Preamble) {
        const bool strong = up.power > up.total * 0.24f && up.power > 1e-10f;
        if (strong && abs(signedBin(up.bin - earlier[phase].bin)) <= 1) ++repeats[phase];
        else repeats[phase] = 0;
        earlier[phase] = up;
        if (repeats[phase] >= 3) {
            preamble = up.bin;
            syncWindow = cursor;
            stage = Stage::Sync;
            next += chips; // Keep the same grid phase while looking for the downchirps.
        }
        return;
    }
    const Peak down = dechirp(start, false);
    if (down.power > down.total * 0.30f && down.power > up.power * 3) {
        // The two chirp directions shift by opposite timing offsets. At
        // two samples/chip, their bin difference is the sample offset.
        syncWindow = start - modulo(preamble - down.bin);
        stage = Stage::Header;
        next = cursor + 11 * symbol;
    } else if (cursor - syncWindow > 58 * symbol) {
        searchAgain();
    } else {
        next += chips;
    }
}

void LoRaReceiver::block(uint32_t start, unsigned width, bool reduced, unsigned coding,
                         float shift, uint8_t* out) {
    uint8_t words[12]{};
    const unsigned rows = reduced ? sf - 2 : sf;
    for (unsigned column = 0; column < width; ++column) {
        unsigned value = modulo(dechirp(start + column * symbol, true, shift).bin - 1);
        if (reduced) value /= 4;
        value ^= value >> 1;
        for (unsigned row = 0; row < rows; ++row) {
            const unsigned index = (column + 2 * rows - row - 1) % rows;
            words[index] = (words[index] << 1) | bit(value, rows - row - 1);
        }
    }
    for (unsigned row = 0; row < rows; ++row) out[row] = hamming(words[row], coding);
}

bool LoRaReceiver::alignHeader() {
    constexpr int neighborhoods[] = {0, -1, 1, -2, 2, -3, 3, -4, 4};
    float best = -1;
    uint32_t bestStart = 0;
    for (int half = -3; half <= 1; ++half) {
        for (int adjust : neighborhoods) {
            const uint32_t downAt = syncWindow + half * static_cast<int>(chips) + adjust;
            if (downAt < 4 * symbol || cursor - downAt > kHistory || cursor - downAt < 11 * symbol) continue;
            const uint32_t preambleAt = downAt - 4 * symbol;
            const Peak up = dechirp(preambleAt, true);
            const Peak down = dechirp(downAt, false);
            if (up.power < 0.28f * up.total || down.power < 0.28f * down.total ||
                abs(signedBin(up.bin - down.bin)) > 2) continue;
            const Peak first = dechirp(downAt - 2 * symbol, true);
            const Peak second = dechirp(downAt - symbol, true);
            const int firstSync = modulo(first.bin - up.bin);
            const int secondSync = modulo(second.bin - up.bin);
            if (firstSync > 120 || secondSync > 120 || (firstSync & 7) || (secondSync & 7) ||
                !(firstSync || secondSync)) continue;
            Complex phase{};
            for (unsigned i = 0; i < symbol; ++i) {
                const auto a = history[(preambleAt + i) & (kHistory - 1)];
                const auto b = history[(preambleAt + symbol + i) & (kHistory - 1)];
                const auto pair = multiply(conjugate(a), b);
                phase.re += pair.re;
                phase.im += pair.im;
            }
            const float fractional = atan2f(phase.im, phase.re) / (2 * kPi);
            const Peak alignedUp = dechirp(preambleAt, true, fractional);
            const Peak alignedDown = dechirp(downAt, false, fractional);
            const float score = alignedUp.power / alignedUp.total + alignedDown.power / alignedDown.total
                - 0.12f * abs(signedBin(alignedUp.bin - alignedDown.bin));
            if (score <= best) continue;
            const float shift = signedBin(alignedUp.bin) + fractional;
            const uint32_t start = downAt + 2 * symbol + symbol / 4;
            uint8_t header[10];
            block(start, 8, true, 4, shift, header);
            if (!headerOk(header)) continue;
            const unsigned packetLength = header[0] << 4 | header[1];
            const bool packetCrc = header[2] & 1;
            const unsigned coding = header[2] >> 1;
            if (!packetLength || coding < 1 || coding > 4 || (packetCrc && packetLength < 2)) continue;
            best = score;
            bestStart = start;
            length = packetLength;
            crc = packetCrc;
            cr = coding;
            correction = shift;
            syncWord = (firstSync << 1) | (secondSync >> 3);
            nibbleCount = sf - 7;
            memcpy(nibbles, header + 5, nibbleCount);
        }
    }
    if (best < 0) return false;
    payloadAt = bestStart + 8 * symbol;
    stage = Stage::Payload;
    readPayload();
    return true;
}

void LoRaReceiver::readPayload() {
    const unsigned needed = length * 2 + (crc ? 4 : 0);
    const unsigned symbols = cr + 4;
    while (nibbleCount < needed && cursor - payloadAt >= symbols * symbol) {
        block(payloadAt, symbols, lowRate, cr, correction, nibbles + nibbleCount);
        nibbleCount += lowRate ? sf - 2 : sf;
        payloadAt += symbols * symbol;
    }
    if (nibbleCount >= needed) {
        finishPacket();
        searchAgain();
    } else next = payloadAt + symbols * symbol;
}

void LoRaReceiver::finishPacket() {
    LoRaPacket packet{};
    packet.length = length;
    packet.sync = syncWord;
    packet.codingRate = cr;
    packet.hasCrc = crc;
    const auto byte = [&](unsigned i) { return nibbles[2 * i] | nibbles[2 * i + 1] << 4; };
    uint8_t whitening = 0xff;
    for (unsigned i = 0; i < length; ++i) {
        packet.data[i] = byte(i) ^ whitening;
        whitening = whitening << 1 | (bit(whitening, 7) ^ bit(whitening, 5) ^ bit(whitening, 4) ^ bit(whitening, 3));
    }
    if (crc) {
        const uint16_t expected = byte(length) | byte(length + 1) << 8;
        const uint16_t calculated = crc16(packet.data, length - 2) ^
            packet.data[length - 1] ^ (packet.data[length - 2] << 8);
        if (expected != calculated) return;
    }
    if (notify) notify(packet, context);
}
}
