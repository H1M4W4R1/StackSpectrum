#include "firmware/dsp.hpp"
#include "firmware/decoders/lora_rx.hpp"
#include "firmware/decoders/ook.hpp"
#include "drivers/rtl_sdr.hpp"
#include "drivers/tab5_audio.hpp"

#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <new>
#include <dsps_fft2r.h>
#include <esp_heap_caps.h>

namespace analyzer {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kFloor = 1e-12f;
constexpr int kAudioSamples = 256;
constexpr int kAudioBuffers = 3;

float phaseAngle(float cross, float dot) {
    // The polynomial is evaluated only for ratios in [0, 1].
    const float y = fabsf(cross), x = fabsf(dot);
    const float q = std::min(x, y) / std::max(1e-20f, std::max(x, y));
    float angle = q * (kPi / 4 + 0.273f * (1 - q));
    if (y > x) angle = kPi / 2 - angle;
    if (dot < 0) angle = kPi - angle;
    return copysignf(angle, cross);
}

struct Dsp {
    Settings settings;
    alignas(16) float fft[2 * kFft]{};
    float window[kFft]{};
    float powers[kFft + 1]{};
    float trace[kQuasiPeakBins]{};
    float quasi[kQuasiPeakBins]{};
    Spectrum spectrum;
    uint32_t lastPublish = 0, lastFft = 0;
    bool firstTrace = true;
    float charge = 0, decay = 0, meter = 0;
    float qpEdgeWeight = 0;
    int qpFullHalfBins = 0;
    unsigned qpStride = 1, qpPhase = 0;
    uint32_t tunedRate = 0;
    float mixerI[8]{}, mixerQ[8]{};
    unsigned phase = 0, decimation = 0, decimateBy = 4;
    float sumI = 0, sumQ = 0, previousI = 0, previousQ = 0;
    float filterI[4]{}, filterQ[4]{}, channelAlpha = 0;
    float audioDc = 0, audioLow[3]{}, audioAlpha = 0.7f, deemphasis = 0;
    float power = 0, envelopePeak = 0, envelopeFloor = 1;
    unsigned audioDecimation = 1, audioPhase = 0, audioSize = 0, audioBuffer = 0;
    int16_t audio[kAudioBuffers][kAudioSamples]{};
    LoRaReceiver* lora = nullptr;
    void (*onSpectrum)(const Spectrum&) = nullptr;
    void (*onPacket)(const Packet&) = nullptr;

    OokDecoder ook;
    Complex ookSum{}, ookFilter{};
    float ookFloor = 1, ookPeak = 0, ookAlpha = 0;
    unsigned ookCount = 0, ookDecimation = 1;
    bool ookHigh = false;

    void reset(const Settings& config, uint32_t rate, bool streamRestart) {
        settings = config;
        tunedRate = rate;
        if (streamRestart) spectrum.center = iqCenter(config);
        spectrum.rate = rate;
        spectrum.generation = config.generation;
        spectrum.bins = config.detector == Detector::QuasiPeak ? kQuasiPeakBins : kBins;
        spectrum.peak = 0;
        firstTrace = true;
        lastFft = 0;
        std::fill_n(trace, spectrum.bins, kFloor);
        std::fill_n(quasi, spectrum.bins, 0.0f);
        qpStride = std::max(1u, static_cast<unsigned>(rate / 500000));
        qpPhase = 0;
        const float seconds = static_cast<float>(qpStride * kFft) / rate;
        charge = -expm1f(-seconds / 0.001f);
        decay = -expm1f(-seconds / 0.550f);
        meter = -expm1f(-seconds / 0.100f);
        // FFT bins represent cells centered on their frequencies. Weight the cells
        // cut by the edges of the 120 kHz measurement window.
        const float half = 60000.0f * kFft / rate - 0.5f;
        qpFullHalfBins = static_cast<int>(half);
        qpEdgeWeight = half - qpFullHalfBins;
        decimateBy = config.demod == Demod::Wfm
            ? kRates[config.rate] / 256000
            : kRates[config.rate] / 64000;
        audioDecimation = kRates[config.rate] / decimateBy / kAudioRate;
        const float channelRate = static_cast<float>(rate) / decimateBy;
        const float passband = config.demod == Demod::Wfm ? 110000.0f
            : config.demod == Demod::Dsb ? 3900.0f
            : config.demod == Demod::Nfm || config.demod == Demod::Fsk ? 14500.0f : 10000.0f;
        channelAlpha = 1 - expf(-2 * kPi * passband / channelRate);
        audioAlpha = 1 - expf(-2 * kPi * (config.demod == Demod::Wfm ? 14000.0f : 5600.0f) / channelRate);
        deemphasis = 1 - expf(-1 / (50e-6f * channelRate));
        std::fill_n(filterI, 4, 0.0f);
        std::fill_n(filterQ, 4, 0.0f);
        std::fill_n(audioLow, 3, 0.0f);
        phase = decimation = audioSize = audioPhase = 0;
        sumI = sumQ = previousI = previousQ = audioDc = power = envelopePeak = 0;
        envelopeFloor = 1;
        ook = OokDecoder(config.ookBits);
        ookSum = ookFilter = {};
        ookFloor = 1;
        ookPeak = 0;
        ookCount = 0;
        ookHigh = false;
        ookDecimation = kRates[config.rate] / 64000;
        ookAlpha = 1 - expf(-2 * kPi * 14500 / (rate / static_cast<float>(ookDecimation)));
        if (config.decoder == Decoder::LoRa) {
            if (!lora) {
                auto* memory = heap_caps_malloc(sizeof(LoRaReceiver), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (memory) lora = new (memory) LoRaReceiver;
                else Serial.println("LORA receiver allocation failed");
            }
            if (lora) {
                lora->reset(config.loraSf, kLoRaBandwidths[config.loraBandwidth], rate,
                    [](const LoRaPacket& frame, void* context) {
                        auto* dsp = static_cast<Dsp*>(context);
                        Packet packet{dsp->settings.frequency};
                        packet.generation = dsp->settings.generation;
                        packet.length = frame.length;
                        memcpy(packet.payload, frame.data, frame.length);
                        int used = snprintf(packet.text, sizeof(packet.text), "LoRa SF%u  SW %02X  %u B  %s    ",
                            dsp->settings.loraSf, frame.sync, frame.length, frame.hasCrc ? "CRC OK" : "CRC off");
                        for (unsigned j = 0; j < std::min<unsigned>(frame.length, 21); ++j)
                            used += snprintf(packet.text + used, sizeof(packet.text) - used, "%02X ", frame.data[j]);
                        if (frame.length > 21) memcpy(packet.text + used, "...", 4);
                        dsp->onPacket(packet);
                    }, this);
            }
        }
    }

    void init() {
        for (int i = 0; i < kFft; ++i) window[i] = 0.5f - 0.5f * cosf(2 * kPi * i / kFft);
        for (int i = 0; i < 8; ++i) {
            mixerI[i] = cosf(2 * kPi * i / 8);
            mixerQ[i] = sinf(2 * kPi * i / 8);
        }
    }

    void fftBlock(const uint8_t* iq) {
        const uint32_t now = millis();
        const bool qp = settings.detector == Detector::QuasiPeak;
        if (qp) {
            const bool process = qpPhase == 0;
            qpPhase = (qpPhase + 1) % qpStride;
            if (!process) return;
        } else if (now - lastFft < 5 && !firstTrace) {
            return;
        }
        lastFft = now;
        int clipping = 0;
        float dcI = 0, dcQ = 0;
        for (int i = 0; i < kFft; ++i) {
            dcI += iq[2 * i];
            dcQ += iq[2 * i + 1];
            clipping += iq[2 * i] == 0 || iq[2 * i] == 255 || iq[2 * i + 1] == 0 || iq[2 * i + 1] == 255;
        }
        dcI /= kFft;
        dcQ /= kFft;
        for (int i = 0; i < kFft; ++i) {
            const float scale = window[i] * (2.0f / (128 * kFft));
            fft[2 * i] = (iq[2 * i] - dcI) * scale;
            fft[2 * i + 1] = (iq[2 * i + 1] - dcQ) * scale;
        }
        dsps_fft2r_fc32(fft, kFft);
        dsps_bit_rev_fc32(fft, kFft);
        const bool average = settings.detector == Detector::Average;
        const bool hold = settings.detector == Detector::MaxHold;
        for (int i = 0; i < kFft; ++i) {
            const int j = (i + kFft / 2) % kFft;
            const float p = fft[2 * j] * fft[2 * j] + fft[2 * j + 1] * fft[2 * j + 1];
            powers[i + 1] = qp ? powers[i] + p : p;
        }
        for (int i = 0; i < spectrum.bins; ++i) {
            if (qp) {
                const int low = std::max(0, i - qpFullHalfBins);
                const int high = std::min(kFft, i + qpFullHalfBins + 1);
                const float left = low > 0 ? powers[low] - powers[low - 1] : 0;
                const float right = high < kFft ? powers[high + 1] - powers[high] : 0;
                const float bandPower = powers[high] - powers[low] + qpEdgeWeight * (left + right);
                const float amplitude = sqrtf(std::max(kFloor, bandPower / 1.5f));
                quasi[i] += (amplitude - quasi[i]) * (amplitude > quasi[i] ? charge : decay);
                trace[i] += (quasi[i] - trace[i]) * meter;
                continue;
            }
            const int j = i * 2;
            const float power = std::max(powers[j + 1], powers[j + 2]);
            if (firstTrace) trace[i] = power;
            else if (average) trace[i] += (power - trace[i]) * 0.11f;
            else trace[i] = std::max(power, hold ? trace[i] : trace[i] * 0.84f);
        }
        firstTrace = false;
        if (now - lastPublish < 38) return;
        lastPublish = now;
        spectrum.clipped = clipping > 8;
        float peak = -200;
        const int edge = spectrum.bins * 12 / kBins, dc = spectrum.bins / kBins;
        for (int i = 0; i < spectrum.bins; ++i) {
            spectrum.db[i] = (qp ? 20 : 10) * log10f(std::max(kFloor, trace[i]));
            // Ignore the ADC DC bin and the edge of the tuner passband in the peak marker.
            if (i > edge && i < spectrum.bins - edge && abs(i - spectrum.bins / 2) > dc && spectrum.db[i] > peak) {
                peak = spectrum.db[i];
                spectrum.peak = i;
            }
        }
        ++spectrum.sequence;
        onSpectrum(spectrum);
    }

    void decodeOok(float re, float im, float threshold, uint32_t now) {
        ookSum.re += re;
        ookSum.im += im;
        if (++ookCount != ookDecimation) return;
        ookCount = 0;
        ookFilter.re += ookAlpha * (ookSum.re / ookDecimation - ookFilter.re);
        ookFilter.im += ookAlpha * (ookSum.im / ookDecimation - ookFilter.im);
        ookSum = {};
        const float power = ookFilter.re * ookFilter.re + ookFilter.im * ookFilter.im;
        const float envelope = sqrtf(power);
        ookPeak = std::max(envelope, ookPeak * 0.99994f);
        ookFloor += (envelope - ookFloor) * (envelope < ookFloor ? 0.025f : 0.00004f);
        const float fraction = (settings.slicer + (ookHigh ? -5 : 5)) / 100.0f;
        ookHigh = power > threshold && envelope > ookFloor + fraction * (ookPeak - ookFloor);
        OokFrame frame;
        if (!ook.feed(ookHigh, now, frame)) return;
        Packet packet{settings.frequency};
        packet.generation = settings.generation;
        const auto pulseUs = static_cast<unsigned long>(frame.pulseSamples * 1000000 / (tunedRate / ookDecimation));
        if (frame.bits == 24) {
            snprintf(packet.text, sizeof(packet.text), "OOK 24-bit  %06lX   ID %05lX  key %lX   T %lu us",
                     static_cast<unsigned long>(frame.code), static_cast<unsigned long>(frame.code >> 4),
                     static_cast<unsigned long>(frame.code & 15), pulseUs);
        } else {
            snprintf(packet.text, sizeof(packet.text), "OOK %u-bit  %0*llX   T %lu us",
                     static_cast<unsigned>(frame.bits), (frame.bits + 3) / 4,
                     static_cast<unsigned long long>(frame.code), pulseUs);
        }
        onPacket(packet);
    }

    void demodBlock(const uint8_t* iq) {
        const bool listen = !settings.muted && settings.demod != Demod::Off;
        const bool decode = settings.decoder == Decoder::FixedCode;
        const bool decodeLoRa = settings.decoder == Decoder::LoRa && lora;
        if (!listen && !decode && !decodeLoRa) return;
        const float threshold = powf(10.0f, settings.squelch / 10.0f);
        const uint32_t now = millis();
        for (int i = 0; i < kFft; ++i) {
            const float re = (iq[2 * i] - 127.5f) / 128;
            const float im = (iq[2 * i + 1] - 127.5f) / 128;
            const float mixedI = re * mixerI[phase] - im * mixerQ[phase];
            const float mixedQ = re * mixerQ[phase] + im * mixerI[phase];
            phase = (phase + 1) & 7;
            if (decodeLoRa) lora->feed({mixedI, mixedQ});
            if (decode) decodeOok(mixedI, mixedQ, threshold, now);
            if (!listen) continue;
            sumI += mixedI;
            sumQ += mixedQ;
            if (++decimation != decimateBy) continue;
            decimation = 0;
            float reFiltered = sumI / decimateBy;
            float imFiltered = sumQ / decimateBy;
            sumI = sumQ = 0;
            for (int stage = 0; stage < 4; ++stage) {
                filterI[stage] += channelAlpha * (reFiltered - filterI[stage]);
                filterQ[stage] += channelAlpha * (imFiltered - filterQ[stage]);
                reFiltered = filterI[stage];
                imFiltered = filterQ[stage];
            }
            const float magnitude = reFiltered * reFiltered + imFiltered * imFiltered;
            power += 0.002f * (magnitude - power);
            float envelope = 0;
            bool keyed = false;
            if (settings.demod == Demod::Am || settings.demod == Demod::Ask ||
                settings.demod == Demod::Ook) {
                envelope = sqrtf(magnitude);
                envelopePeak = std::max(envelope, envelopePeak * 0.99994f);
                envelopeFloor += (envelope - envelopeFloor) * (envelope < envelopeFloor ? 0.025f : 0.00004f);
                keyed = power > threshold &&
                    envelope > envelopeFloor + (settings.slicer / 100.0f) * (envelopePeak - envelopeFloor);
            }
            if (!listen) continue;
            float value = 0;
            switch (settings.demod) {
                case Demod::Wfm:
                case Demod::Nfm:
                case Demod::Fsk: {
                    const float cross = previousI * imFiltered - previousQ * reFiltered;
                    const float dot = previousI * reFiltered + previousQ * imFiltered;
                    value = phaseAngle(cross, dot) * (settings.demod == Demod::Wfm ? 1.10f : 2.2f);
                    previousI = reFiltered;
                    previousQ = imFiltered;
                    if (settings.demod == Demod::Wfm) {
                        audioLow[0] += deemphasis * (value - audioLow[0]);
                        value = audioLow[0];
                    }
                    break;
                }
                case Demod::Am: value = envelope / std::max(0.035f, envelopePeak); break;
                case Demod::Ask: value = 2.0f * envelope; break;
                case Demod::Ook: value = keyed ? 0.3f : 0.0f; break;
                case Demod::Dsb: value = reFiltered * 3; break;
                default: break;
            }
            for (int stage = 1; stage < 3; ++stage) {
                audioLow[stage] += audioAlpha * (value - audioLow[stage]);
                value = audioLow[stage];
            }
            if (++audioPhase != audioDecimation) continue;
            audioPhase = 0;
            audioDc += 0.0025f * (value - audioDc);
            const float sample = power < threshold ? 0.0f : value - audioDc;
            audio[audioBuffer][audioSize++] = std::clamp(sample, -0.85f, 0.85f) * 32000;
            if (audioSize == kAudioSamples) {
                audioSize = 0;
                // M5Unified borrows submitted buffers. Keep three buffers for its two queue slots.
                if (tab5::submitAudio(audio[audioBuffer], kAudioSamples)) {
                    audioBuffer = (audioBuffer + 1) % kAudioBuffers;
                }
            }
        }
    }
};


Dsp dsp;
alignas(16) uint8_t partial[2 * kFft];
size_t buffered = 0;

void processBlock(const uint8_t* data) {
    dsp.fftBlock(data);
    dsp.demodBlock(data);
}
}

bool initDsp(void (*onSpectrum)(const Spectrum&), void (*onPacket)(const Packet&)) {
    if (dsps_fft2r_init_fc32(nullptr, kFft) != ESP_OK) return false;
    dsp.onSpectrum = onSpectrum;
    dsp.onPacket = onPacket;
    dsp.init();
    return true;
}

void resetDsp(const Settings& settings, uint32_t rate) {
    buffered = 0;
    dsp.reset(settings, rate, true);
}

void processIq(const uint8_t* data, size_t size) {
    if (buffered) {
        const size_t fill = std::min(size, sizeof(partial) - buffered);
        memcpy(partial + buffered, data, fill);
        buffered += fill;
        if (buffered < sizeof(partial)) return;
        processBlock(partial);
        buffered = 0;
        data += fill;
        size -= fill;
    }
    while (size >= sizeof(partial)) {
        processBlock(data);
        data += sizeof(partial);
        size -= sizeof(partial);
    }
    if (size) {
        memcpy(partial, data, size);
        buffered = size;
    }
}
}
