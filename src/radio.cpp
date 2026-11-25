#include "analyzer.hpp"
#include "lora_rx.hpp"

#include <Arduino.h>
#include <M5Unified.h>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <new>
#include <dsps_fft2r.h>
#include <esp_heap_caps.h>
#include <esp_rtl_sdr.h>
#include <esp_rtl_sdr_acquisition.h>

namespace analyzer {
namespace {

QueueHandle_t settingsQueue, spectrumQueue, statusQueue, packetQueue;
constexpr uint32_t kReadBytes = 8192;
constexpr float kPi = 3.14159265358979323846f;
constexpr float kFloor = 1e-12f;
constexpr int kAudioSamples = 256;
constexpr int kAudioBuffers = 3;
constexpr uint8_t kAudioChannel = 0;

struct Dsp {
    Settings settings;
    alignas(16) float fft[2 * kFft]{};
    float window[kFft]{};
    float powers[kFft + 1]{};
    float trace[kBins]{};
    float quasi[kBins]{};
    Spectrum spectrum;
    uint32_t lastPublish = 0, lastFft = 0;
    bool firstTrace = true;
    float charge = 0, decay = 0, meter = 0;
    unsigned qpStride = 1, qpPhase = 0;
    uint32_t tunedRate = 0;
    float mixerI[8]{}, mixerQ[8]{};
    unsigned phase = 0, decimation = 0, decimateBy = 4;
    float sumI = 0, sumQ = 0, previousI = 0, previousQ = 0;
    float filterI[4]{}, filterQ[4]{}, channelAlpha = 0;
    float audioDc = 0, audioLow[3]{}, audioAlpha = 0.7f, deemphasis = 0;
    float power = 0, envelopePeak = 0, envelopeFloor = 1;
    unsigned audioDecimation = 1, audioPhase = 0, audioSize = 0, audioBuffer = 0;
    uint32_t audioBlocks = 0;
    int16_t audio[kAudioBuffers][kAudioSamples]{};
    LoRaReceiver* lora = nullptr;

    // Pulse-width decoder for repeated EV1527-compatible 24-bit OOK frames.
    bool high = false, inFrame = false;
    uint32_t duration = 0, pulse = 0, unit = 0, code = 0, candidate = 0;
    uint32_t lastPacket = 0, lastGoodFrame = 0;
    uint8_t bits = 0, consecutive = 0;

    void reset(const Settings& config, uint32_t rate, bool streamRestart) {
        settings = config;
        tunedRate = rate;
        if (streamRestart) spectrum.center = iqCenter(config);
        spectrum.rate = rate;
        spectrum.generation = config.generation;
        firstTrace = true;
        lastFft = 0;
        std::fill_n(trace, kBins, kFloor);
        std::fill_n(quasi, kBins, 0.0f);
        qpStride = std::max(1u, static_cast<unsigned>(rate / 1000 / kFft));
        if (rate >= 1000000) qpStride = rate >= 2000000 ? 4 : 2;
        qpPhase = 0;
        const float seconds = static_cast<float>(qpStride * kFft) / rate;
        charge = 1 - expf(-seconds / 0.001f);
        decay = 1 - expf(-seconds / 0.550f);
        meter = 1 - expf(-seconds / 0.100f);
        decimateBy = config.demod == Demod::Wfm && config.decoder == Decoder::Off
            ? kRates[config.rate] / 256000
            : kRates[config.rate] / 64000;
        audioDecimation = kRates[config.rate] / decimateBy / kAudioRate;
        const float channelRate = static_cast<float>(rate) / decimateBy;
        const float passband = config.decoder == Decoder::FixedCode ? 14500.0f
            : config.demod == Demod::Wfm ? 110000.0f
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
        high = inFrame = false;
        duration = pulse = code = bits = consecutive = lastPacket = lastGoodFrame = 0;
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
                        packet.length = frame.length;
                        memcpy(packet.payload, frame.data, frame.length);
                        int used = snprintf(packet.text, sizeof(packet.text), "LoRa SF%u  SW %02X  %u B  %s    ",
                            dsp->settings.loraSf, frame.sync, frame.length, frame.hasCrc ? "CRC OK" : "CRC off");
                        for (unsigned j = 0; j < std::min<unsigned>(frame.length, 21); ++j)
                            used += snprintf(packet.text + used, sizeof(packet.text) - used, "%02X ", frame.data[j]);
                        if (frame.length > 21) memcpy(packet.text + used, "...", 4);
                        xQueueSend(packetQueue, &packet, 0);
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
        const int halfBandwidth = static_cast<int>(60000.0f * kFft / tunedRate);
        for (int i = 0; i < kFft; ++i) {
            const int j = (i + kFft / 2) % kFft;
            const float p = fft[2 * j] * fft[2 * j] + fft[2 * j + 1] * fft[2 * j + 1];
            powers[i + 1] = qp ? powers[i] + p : p;
        }
        for (int i = 0; i < kBins; ++i) {
            const int j = i * 2;
            if (qp) {
                const int low = std::max(0, j - halfBandwidth);
                const int highBin = std::min(kFft, j + halfBandwidth + 1);
                const float amplitude = sqrtf(std::max(kFloor, (powers[highBin] - powers[low]) / 1.5f));
                quasi[i] += (amplitude - quasi[i]) * (amplitude > quasi[i] ? charge : decay);
                trace[i] += (quasi[i] - trace[i]) * meter;
                continue;
            }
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
        for (int i = 0; i < kBins; ++i) {
            spectrum.db[i] = (qp ? 20 : 10) * log10f(std::max(kFloor, trace[i]));
            // Ignore the ADC DC bin and the edge of the tuner passband in the peak marker.
            if (i > 12 && i < kBins - 12 && abs(i - kBins / 2) > 1 && spectrum.db[i] > peak) {
                peak = spectrum.db[i];
                spectrum.peak = i;
            }
        }
        ++spectrum.sequence;
        xQueueOverwrite(spectrumQueue, &spectrum);
    }

    void pulseSample(bool level) {
        if (level == high) {
            if (duration < 1000000) ++duration;
            return;
        }
        if (high) {
            pulse = duration;
        } else if (pulse) {
            const uint32_t period = pulse + duration;
            if (duration > pulse * 18 && duration < pulse * 48 && pulse >= 8 && pulse <= 80) {
                if (inFrame && bits == 24) {
                    const uint32_t now = millis();
                    consecutive = (candidate == code && now - lastGoodFrame < 180)
                        ? std::min(255, consecutive + 1) : 1;
                    candidate = code;
                    lastGoodFrame = now;
                    if (consecutive == 2 && (!lastPacket || now - lastPacket > 170)) {
                        Packet packet{settings.frequency};
                        snprintf(packet.text, sizeof(packet.text), "OOK 24-bit  %06lX   ID %05lX  key %lX   T %lu us",
                                 static_cast<unsigned long>(code), static_cast<unsigned long>(code >> 4),
                                 static_cast<unsigned long>(code & 15),
                                 static_cast<unsigned long>(unit * 1000000 / (tunedRate / decimateBy)));
                        xQueueSend(packetQueue, &packet, 0);
                        lastPacket = now;
                    }
                }
                unit = pulse;
                inFrame = true;
                bits = 0;
                code = 0;
            } else if (inFrame && bits < 24 && period > 2.6f * unit && period < 5.8f * unit &&
                       (pulse > duration * 1.5f || duration > pulse * 1.5f)) {
                code = (code << 1) | (pulse > duration);
                ++bits;
            } else {
                inFrame = false;
            }
        }
        high = level;
        duration = 1;
    }

    void demodBlock(const uint8_t* iq) {
        const bool listen = !settings.muted && settings.demod != Demod::Off;
        const bool decode = settings.decoder == Decoder::FixedCode;
        const bool decodeLoRa = settings.decoder == Decoder::LoRa && lora;
        if (!listen && !decode && !decodeLoRa) return;
        const float threshold = powf(10.0f, settings.squelch / 10.0f);
        for (int i = 0; i < kFft; ++i) {
            const float re = (iq[2 * i] - 127.5f) / 128;
            const float im = (iq[2 * i + 1] - 127.5f) / 128;
            const float mixedI = re * mixerI[phase] - im * mixerQ[phase];
            const float mixedQ = re * mixerQ[phase] + im * mixerI[phase];
            phase = (phase + 1) & 7;
            if (decodeLoRa) lora->feed({mixedI, mixedQ});
            if (!listen && !decode) continue;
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
            if (decode || settings.demod == Demod::Am || settings.demod == Demod::Ask ||
                settings.demod == Demod::Ook) {
                envelope = sqrtf(magnitude);
                envelopePeak = std::max(envelope, envelopePeak * 0.99994f);
                envelopeFloor += (envelope - envelopeFloor) * (envelope < envelopeFloor ? 0.025f : 0.00004f);
                const float fraction = (settings.slicer + (high ? -5 : 5)) / 100.0f;
                keyed = power > threshold && envelope > envelopeFloor + fraction * (envelopePeak - envelopeFloor);
                if (decode) pulseSample(keyed);
            }
            if (!listen) continue;
            float value = 0;
            switch (settings.demod) {
                case Demod::Wfm:
                case Demod::Nfm:
                case Demod::Fsk: {
                    const float cross = previousI * imFiltered - previousQ * reFiltered;
                    const float dot = previousI * reFiltered + previousQ * imFiltered;
                    value = atan2f(cross, dot) * (settings.demod == Demod::Wfm ? 0.54f : 2.2f);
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
                if (M5.Speaker.isPlaying(kAudioChannel) < 2 &&
                    M5.Speaker.playRaw(audio[audioBuffer], kAudioSamples, kAudioRate, false, 1, kAudioChannel)) {
                    audioBuffer = (audioBuffer + 1) % kAudioBuffers;
                    ++audioBlocks;
                }
            }
        }
    }
};

Dsp dsp;

void showStatus(RadioStatus& status, const char* message, esp_err_t error = ESP_OK) {
    if (error == ESP_OK) snprintf(status.text, sizeof(status.text), "%s", message);
    else snprintf(status.text, sizeof(status.text), "%s (%s)", message, esp_rtl_sdr_err_to_name(error));
    Serial.printf("RADIO %s\n", status.text);
    xQueueOverwrite(statusQueue, &status);
}

bool sameReceiverSettings(const Settings& left, const Settings& right) {
    return left.rate == right.rate && left.ppm == right.ppm && left.gain == right.gain;
}

void radioTask(void*) {
    RadioStatus status;
    const auto fail = [&](const char* message, esp_err_t error) {
        showStatus(status, message, error);
        vTaskDelete(nullptr);
    };
    if (const esp_err_t init = dsps_fft2r_init_fc32(nullptr, kFft); init != ESP_OK) {
        fail("FFT initialization failed", init);
        return;
    }
    dsp.init();
    auto* iq = static_cast<uint8_t*>(heap_caps_malloc(kReadBytes, MALLOC_CAP_8BIT | MALLOC_CAP_SPIRAM));
    if (!iq) {
        fail("IQ buffer allocation failed", ESP_ERR_NO_MEM);
        return;
    }
    esp_rtl_sdr_config_t config;
    esp_rtl_sdr_config_default(&config);
    config.delivery_mode = ESP_RTL_SDR_DELIVERY_READ;
    config.transfer_bytes = 8192;
    config.transfer_count = 4;
    config.usb_task_core_id = 0;
    vTaskDelay(pdMS_TO_TICKS(350)); // Give the powered USB-A rail time to settle.
    esp_rtl_sdr_handle_t handle = nullptr;
    const esp_err_t install = esp_rtl_sdr_install(&config, &handle);
    if (install != ESP_OK) {
        free(iq);
        fail("USB host initialization failed", install);
        return;
    }
    esp_rtl_sdr_acquisition_config_t acquisition;
    esp_rtl_sdr_acquisition_config_default(&acquisition);
    acquisition.enabled = true;
    const auto acquisitionError = esp_rtl_sdr_configure_acquisition(handle, &acquisition);
    if (acquisitionError != ESP_OK) {
        esp_rtl_sdr_uninstall(handle);
        free(iq);
        fail("IQ metadata initialization failed", acquisitionError);
        return;
    }
    Settings wanted, active;
    uint32_t rate = 0, nextTry = 0, nextMetrics = 0, lastData = 0, lastYield = 0;
    size_t buffered = 0;
    uint64_t epoch = 0, expectedSample = 0;
    uint8_t discardedBlocks = 0;
    esp_err_t lastStart = ESP_OK;
    for (;;) {
        // A full pull ring can make every read return immediately. Let the
        // USB host and the core's idle watchdog run even under DSP load.
        if (millis() - lastYield >= 8) {
            vTaskDelay(1);
            lastYield = millis();
        }
        Settings update;
        if (xQueueReceive(settingsQueue, &update, 0)) {
            if (!sameReceiverSettings(wanted, update) || wanted.frequency != update.frequency) nextTry = 0;
            wanted = update;
        }
        bool restart = !sameReceiverSettings(wanted, active);
        if (status.streaming && !restart && wanted.frequency != active.frequency) {
            const auto retune = esp_rtl_sdr_retune_hz(handle, iqCenter(wanted));
            if (retune == ESP_OK) {
                active = wanted;
                dsp.reset(active, rate, true);
                buffered = 0;
                discardedBlocks = 12;
                lastData = millis();
                Serial.printf("RETUNE %lu Hz\n", static_cast<unsigned long>(iqCenter(active)));
            } else {
                restart = true;
                showStatus(status, "Retune failed, reopening receiver", retune);
            }
        }
        if (status.streaming && (restart || millis() - lastData > 650)) {
            const esp_err_t stop = esp_rtl_sdr_stop(handle, 1200);
            buffered = 0;
            epoch = 0;
            status.streaming = false;
            status.bytes = 0;
            status.model[0] = 0;
            showStatus(status, "Reconfiguring receiver", stop);
        }
        if (!status.streaming) {
            if (static_cast<int32_t>(millis() - nextTry) >= 0) {
                nextTry = millis() + 1200;
                esp_rtl_sdr_set_freq_correction(handle, wanted.ppm);
                const auto start = esp_rtl_sdr_start_hz(handle, iqCenter(wanted), kRates[wanted.rate]);
                if (start == ESP_OK) {
                    lastStart = ESP_OK;
                    status.streaming = true;
                    active = wanted;
                    esp_rtl_sdr_device_info_t info{};
                    if (esp_rtl_sdr_get_device_info(handle, &info) == ESP_OK)
                        snprintf(status.model, sizeof(status.model), "%.35s", info.product);
                    rate = kRates[active.rate];
                    esp_rtl_sdr_get_sample_rate(handle, &rate);
                    lastData = millis();
                    const auto gain = active.gain < 0
                        ? esp_rtl_sdr_set_tuner_gain_mode(handle, ESP_RTL_SDR_GAIN_MODE_AUTO)
                        : esp_rtl_sdr_set_tuner_gain(handle, active.gain);
                    dsp.reset(active, rate, true);
                    discardedBlocks = 12;
                    showStatus(status, gain == ESP_OK ? "Live IQ" : "Live IQ / gain unavailable", gain);
                    Serial.printf("TUNE %lu Hz  IQ %lu S/s  %s\n", iqCenter(active), rate, status.model);
                } else if (start != lastStart) {
                    lastStart = start;
                    const char* message = start == ESP_RTL_SDR_ERR_NO_DEVICE ? "Waiting for RTL-SDR on USB-A"
                        : start == ESP_RTL_SDR_ERR_UNSUPPORTED_DEVICE ? "Unsupported RTL-SDR profile"
                        : "Cannot start receiver";
                    showStatus(status, message, start);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(15));
            continue;
        }
        if (active.generation != wanted.generation || active.muted != wanted.muted) {
            active = wanted;
            dsp.reset(active, rate, false);
        }
        size_t received = 0;
        esp_rtl_sdr_sample_meta_t meta;
        esp_rtl_sdr_sample_meta_default(&meta);
        const auto read = esp_rtl_sdr_read_ex(handle, iq + buffered, kReadBytes - buffered, 50, &received, &meta);
        if (read == ESP_OK) {
            if (meta.center_frequency_hz != iqCenter(active)) {
                buffered = 0;
                continue;
            }
            lastData = millis();
            if (meta.epoch != epoch || meta.sample_index != expectedSample) {
                if (buffered) memmove(iq, iq + buffered, received);
                buffered = 0;
                if (epoch) dsp.reset(active, rate, false);
                epoch = meta.epoch;
            }
            expectedSample = meta.sample_index + meta.sample_count;
            buffered += received;
            size_t offset = 0;
            while (buffered - offset >= 2 * kFft) {
                if (discardedBlocks) --discardedBlocks;
                else {
                    dsp.fftBlock(iq + offset);
                    dsp.demodBlock(iq + offset);
                }
                offset += 2 * kFft;
            }
            buffered -= offset;
            if (buffered && offset) memmove(iq, iq + offset, buffered);
        }
        if (static_cast<int32_t>(millis() - nextMetrics) >= 0) {
            nextMetrics = millis() + 1000;
            esp_rtl_sdr_stream_stats_t counters{};
            esp_rtl_sdr_stream_stats_default(&counters);
            if (esp_rtl_sdr_get_stream_stats(handle, &counters) == ESP_OK) {
                status.bytes = counters.bytes_received;
                status.drops = counters.ring_overrun_blocks + counters.pull_lock_miss_blocks + counters.slot_starve_blocks;
                status.errors = counters.usb_transfer_errors;
            }
            status.audioBlocks = dsp.audioBlocks;
            xQueueOverwrite(statusQueue, &status);
        }
        if (read != ESP_OK) vTaskDelay(1);
    }
}
}

uint32_t iqCenter(const Settings& settings) { return settings.frequency + kRates[settings.rate] / 8; }
float binFrequency(const Spectrum& spectrum, int bin) {
    return spectrum.center + (bin - kBins / 2) * (static_cast<float>(spectrum.rate) / kBins);
}

void startRadio(const Settings& settings) {
    settingsQueue = xQueueCreate(1, sizeof(Settings));
    spectrumQueue = xQueueCreate(1, sizeof(Spectrum));
    statusQueue = xQueueCreate(1, sizeof(RadioStatus));
    packetQueue = xQueueCreate(8, sizeof(Packet));
    if (!settingsQueue || !spectrumQueue || !statusQueue || !packetQueue) {
        Serial.println("RADIO queue allocation failed");
        return;
    }
    configureRadio(settings);
    if (xTaskCreatePinnedToCore(radioTask, "radio-dsp", 8192, nullptr, 4, nullptr, 0) != pdPASS) {
        RadioStatus status;
        showStatus(status, "Radio task allocation failed", ESP_ERR_NO_MEM);
    }
}
void configureRadio(const Settings& settings) {
    if (settingsQueue) xQueueOverwrite(settingsQueue, &settings);
}
bool getSpectrum(Spectrum& result) {
    return spectrumQueue && xQueueReceive(spectrumQueue, &result, 0);
}
bool getRadioStatus(RadioStatus& result) {
    return statusQueue && xQueueReceive(statusQueue, &result, 0);
}
bool getPacket(Packet& result) {
    return packetQueue && xQueueReceive(packetQueue, &result, 0);
}
void setAudioRoute(bool enabled, uint8_t volume) {
    M5.Speaker.setVolume(enabled ? volume * 255 / 100 : 0);
    if (!enabled) M5.Speaker.stop(kAudioChannel);
}
}
