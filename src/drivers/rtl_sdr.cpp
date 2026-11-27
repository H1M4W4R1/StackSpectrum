#include "drivers/rtl_sdr.hpp"
#include "firmware/dsp.hpp"

#include <Arduino.h>
#include <algorithm>
#include <atomic>
#include <new>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <esp_rtl_sdr.h>
#include <esp_rtl_sdr_acquisition.h>

namespace analyzer {
namespace {

constexpr uint32_t kTransferBytes = 16384;
constexpr unsigned kIqSlots = 8;
// The driver can spend up to 1.1 s draining USB transfers for a control change.
constexpr uint32_t kIqStallMs = 1800;
constexpr BaseType_t kUsbCore = 0;
constexpr BaseType_t kDspCore = 0;

struct IqBlock {
    Settings settings;
    uint32_t rate;
    uint32_t stream;
    uint64_t epoch;
    uint64_t sample;
    uint32_t sampleCount;
    size_t bytes;
    alignas(64) uint8_t data[kTransferBytes];
};

QueueHandle_t settingsQueue, spectrumQueue, statusQueue, packetQueue, freeIq, pendingIq;
std::atomic<uint32_t> usbDisconnects{0};

void showStatus(RadioStatus& status, const char* message, esp_err_t error = ESP_OK) {
    if (error == ESP_OK) snprintf(status.text, sizeof(status.text), "%s", message);
    else snprintf(status.text, sizeof(status.text), "%s (%s)", message, esp_rtl_sdr_err_to_name(error));
    Serial.printf("RADIO %s\n", status.text);
    xQueueOverwrite(statusQueue, &status);
}

bool sameReceiverSettings(const Settings& left, const Settings& right) {
    return left.rate == right.rate && left.ppm == right.ppm && left.gain == right.gain;
}

void runDsp(void*) {
    Serial.printf("DSP core=%d\n", xPortGetCoreID());
    uint32_t stream = 0;
    uint64_t epoch = 0, nextSample = 0;
    Settings current;
    uint32_t lastYield = 0;
    for (;;) {
        IqBlock* block;
        xQueueReceive(pendingIq, &block, portMAX_DELAY);
        if (block->stream != stream || block->epoch != epoch || block->sample != nextSample ||
            block->settings.generation != current.generation || block->settings.muted != current.muted) {
            resetDsp(block->settings, block->rate);
            stream = block->stream;
            epoch = block->epoch;
            current = block->settings;
        }
        nextSample = block->sample + block->sampleCount;
        processIq(block->data, block->bytes);
        xQueueSend(freeIq, &block, 0);
        if (millis() - lastYield >= 8) {
            vTaskDelay(1);
            lastYield = millis();
        }
    }
}

void runUsb(void*) {
    Serial.printf("USB core=%d DMA %u x %u bytes\n", xPortGetCoreID(), 6u, kTransferBytes);
    RadioStatus status;
    esp_rtl_sdr_config_t config;
    esp_rtl_sdr_config_default(&config);
    config.delivery_mode = ESP_RTL_SDR_DELIVERY_READ;
    config.transfer_bytes = kTransferBytes;
    config.transfer_count = 6;
    config.usb_task_core_id = kUsbCore;
    config.event_cb = [](esp_rtl_sdr_event_t event, const void*, void*) {
        if (event == ESP_RTL_SDR_EVT_DISCONNECTED) usbDisconnects.fetch_add(1, std::memory_order_relaxed);
    };
    vTaskDelay(pdMS_TO_TICKS(350));
    esp_rtl_sdr_handle_t handle = nullptr;
    const esp_err_t install = esp_rtl_sdr_install(&config, &handle);
    if (install != ESP_OK) {
        showStatus(status, "USB host initialization failed", install);
        vTaskDelete(nullptr);
        return;
    }
    esp_rtl_sdr_acquisition_config_t acquisition;
    esp_rtl_sdr_acquisition_config_default(&acquisition);
    acquisition.enabled = true;
    const auto acquisitionError = esp_rtl_sdr_configure_acquisition(handle, &acquisition);
    if (acquisitionError != ESP_OK) {
        esp_rtl_sdr_uninstall(handle);
        showStatus(status, "IQ metadata initialization failed", acquisitionError);
        vTaskDelete(nullptr);
        return;
    }

    Settings wanted, active;
    uint32_t rate = 0, stream = 0, settling = 0, nextTry = 0, nextMetrics = 0;
    uint32_t lastIqProgress = 0, waitingSince = millis(), lastYield = 0;
    uint32_t lastCenter = 0, lastFlags = 0;
    int64_t watchdogSince = 0;
    esp_err_t lastStart = ESP_OK, lastRead = ESP_OK;
    const char* iqRestartReason = nullptr;
    for (;;) {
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
        const auto disconnects = usbDisconnects.load(std::memory_order_relaxed);
        const bool disconnected = disconnects != status.reconnects;
        if (status.streaming && !disconnected && !restart && wanted.frequency != active.frequency) {
            const auto retune = esp_rtl_sdr_retune_hz(handle, iqCenter(wanted));
            if (retune == ESP_OK) {
                active = wanted;
                ++stream;
                settling = kTransferBytes;
                lastIqProgress = millis();
                watchdogSince = esp_timer_get_time();
                Serial.printf("RETUNE %lu Hz\n", static_cast<unsigned long>(iqCenter(active)));
            } else {
                restart = true;
                showStatus(status, "Retune failed, reopening receiver", retune);
            }
        }
        status.reconnects = disconnects;
        if (status.streaming && (disconnected || restart || iqRestartReason)) {
            if (!disconnected && !restart) ++status.iqRestarts;
            const esp_err_t stop = esp_rtl_sdr_stop(handle, 1200);
            status.streaming = false;
            status.model[0] = 0;
            waitingSince = millis();
            nextTry = waitingSince + (disconnected ? 350 : 0);
            showStatus(status, disconnected ? "RTL-SDR disconnected; reconnecting"
                                          : restart ? "Reconfiguring receiver" : iqRestartReason, stop);
            iqRestartReason = nullptr;
        }
        if (!status.streaming) {
            if (static_cast<int32_t>(millis() - nextTry) >= 0) {
                nextTry = millis() + 1250;
                esp_rtl_sdr_set_freq_correction(handle, wanted.ppm);
                const auto start = esp_rtl_sdr_start_hz(handle, iqCenter(wanted), kRates[wanted.rate]);
                // A faulted driver rejects further starts until the receiver detaches.
                status.needsUsbPowerCycle = start == ESP_RTL_SDR_ERR_FAULT ||
                    (start == ESP_RTL_SDR_ERR_NO_DEVICE && millis() - waitingSince >= 8500);
                if (start == ESP_OK) {
                    lastStart = ESP_OK;
                    status.streaming = true;
                    status.bytes = status.drops = status.errors = status.usbTimeouts = 0;
                    active = wanted;
                    ++stream;
                    esp_rtl_sdr_device_info_t info{};
                    if (esp_rtl_sdr_get_device_info(handle, &info) == ESP_OK)
                        snprintf(status.model, sizeof(status.model), "%.35s", info.product);
                    rate = kRates[active.rate];
                    esp_rtl_sdr_get_sample_rate(handle, &rate);
                    const auto gain = active.gain < 0
                        ? esp_rtl_sdr_set_tuner_gain_mode(handle, ESP_RTL_SDR_GAIN_MODE_AUTO)
                        : esp_rtl_sdr_set_tuner_gain(handle, active.gain);
                    lastIqProgress = millis();
                    watchdogSince = esp_timer_get_time();
                    nextMetrics = lastIqProgress + 1000;
                    lastRead = ESP_OK;
                    lastCenter = lastFlags = 0;
                    settling = 2 * kTransferBytes;
                    showStatus(status, gain == ESP_OK ? "Live IQ" : "Live IQ / gain unavailable", gain);
                    Serial.printf("TUNE %lu Hz IQ %lu S/s %s\n",
                                  static_cast<unsigned long>(iqCenter(active)), static_cast<unsigned long>(rate), status.model);
                } else if (start != lastStart) {
                    lastStart = start;
                    const char* message = start == ESP_RTL_SDR_ERR_NO_DEVICE ? "Waiting for RTL-SDR on USB-A"
                        : start == ESP_RTL_SDR_ERR_UNSUPPORTED_DEVICE ? "Unsupported RTL-SDR profile"
                        : "Cannot start receiver";
                    showStatus(status, message, start);
                } else xQueueOverwrite(statusQueue, &status);
            }
            vTaskDelay(pdMS_TO_TICKS(15));
            continue;
        }
        active = wanted;

        IqBlock* block;
        if (xQueueReceive(freeIq, &block, pdMS_TO_TICKS(8))) {
            esp_rtl_sdr_sample_meta_t meta;
            esp_rtl_sdr_sample_meta_default(&meta);
            size_t received = 0;
            lastRead = esp_rtl_sdr_read_ex(handle, block->data, kTransferBytes, 40, &received, &meta);
            const bool readData = lastRead == ESP_OK && received != 0;
            if (readData) {
                lastCenter = meta.center_frequency_hz;
                lastFlags = meta.flags;
            }
            if (readData && lastCenter == iqCenter(active)) {
                lastIqProgress = millis();
                if (settling) settling -= std::min<size_t>(settling, received);
                else {
                    block->settings = active;
                    block->rate = rate;
                    block->stream = stream;
                    block->epoch = meta.epoch;
                    block->sample = meta.sample_index;
                    block->sampleCount = meta.sample_count;
                    block->bytes = received;
                    xQueueSend(pendingIq, &block, 0);
                    block = nullptr;
                }
            }
            if (block) xQueueSend(freeIq, &block, 0);
            if (lastRead != ESP_OK) vTaskDelay(1);
        } else {
            // All blocks are with DSP. USB progress is checked independently below.
            lastIqProgress = millis();
        }
        const uint32_t now = millis();
        const bool iqStalled = now - lastIqProgress >= kIqStallMs;
        if (iqStalled || static_cast<int32_t>(now - nextMetrics) >= 0) {
            nextMetrics = now + 1000;
            esp_rtl_sdr_stream_stats_t counters{};
            esp_rtl_sdr_stream_stats_default(&counters);
            const auto stats = esp_rtl_sdr_get_stream_stats(handle, &counters);
            const auto usbIdleMs = (esp_timer_get_time() -
                std::max(watchdogSince, counters.last_transfer_timestamp_us)) / 1000;
            if (stats == ESP_OK) {
                status.bytes = counters.bytes_received;
                status.drops = counters.ring_overrun_blocks + counters.pull_lock_miss_blocks + counters.slot_starve_blocks;
                status.errors = counters.usb_transfer_errors;
                status.usbTimeouts = counters.usb_timeouts;
                if (usbIdleMs >= kIqStallMs) iqRestartReason = "USB IQ stalled; reconnecting";
            }
            if (iqStalled && !iqRestartReason) {
                iqRestartReason = lastRead == ESP_OK && lastCenter != iqCenter(active)
                    ? "IQ tuning metadata mismatch; reconnecting" : "IQ delivery stalled; reconnecting";
            }
            if (iqRestartReason) {
                Serial.printf("IQ STALL usb_idle_ms=%lld iq_idle_ms=%lu bytes=%llu drops=%lu "
                              "usb_errors=%lu usb_timeouts=%lu read=%s stats=%s center=%lu expected=%lu flags=%08lx\n",
                    stats == ESP_OK ? static_cast<long long>(usbIdleMs) : -1LL,
                    static_cast<unsigned long>(now - lastIqProgress), status.bytes,
                    static_cast<unsigned long>(status.drops), static_cast<unsigned long>(status.errors),
                    static_cast<unsigned long>(status.usbTimeouts), esp_rtl_sdr_err_to_name(lastRead),
                    esp_rtl_sdr_err_to_name(stats), static_cast<unsigned long>(lastCenter),
                    static_cast<unsigned long>(iqCenter(active)), static_cast<unsigned long>(lastFlags));
            }
            xQueueOverwrite(statusQueue, &status);
        }
    }
}
}

uint32_t iqCenter(const Settings& settings) { return settings.frequency + kRates[settings.rate] / 8; }
double binFrequency(const Spectrum& spectrum, int bin) {
    return spectrum.center + (static_cast<double>(bin) / spectrum.bins - 0.5) * spectrum.rate;
}

void startRadio(const Settings& settings) {
    settingsQueue = xQueueCreate(1, sizeof(Settings));
    spectrumQueue = xQueueCreate(1, sizeof(Spectrum));
    statusQueue = xQueueCreate(1, sizeof(RadioStatus));
    packetQueue = xQueueCreate(8, sizeof(Packet));
    freeIq = xQueueCreate(kIqSlots, sizeof(IqBlock*));
    pendingIq = xQueueCreate(kIqSlots, sizeof(IqBlock*));
    auto* pool = static_cast<IqBlock*>(heap_caps_aligned_alloc(alignof(IqBlock), sizeof(IqBlock) * kIqSlots,
                                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    RadioStatus status;
    if (!settingsQueue || !spectrumQueue || !statusQueue || !packetQueue || !freeIq || !pendingIq || !pool) {
        if (statusQueue) showStatus(status, "IQ queue allocation failed", ESP_ERR_NO_MEM);
        return;
    }
    if (!initDsp([](const Spectrum& s) { xQueueOverwrite(spectrumQueue, &s); },
                 [](const Packet& p) { xQueueSend(packetQueue, &p, 0); })) {
        showStatus(status, "FFT initialization failed");
        return;
    }
    for (unsigned i = 0; i < kIqSlots; ++i) {
        auto* slot = new (&pool[i]) IqBlock;
        xQueueSend(freeIq, &slot, 0);
    }
    configureRadio(settings);
    TaskHandle_t dsp = nullptr;
    if (xTaskCreatePinnedToCore(runDsp, "radio-dsp", 8192, nullptr, 2, &dsp, kDspCore) != pdPASS ||
        xTaskCreatePinnedToCore(runUsb, "radio-usb", 6144, nullptr, 4, nullptr, kUsbCore) != pdPASS) {
        if (dsp) vTaskDelete(dsp);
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
}
