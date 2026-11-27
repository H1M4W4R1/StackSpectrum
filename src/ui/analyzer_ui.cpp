#include "ui/analyzer_ui.hpp"
#include "drivers/rtl_sdr.hpp"
#include "drivers/tab5_audio.hpp"
#include "drivers/tab5_display.hpp"
#include "drivers/tab5_keyboard.hpp"
#include "firmware/decoders/ook.hpp"
#include "firmware/settings.hpp"
#include "firmware/sweep.hpp"

#include <Arduino.h>
#include <M5Unified.h>
#include <lvgl.h>
#include <esp_heap_caps.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace analyzer;

namespace {

using tab5::kWidth;
using tab5::kHeight;
using tab5::AudioOutput;
constexpr int kPlotX = 83, kPlotY = 162, kPlotW = 1167;
constexpr int kGraphBottom = 682, kWaterBottom = 704, kSplitWaterY = 536;
constexpr int kWaterRows = kGraphBottom - kPlotY;
constexpr int kWaterW = 1168; // Even width keeps the RGB565 canvas stride aligned.
constexpr uint32_t kTraceIntervalMs = 67, kWaterIntervalMs = 120;
constexpr uint32_t kInk = 0xe7f0f3, kMuted = 0x92a8b2, kLine = 0x29404b;
constexpr uint32_t kCyan = 0x48e0db, kAmber = 0xffc36a, kRed = 0xff7b82;
const char* const kDetector[] = {"Peak", "Average", "Max Hold", "Quasi-Peak*"};
const char* const kDemod[] = {"Off", "WFM", "NFM", "AM", "ASK", "OOK", "FSK", "DSB"};
const char* const kLimits[] = {"Off", "Class B", "Class A", "Class A + B"};
const char* const kViews[] = {"Spectrum", "Waterfall", "Both"};
const char* const kAudioOutputs[] = {"Mute", "Speaker", "Headphones"};

Settings config;
PacketReceiverSettings packetReceiver;
SweepSettings sweepSettings, sweepDraft;
SweepTrace sweep;
bool sweeping = false, tileObserved = false;
uint32_t tileSince = 0, lastTileFrame = 0;
uint32_t sweptFrequencies[kQuasiPeakBins];
enum class FrequencyField { Tune, Start, Stop };
FrequencyField frequencyField = FrequencyField::Tune;
DisplayView displayView;
AudioOutput lastAudioOutput = AudioOutput::Mute;
Spectrum spectrum;
RadioStatus radio;
lv_obj_t *screen, *spectrumPage, *packetPage, *graph, *waterfall, *waterNow, *waterOlder, *rangeText;
lv_obj_t *frequencyText, *radioText, *radioDot, *markerText, *frequencyUnit;
lv_obj_t *detectorText, *demodText, *clipText, *subtitleText, *freezeText, *audioOutputSelect;
lv_obj_t *shade, *overlay, *frequencyEntry, *frequencyHint, *packetText, *packetTuning, *packetStatus, *packetDot;
lv_obj_t* packetDecoder;
lv_obj_t* tickLabels[7];
uint16_t* waterPixels;
lv_image_dsc_t waterImage{};
unsigned waterHead = 0;
uint16_t heatPalette[256];
bool haveSpectrum = false, frozen = false, peakMarker = true;
bool freshFrequency = false, frequencyEdited = false;
bool packetMode = false;
int markerBin = 0, plotHeight = kGraphBottom - kPlotY;
struct TuningGesture {
    lv_obj_t* target;
    lv_point_t start;
    uint32_t frequency;
    uint32_t preview;
    uint32_t span;
    bool moved;
};
TuningGesture gesture{};
uint32_t traceTime = 0, waterTime = 0;
uint32_t saveAt = 0, uiAt = 0;
uint32_t usbResumeAt = 0, usbCooldownUntil = 0;
std::array<Packet, 12> receivedPackets{};
size_t packetNext = 0, packetCount = 0;

lv_color_t color(uint32_t hex) { return lv_color_hex(hex); }

template <typename T> unsigned index(T value) { return static_cast<unsigned>(value); }

uint8_t sweepRate() {
    return config.detector == Detector::QuasiPeak ? std::max<uint8_t>(config.rate, 1) : config.rate;
}

Settings receiverSettings() {
    Settings receiver = config;
    if (packetMode) {
        receiver.frequency = packetReceiver.frequency;
        receiver.rate = packetReceiver.rate;
        receiver.gain = packetReceiver.gain;
        receiver.ppm = packetReceiver.ppm;
        receiver.detector = Detector::Peak;
        receiver.demod = Demod::Off;
        receiver.muted = true;
    } else {
        receiver.decoder = Decoder::Off;
        if (sweeping) {
            receiver.rate = sweepRate();
            receiver.frequency = sweep.center - kRates[receiver.rate] / 8;
            receiver.muted = true;
        }
    }
    return receiver;
}

uint32_t& activeFrequency() { return packetMode ? packetReceiver.frequency : config.frequency; }
uint32_t tuningMin() { return packetMode ? kMinFrequency : sweepSettings.start; }
uint32_t tuningMax() { return packetMode ? kMaxFrequency : sweepSettings.stop; }
uint8_t& activeStep() { return packetMode ? packetReceiver.step : config.step; }
uint8_t& activeRate() { return packetMode ? packetReceiver.rate : config.rate; }
int16_t& activeGain() { return packetMode ? packetReceiver.gain : config.gain; }
int16_t& activePpm() { return packetMode ? packetReceiver.ppm : config.ppm; }

bool showsSpectrum() { return displayView != DisplayView::Waterfall || !waterPixels; }
bool showsWaterfall() { return displayView != DisplayView::Spectrum && waterPixels; }

AudioOutput audioOutput() { return config.muted ? AudioOutput::Mute : lastAudioOutput; }

lv_obj_t* plain(lv_obj_t* parent, int x, int y, int w, int h, uint32_t background = 0) {
    auto* object = lv_obj_create(parent);
    lv_obj_remove_style_all(object);
    lv_obj_set_pos(object, x, y);
    lv_obj_set_size(object, w, h);
    lv_obj_remove_flag(object, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(object, color(background), 0);
    lv_obj_set_style_bg_opa(object, LV_OPA_COVER, 0);
    return object;
}

lv_obj_t* label(lv_obj_t* parent, int x, int y, const char* text,
                const lv_font_t* font = &lv_font_montserrat_16, uint32_t tint = kInk) {
    auto* object = lv_label_create(parent);
    lv_obj_set_pos(object, x, y);
    lv_obj_set_style_text_font(object, font, 0);
    lv_obj_set_style_text_color(object, color(tint), 0);
    lv_label_set_text(object, text);
    return object;
}

using Handler = void (*)(lv_event_t*);

lv_obj_t* button(lv_obj_t* parent, int x, int y, int w, int h, const char* text,
                 Handler handler, void* data = nullptr, uint32_t tint = kInk,
                 const lv_font_t* font = &lv_font_montserrat_16) {
    auto* object = plain(parent, x, y, w, h, 0x060d11);
    lv_obj_set_style_bg_color(object, color(0x18313a), LV_STATE_PRESSED);
    lv_obj_set_style_border_width(object, 1, 0);
    lv_obj_set_style_border_color(object, color(kLine), 0);
    lv_obj_set_style_radius(object, 6, 0);
    auto* caption = label(object, 0, 0, text, font, tint);
    lv_obj_center(caption);
    lv_obj_add_event_cb(object, handler, LV_EVENT_CLICKED, data);
    return caption;
}

void line(lv_layer_t* layer, int x1, int y1, int x2, int y2, uint32_t tint, int width = 1) {
    const auto& clip = layer->_clip_area;
    if (std::max(x1, x2) + width < clip.x1 || std::min(x1, x2) - width > clip.x2 ||
        std::max(y1, y2) + width < clip.y1 || std::min(y1, y2) - width > clip.y2) return;
    lv_draw_line_dsc_t descriptor;
    lv_draw_line_dsc_init(&descriptor);
    descriptor.p1 = {x1, y1};
    descriptor.p2 = {x2, y2};
    descriptor.color = color(tint);
    descriptor.width = width;
    lv_draw_line(layer, &descriptor);
}

bool fieldUnits() { return config.calibrated && config.gain >= 0; }

int yFor(float amplitude) {
    const float top = config.reference + (fieldUnits() ? config.calibration : 0);
    return static_cast<int>(std::clamp((top - amplitude) / config.range, 0.0f, 1.0f) * (plotHeight - 1));
}

uint32_t displayedFrequency() {
    if (sweeping && !packetMode) return sweep.start + sweep.next * sweep.spacing;
    return gesture.target ? gesture.preview : activeFrequency();
}

void plotBounds(double& low, double& high) {
    if (sweeping) {
        low = sweepSettings.start;
        high = sweepSettings.stop;
    } else {
        const double rate = kRates[config.rate];
        const double center = displayedFrequency() + rate / 8;
        low = std::max<double>(sweepSettings.start, center - rate / 2);
        high = std::min<double>(sweepSettings.stop, center + rate / 2);
    }
}

struct PlotBins {
    float first, width;
};

PlotBins plotBins(const Spectrum& frame) {
    if (sweeping) return {0, static_cast<float>(frame.bins)};
    double low, high;
    plotBounds(low, high);
    const double binsPerHz = static_cast<double>(frame.bins) / frame.rate;
    return {static_cast<float>((low - frame.center) * binsPerHz + frame.bins / 2),
            static_cast<float>((high - low) * binsPerHz)};
}

void drawLimit(lv_layer_t* layer, int left, int top, double low, double high, int base, uint32_t tint) {
    const auto xFor = [&](double hz) {
        return left + static_cast<int>((hz - low) / (high - low) * (kPlotW - 1));
    };
    constexpr double edge = 230e6;
    const int firstY = top + yFor(base);
    const int secondY = top + yFor(base + 7);
    if (low < edge && high >= 30e6)
        line(layer, xFor(std::max(low, 30e6)), firstY, xFor(std::min(high, edge)), firstY, tint, 2);
    if (high > edge && low <= 1000e6)
        line(layer, xFor(std::max(low, edge)), secondY, xFor(std::min(high, 1000e6)), secondY, tint, 2);
    if (low < edge && high > edge) line(layer, xFor(edge), firstY, xFor(edge), secondY, tint, 2);
}

void drawGraph(lv_event_t* event) {
    lv_area_t box;
    lv_obj_get_coords(graph, &box);
    auto* layer = lv_event_get_layer(event);
    for (int i = 0; i < 7; ++i) {
        const int x = box.x1 + i * (kPlotW - 1) / 6;
        line(layer, x, box.y1, x, box.y2, kLine);
    }
    for (int i = 0; i <= 4; ++i) {
        const int y = box.y1 + i * (plotHeight - 1) / 4;
        line(layer, box.x1, y, box.x2, y, kLine);
    }
    double low, high;
    plotBounds(low, high);
    if (!sweeping) {
        const int tuneX = box.x1 + (displayedFrequency() - low) * (kPlotW - 1) / (high - low);
        line(layer, tuneX, box.y1, tuneX, box.y2, 0x28555c);
    }
    if (fieldUnits() && config.limits != Limit::Off) {
        if (config.limits == Limit::ClassA || config.limits == Limit::Both)
            drawLimit(layer, box.x1, box.y1, low, high, 40, kAmber);
        if (config.limits == Limit::ClassB || config.limits == Limit::Both)
            drawLimit(layer, box.x1, box.y1, low, high, 30, kRed);
    }
    if (!haveSpectrum) return;
    const float offset = fieldUnits() ? config.calibration : 0;
    const auto bins = plotBins(spectrum);
    const float pixelsPerBin = (kPlotW - 1) / bins.width;
    const auto xFor = [&](int bin) { return box.x1 + static_cast<int>((bin - bins.first) * pixelsPerBin); };
    const int first = std::clamp(static_cast<int>(std::floor(bins.first)), 0, spectrum.bins - 1);
    const int last = std::clamp(static_cast<int>(std::ceil(bins.first + bins.width)), first, spectrum.bins - 1);
    int previousX = xFor(first), previousY = box.y1 + yFor(spectrum.db[first] + offset);
    for (int i = first + 1; i <= last; ++i) {
        const int x = xFor(i);
        const int y = box.y1 + yFor(spectrum.db[i] + offset);
        line(layer, previousX, previousY, x, y, kCyan);
        previousX = x;
        previousY = y;
    }
    const int markerX = xFor(markerBin);
    const int markerY = box.y1 + yFor(spectrum.db[markerBin] + offset);
    line(layer, markerX, markerY - 5, markerX, markerY + 5, kAmber, 2);
    line(layer, markerX - 5, markerY, markerX + 5, markerY, kAmber, 2);
}

void updateFrequencyTicks() {
    double low, high;
    plotBounds(low, high);
    for (int i = 0; i <= 6; ++i) {
        char text[24];
        snprintf(text, sizeof(text), "%.2f", (low + i / 6.0 * (high - low)) / 1e6);
        lv_label_set_text(tickLabels[i], text);
    }
}

void updateSweepProgress() {
    char text[100];
    const auto current = static_cast<unsigned long>(sweep.next / sweep.pointsPerTile + 1);
    const auto total = static_cast<unsigned long>((sweep.points - 1) / sweep.pointsPerTile + 1);
    snprintf(text, sizeof(text), "SWEEP  %.2f to %.2f MHz  |  %lu/%lu  |  %s",
             sweepSettings.start / 1e6, sweepSettings.stop / 1e6, current, total,
             fieldUnits() ? "dBuV/m estimated" : "dBFS");
    lv_label_set_text(subtitleText, text);
}

void updateScales() {
    updateFrequencyTicks();
    const int offset = fieldUnits() ? config.calibration : 0;
    for (int i = 0; i <= 4; ++i) {
        lv_label_set_text_fmt(lv_obj_get_child(rangeText, i), "%d",
                              config.reference + offset - i * config.range / 4);
    }
    if (sweeping) {
        updateSweepProgress();
    } else if (config.limits != Limit::Off && !fieldUnits()) {
        lv_label_set_text(subtitleText, "Set fixed gain and a field calibration offset to show CISPR 32 limits.");
    } else if (config.limits != Limit::Off) {
        lv_label_set_text_fmt(subtitleText, "CISPR 32 %s / 10 m / 30-1000 MHz   |   dBuV/m estimated",
                              kLimits[index(config.limits)]);
    } else {
        double low, high;
        plotBounds(low, high);
        lv_label_set_text_fmt(subtitleText, "SPAN  %lu kHz     |     %s",
            static_cast<unsigned long>(std::lround((high - low) / 1000)), fieldUnits() ? "dBuV/m estimated" : "dBFS");
    }
}

double markerFrequency(int bin) {
    return sweeping ? sweptFrequencies[bin] : binFrequency(spectrum, bin);
}

void updateMarker() {
    if (!haveSpectrum) {
        lv_label_set_text(markerText, "");
        return;
    }
    const auto bins = plotBins(spectrum);
    const int first = std::clamp(static_cast<int>(std::ceil(bins.first)), 0, spectrum.bins - 1);
    const int last = std::clamp(static_cast<int>(std::floor(bins.first + bins.width)), first, spectrum.bins - 1);
    if (peakMarker) {
        markerBin = spectrum.peak;
        if (markerBin < first || markerBin > last)
            markerBin = std::max_element(spectrum.db + first, spectrum.db + last + 1) - spectrum.db;
    } else {
        markerBin = std::clamp(markerBin, first, last);
    }
    char text[75];
    const float level = spectrum.db[markerBin] + (fieldUnits() ? config.calibration : 0);
    snprintf(text, sizeof(text), "%s   %.2f MHz    %+.1f %s", peakMarker ? "PEAK" : "MKR",
             markerFrequency(markerBin) / 1e6, level, fieldUnits() ? "dBuV/m" : "dBFS");
    lv_label_set_text(markerText, text);
}

void updateFrequency() {
    char text[36];
    snprintf(text, sizeof(text), "%.2f MHz", displayedFrequency() / 1e6);
    lv_label_set_text(packetMode ? packetTuning : frequencyText, text);
}

void updateHeader() {
    updateFrequency();
    if (!packetMode) updateScales();
    lv_label_set_text(detectorText, kDetector[index(config.detector)]);
    lv_label_set_text(demodText, sweeping ? "Audio paused" : kDemod[index(config.demod)]);
    lv_dropdown_set_selected(packetDecoder, config.decoder == Decoder::LoRa ? 1 : 0);
}

void clearTrace() {
    haveSpectrum = false;
    if (waterPixels) {
        memset(waterPixels, 0, 2 * kWaterW * kWaterRows * sizeof(uint16_t));
        waterImage.data = reinterpret_cast<const uint8_t*>(waterPixels);
        waterHead = 0;
    }
    lv_obj_invalidate(graph);
    lv_obj_invalidate(waterfall);
    updateMarker();
    lv_label_set_text(clipText, "");
}

void beginSweepPass() {
    const bool qp = config.detector == Detector::QuasiPeak;
    sweep.begin(sweepSettings, kRates[sweepRate()], qp ? kQuasiPeakBins : kBins);
    tileObserved = false;
}

void apply(bool newTrace = true, bool receiverChange = true) {
    if (newTrace) {
        ++config.generation;
        if (sweeping) beginSweepPass();
        frozen = false;
        lv_label_set_text(freezeText, "Freeze");
        clearTrace();
    }
    if (receiverChange) {
        const Settings receiver = receiverSettings();
        const auto output = receiver.muted || receiver.demod == Demod::Off ? AudioOutput::Mute : audioOutput();
        tab5::configureAudio(output, receiver.volume);
        configureRadio(receiver);
    }
    updateHeader();
    saveAt = millis() + 1000;
}

void tune(int64_t hz) {
    hz = std::clamp<int64_t>(hz, tuningMin(), tuningMax());
    uint32_t& frequency = activeFrequency();
    if (hz == frequency && (!sweeping || packetMode)) return;
    if (!packetMode) sweeping = false;
    frequency = hz;
    peakMarker = true;
    apply();
}

void nudge(int units) {
    tune(activeFrequency() + units * static_cast<int64_t>(kSteps[activeStep()]));
}

void fitFixedRange() {
    const auto rate = kRates[config.rate];
    const auto low = std::max(sweepSettings.start, sweepSettings.stop - 5 * rate / 8);
    const auto high = std::min(sweepSettings.stop, sweepSettings.start + 3 * rate / 8);
    config.frequency = low <= high ? std::clamp(config.frequency, low, high)
                                  : std::clamp(config.frequency, sweepSettings.start, sweepSettings.stop);
}

void setAudioOutput(AudioOutput selected) {
    if (packetMode) return;
    config.muted = selected == AudioOutput::Mute;
    if (!config.muted) lastAudioOutput = selected;
    if (audioOutputSelect) lv_dropdown_set_selected(audioOutputSelect, index(selected));
    apply(false);
}

void unmuteAudio() {
    if (lastAudioOutput == AudioOutput::Mute) {
        lastAudioOutput = tab5::headphonesPresent() ? AudioOutput::Headphones : AudioOutput::Speaker;
    }
    setAudioOutput(lastAudioOutput);
}

void toggleAudio() {
    if (packetMode) return;
    if (config.muted) unmuteAudio();
    else setAudioOutput(AudioOutput::Mute);
}

void closeOverlay() {
    if (shade) lv_obj_delete(shade);
    shade = overlay = frequencyEntry = frequencyHint = audioOutputSelect = nullptr;
}

void panel(const char* title, int x, int y, int width, int height,
           const char* closeText = "Close", Handler close = [](lv_event_t*) { closeOverlay(); }) {
    closeOverlay();
    if (lv_dropdown_is_open(packetDecoder)) lv_dropdown_close(packetDecoder);
    if (gesture.target) {
        gesture = {};
        updateFrequency();
        if (!packetMode) updateFrequencyTicks();
    }
    shade = plain(screen, 0, 0, kWidth, kHeight);
    lv_obj_set_style_bg_opa(shade, LV_OPA_70, 0);
    overlay = plain(shade, x, y, width, height);
    lv_obj_set_style_border_width(overlay, 1, 0);
    lv_obj_set_style_border_color(overlay, color(kLine), 0);
    lv_obj_set_style_radius(overlay, 8, 0);
    label(overlay, 26, 24, title, &lv_font_montserrat_36);
    button(overlay, width - 134, 25, 106, 44, closeText, close);
}

void showSweepSettings();

void enterFrequency() {
    if (!frequencyEntry) return;
    const char* text = lv_textarea_get_text(frequencyEntry);
    const bool tuning = frequencyField == FrequencyField::Tune;
    if (tuning && !frequencyEdited) {
        closeOverlay();
        return;
    }
    const auto low = tuning ? tuningMin() : kMinFrequency;
    const auto high = tuning ? tuningMax() : kMaxFrequency;
    char* end;
    const double mhz = strtod(text, &end);
    const char* decimal = strchr(text, '.');
    if (*end || end == text || !std::isfinite(mhz) || mhz < low / 1e6 || mhz > high / 1e6 ||
        (!tuning && decimal && strlen(decimal + 1) > 2)) {
        char error[88];
        snprintf(error, sizeof(error), tuning ? "Enter %.2f to %.2f MHz." : "Enter %.2f to %.2f MHz with up to 2 decimals.",
                 low / 1e6, high / 1e6);
        lv_label_set_text(frequencyHint, error);
        return;
    }
    const auto hz = static_cast<uint32_t>(llround(mhz * 1e6));
    if (tuning) {
        closeOverlay();
        tune(hz);
    } else {
        (frequencyField == FrequencyField::Start ? sweepDraft.start : sweepDraft.stop) = hz;
        showSweepSettings();
    }
}

void appendFrequencyDigit(char digit) {
    if (freshFrequency) lv_textarea_set_text(frequencyEntry, "");
    freshFrequency = false;
    frequencyEdited = true;
    lv_textarea_add_char(frequencyEntry, digit);
}

void backspaceFrequency() {
    freshFrequency = false;
    frequencyEdited = true;
    lv_textarea_delete_char(frequencyEntry);
}

void showFrequency(FrequencyField field = FrequencyField::Tune) {
    const bool tuning = field == FrequencyField::Tune;
    panel(tuning ? "Tune frequency" : field == FrequencyField::Start ? "Start frequency" : "Stop frequency",
          365, 104, 550, 520, tuning ? "Close" : "Back",
          tuning ? +[](lv_event_t*) { closeOverlay(); } : +[](lv_event_t*) { showSweepSettings(); });
    frequencyField = field;
    char hint[80];
    snprintf(hint, sizeof(hint), "%.2f to %.2f MHz", (tuning ? tuningMin() : kMinFrequency) / 1e6,
             (tuning ? tuningMax() : kMaxFrequency) / 1e6);
    frequencyHint = label(overlay, 27, 80, hint, &lv_font_montserrat_16, kMuted);
    frequencyEntry = lv_textarea_create(overlay);
    lv_obj_set_pos(frequencyEntry, 26, 109);
    lv_obj_set_size(frequencyEntry, 497, 63);
    lv_obj_set_style_text_font(frequencyEntry, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(frequencyEntry, color(kInk), 0);
    lv_obj_set_style_bg_color(frequencyEntry, color(0x071218), 0);
    lv_obj_set_style_border_color(frequencyEntry, color(kLine), 0);
    lv_textarea_set_one_line(frequencyEntry, true);
    lv_textarea_set_accepted_chars(frequencyEntry, "0123456789.");
    lv_textarea_set_max_length(frequencyEntry, tuning ? 11 : 7);
    char text[20];
    const auto hz = tuning ? activeFrequency() : field == FrequencyField::Start ? sweepDraft.start : sweepDraft.stop;
    snprintf(text, sizeof(text), "%.2f", hz / 1e6);
    lv_textarea_set_text(frequencyEntry, text);
    freshFrequency = true;
    frequencyEdited = false;
    lv_obj_add_event_cb(frequencyEntry, [](lv_event_t*) { freshFrequency = false; }, LV_EVENT_CLICKED, nullptr);
    static constexpr const char* keys[] = {"1","2","3","4","5","6","7","8","9",".","0","Back"};
    for (int i = 0; i < 12; ++i) {
        button(overlay, 26 + (i % 3) * 169, 186 + (i / 3) * 62, 159, 52, keys[i],
            [](lv_event_t* event) {
                const auto* key = static_cast<const char*>(lv_event_get_user_data(event));
                if (*key == 'B') backspaceFrequency();
                else appendFrequencyDigit(*key);
            }, const_cast<char*>(keys[i]));
    }
    button(overlay, 26, 447, 158, 48, "Clear", [](lv_event_t*) {
        frequencyEdited = true;
        lv_textarea_set_text(frequencyEntry, "");
    });
    button(overlay, 195, 447, 328, 48, "Apply frequency", [](lv_event_t*) { enterFrequency(); }, nullptr, kCyan);
}

void showSweepSettings() {
    panel("Frequency range & sweep", 280, 130, 720, 460);
    label(overlay, 26, 92, "Start frequency", &lv_font_montserrat_16, kMuted);
    label(overlay, 370, 92, "Stop frequency", &lv_font_montserrat_16, kMuted);
    char text[24];
    snprintf(text, sizeof(text), "%.2f MHz", sweepDraft.start / 1e6);
    button(overlay, 26, 119, 324, 55, text, [](lv_event_t*) { showFrequency(FrequencyField::Start); },
           nullptr, kInk, &lv_font_montserrat_24);
    snprintf(text, sizeof(text), "%.2f MHz", sweepDraft.stop / 1e6);
    button(overlay, 370, 119, 324, 55, text, [](lv_event_t*) { showFrequency(FrequencyField::Stop); },
           nullptr, kInk, &lv_font_montserrat_24);
    label(overlay, 26, 200, "Dwell per tuner step", &lv_font_montserrat_16, kMuted);
    auto* dwell = label(overlay, 100, 235, "", &lv_font_montserrat_24);
    lv_label_set_text_fmt(dwell, "%lu ms", static_cast<unsigned long>(sweepDraft.dwellMs));
    auto adjustDwell = [](lv_event_t* event) {
        auto* text = static_cast<lv_obj_t*>(lv_event_get_user_data(event));
        const int change = lv_obj_get_x(lv_event_get_target_obj(event)) < lv_obj_get_x(text) ? -100 : 100;
        sweepDraft.dwellMs = std::clamp<int>(static_cast<int>(sweepDraft.dwellMs) + change,
                                            kMinSweepDwell, kMaxSweepDwell);
        lv_label_set_text_fmt(text, "%lu ms", static_cast<unsigned long>(sweepDraft.dwellMs));
    };
    button(overlay, 26, 225, 55, 49, "-", adjustDwell, dwell);
    button(overlay, 241, 225, 55, 49, "+", adjustDwell, dwell);
    frequencyHint = label(overlay, 26, 310, "Quasi-Peak sweep uses at least 500 ms and 1.024 MS/s.",
                          &lv_font_montserrat_16, kMuted);
    auto commit = [](lv_event_t* event) {
        if (sweepDraft.start >= sweepDraft.stop) {
            lv_label_set_text(frequencyHint, "Start frequency must be lower than stop frequency.");
            return;
        }
        sweepSettings = sweepDraft;
        fitFixedRange();
        sweeping = lv_event_get_user_data(event) != nullptr;
        peakMarker = true;
        closeOverlay();
        apply();
    };
    button(overlay, 26, 377, 245, 53, "Apply fixed range", commit, nullptr, kInk, &lv_font_montserrat_20);
    button(overlay, 449, 377, 245, 53, sweeping ? "Restart sweep" : "Start sweep", commit,
           &sweepDraft, kCyan, &lv_font_montserrat_20);
    if (sweeping) {
        button(overlay, 282, 377, 155, 53, "Stop sweep", [](lv_event_t*) {
            sweeping = false;
            closeOverlay();
            apply();
        }, nullptr, kInk, &lv_font_montserrat_20);
    }
}

void tuneByTouch(lv_event_t* event) {
    const auto code = lv_event_get_code(event);
    auto* target = lv_event_get_current_target_obj(event);
    const bool fromGraph = target == graph;
    lv_point_t point{};
    lv_indev_get_point(lv_indev_active(), &point);
    if (code == LV_EVENT_PRESSED) {
        uint32_t span = 0;
        if (fromGraph) {
            double low, high;
            plotBounds(low, high);
            span = high - low;
        }
        gesture = {target, point, activeFrequency(), activeFrequency(), span, false};
        return;
    }
    if (gesture.target != target) return;
    if (code == LV_EVENT_PRESSING) {
        const int dx = point.x - gesture.start.x;
        const int dy = point.y - gesture.start.y;
        gesture.moved |= std::abs(dx) >= 10 || std::abs(dy) >= 10;
        if (!gesture.moved) return;
        if (sweeping && !packetMode) return;
        const int64_t change = fromGraph ? -static_cast<int64_t>(dx) * gesture.span / (kPlotW - 1)
            : static_cast<int64_t>(std::lround(dx / 20.0)) * kSteps[activeStep()];
        const auto preview = std::clamp<int64_t>(gesture.frequency + change, tuningMin(), tuningMax());
        if (gesture.preview != preview) {
            gesture.preview = preview;
            updateFrequency();
            if (!packetMode) {
                updateFrequencyTicks();
                lv_obj_invalidate(graph);
            }
        }
        return;
    }
    if (code == LV_EVENT_LONG_PRESSED) {
        if (!fromGraph && !gesture.moved) {
            gesture = {};
            lv_indev_wait_release(lv_indev_active());
            showFrequency();
        }
        return;
    }
    const auto completed = gesture;
    gesture = {};
    if (code == LV_EVENT_RELEASED && completed.preview != completed.frequency) {
        tune(completed.preview);
        return;
    }
    if (code == LV_EVENT_RELEASED && fromGraph && !completed.moved && haveSpectrum) {
        const auto bins = plotBins(spectrum);
        markerBin = std::clamp<int>(bins.first + (completed.start.x - kPlotX) * bins.width / (kPlotW - 1),
                                    0, spectrum.bins - 1);
        peakMarker = false;
        updateMarker();
    }
    updateFrequency();
    if (!packetMode) {
        updateFrequencyTicks();
        lv_obj_invalidate(graph);
    }
}

void enableTouchTuning(lv_obj_t* object) {
    lv_obj_add_flag(object, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(object, LV_OBJ_FLAG_PRESS_LOCK);
    for (const auto event : {LV_EVENT_PRESSED, LV_EVENT_PRESSING, LV_EVENT_RELEASED,
                             LV_EVENT_PRESS_LOST, LV_EVENT_LONG_PRESSED}) {
        lv_obj_add_event_cb(object, tuneByTouch, event, nullptr);
    }
}

void styleDropdown(lv_obj_t* object) {
    lv_obj_set_style_bg_color(object, color(0x061014), 0);
    lv_obj_set_style_border_color(object, color(kLine), 0);
    lv_obj_set_style_text_color(object, color(kInk), 0);
    auto* list = lv_dropdown_get_list(object);
    lv_obj_set_style_bg_color(list, color(0x081419), 0);
    lv_obj_set_style_border_color(list, color(kLine), 0);
    lv_obj_set_style_text_color(list, color(kInk), 0);
    lv_obj_set_style_bg_color(list, color(0x183139), static_cast<lv_style_selector_t>(LV_PART_SELECTED) | LV_STATE_CHECKED);
}

enum class Option : uintptr_t { Rate, Step, Gain, Detector, Demod, Decoder, Limits,
    Reference, Range, Ppm, Volume, Brightness, Squelch, Slicer, Offset, Calibrated, View, AudioOutput, LoRaSf, LoRaBw, OokBits };
constexpr int kGains[] = {-1, 0, 90, 190, 280, 370, 490};
struct OptionChange { Option option; int value; bool pending; };
OptionChange optionChange{};

void requestOption(Option option, int value) { optionChange = {option, value, true}; }

void layoutPlots() {
    const bool spectrumVisible = showsSpectrum(), waterfallVisible = showsWaterfall();
    const bool split = spectrumVisible && waterfallVisible;
    const int waterY = split ? kSplitWaterY : kPlotY;
    const int waterBottom = split ? kWaterBottom : kGraphBottom;
    const int ticksY = split ? kSplitWaterY - 24 : kGraphBottom + 11;
    plotHeight = (split ? kSplitWaterY - 38 : kGraphBottom) - kPlotY;
    lv_obj_set_height(graph, plotHeight);
    lv_obj_set_height(rangeText, plotHeight + 24);
    for (int i = 0; i <= 4; ++i) lv_obj_set_y(lv_obj_get_child(rangeText, i), i * (plotHeight - 1) / 4);
    for (auto* tick : tickLabels) lv_obj_set_y(tick, ticksY);
    lv_obj_set_y(frequencyUnit, ticksY);
    lv_obj_set_flag(graph, LV_OBJ_FLAG_HIDDEN, !spectrumVisible);
    lv_obj_set_flag(rangeText, LV_OBJ_FLAG_HIDDEN, !spectrumVisible);
    for (auto* object : {waterfall, waterNow, waterOlder}) lv_obj_set_flag(object, LV_OBJ_FLAG_HIDDEN, !waterfallVisible);
    if (waterfallVisible) {
        lv_obj_set_y(waterfall, waterY);
        lv_obj_set_y(waterNow, waterY + 4);
        lv_obj_set_y(waterOlder, waterBottom - 23);
        waterImage.header.h = waterBottom - waterY;
        waterImage.data_size = kWaterW * waterImage.header.h * sizeof(uint16_t);
        lv_image_cache_drop(&waterImage);
        lv_image_set_src(waterfall, &waterImage);
    }
}

void changeOption(Option option, int value) {
    bool reset = false;
    switch (option) {
        case Option::Rate:
            activeRate() = value;
            if (!packetMode) fitFixedRange();
            reset = true;
            break;
        case Option::Step: activeStep() = value; break;
        case Option::Gain: activeGain() = kGains[value]; reset = true; break;
        case Option::Detector:
            if (index(config.detector) == static_cast<unsigned>(value)) return;
            config.detector = static_cast<Detector>(value);
            peakMarker = true;
            reset = true;
            break;
        case Option::Demod: config.demod = static_cast<Demod>(value); reset = true; break;
        case Option::Decoder:
            if (index(config.decoder) == static_cast<unsigned>(value)) return;
            config.decoder = static_cast<Decoder>(value);
            reset = true;
            break;
        case Option::Limits: config.limits = static_cast<Limit>(value); break;
        case Option::Reference: config.reference = value; break;
        case Option::Range: config.range = value; break;
        case Option::Ppm: activePpm() = value; reset = true; break;
        case Option::Volume: config.volume = value; break;
        case Option::Brightness: config.brightness = value; tab5::setBacklight(config.brightness); break;
        case Option::Squelch: config.squelch = value; reset = true; break;
        case Option::Slicer: config.slicer = value; reset = true; break;
        case Option::OokBits: config.ookBits = value ? kOokMinBits + value - 1 : 0; reset = true; break;
        case Option::Offset: config.calibration = value; break;
        case Option::Calibrated: config.calibrated = value; break;
        case Option::View:
            displayView = static_cast<DisplayView>(value);
            layoutPlots();
            saveAt = millis() + 1000;
            return;
        case Option::AudioOutput: setAudioOutput(static_cast<AudioOutput>(value)); return;
        case Option::LoRaSf: config.loraSf = value + 7; reset = true; break;
        case Option::LoRaBw: config.loraBandwidth = value; reset = true; break;
    }
    apply(reset, reset || option == Option::Volume);
    if (!packetMode) {
        updateMarker();
        lv_obj_invalidate(graph);
    }
}

lv_obj_t* createDropdown(lv_obj_t* parent, const char* options, unsigned selected, Option option) {
    auto* object = lv_dropdown_create(parent);
    lv_dropdown_set_options(object, options);
    lv_dropdown_set_selected(object, selected);
    styleDropdown(object);
    lv_obj_add_event_cb(object, [](lv_event_t* event) {
        auto* object = lv_event_get_target_obj(event);
        const auto id = static_cast<Option>(reinterpret_cast<uintptr_t>(lv_event_get_user_data(event)));
        const int selected = lv_dropdown_get_selected(object);
        requestOption(id, id == Option::Decoder ? selected + index(Decoder::FixedCode) : selected);
    }, LV_EVENT_VALUE_CHANGED, reinterpret_cast<void*>(index(option)));
    return object;
}

lv_obj_t* dropdown(int x, int y, const char* title, const char* options, unsigned selected, Option option) {
    label(overlay, x, y, title, &lv_font_montserrat_16, kMuted);
    auto* object = createDropdown(overlay, options, selected, option);
    lv_obj_set_pos(object, x, y + 23);
    lv_obj_set_size(object, 350, 39);
    return object;
}

struct Numeric {
    Option option;
    int low, high, step;
    int value;
    lv_obj_t* label;
};
Numeric numericControls[8];
size_t numericCount;

void number(int x, int y, const char* title, int value, int low, int high, int step, Option option) {
    label(overlay, x, y, title, &lv_font_montserrat_16, kMuted);
    auto* field = plain(overlay, x + 49, y + 24, 252, 37, 0x061014);
    auto* text = label(field, 0, 0, "", &lv_font_montserrat_20);
    lv_obj_center(text);
    lv_label_set_text_fmt(text, "%d", value);
    auto* control = &numericControls[numericCount++];
    *control = {option, low, high, step, value, text};
    auto handler = [](lv_event_t* event) {
        auto* n = static_cast<Numeric*>(lv_event_get_user_data(event));
        auto* object = lv_event_get_target_obj(event);
        const bool increase = lv_obj_get_x(object) > lv_obj_get_x(lv_obj_get_parent(n->label));
        n->value = std::clamp(n->value + (increase ? n->step : -n->step), n->low, n->high);
        lv_label_set_text_fmt(n->label, "%d", n->value);
        requestOption(n->option, n->value);
    };
    button(overlay, x, y + 23, 43, 39, "-", handler, control);
    button(overlay, x + 307, y + 23, 43, 39, "+", handler, control);
}

void receiverControls() {
    int gain = 0;
    for (size_t i = 0; i < std::size(kGains); ++i) if (kGains[i] == activeGain()) gain = i;
    dropdown(26, 93, "Sample rate / span", "256 kS/s\n1.024 MS/s\n2.048 MS/s", activeRate(), Option::Rate);
    dropdown(26, 171, "Tuning step", "1 kHz\n5 kHz\n12.5 kHz\n25 kHz\n100 kHz\n1 MHz", activeStep(), Option::Step);
    dropdown(26, 249, "Tuner gain", "Auto\n0 dB\n9 dB\n19 dB\n28 dB\n37 dB\n49 dB", gain, Option::Gain);
    number(26, 327, "Frequency correction (ppm)", activePpm(), -200, 200, 1, Option::Ppm);
}

void showSettings() {
    numericCount = 0;
    if (packetMode) {
        const bool lora = config.decoder == Decoder::LoRa;
        panel(lora ? "LoRa settings" : "OOK settings", 235, 134, 810, 452);
        receiverControls();
        if (lora) {
            dropdown(428, 93, "Spreading factor", "SF7\nSF8\nSF9\nSF10\nSF11\nSF12", config.loraSf - 7, Option::LoRaSf);
            dropdown(428, 171, "Bandwidth", "62.5 kHz\n125 kHz\n250 kHz", config.loraBandwidth, Option::LoRaBw);
            label(overlay, 428, 249, "Explicit header\n250 kHz requires 1.024 MS/s or higher.", &lv_font_montserrat_16, kMuted);
        } else {
            number(428, 93, "OOK threshold (%)", config.slicer, 10, 90, 5, Option::Slicer);
            char bitOptions[sizeof("Auto") + 3 * (kOokMaxBits - kOokMinBits + 1)] = "Auto";
            size_t length = sizeof("Auto") - 1;
            for (unsigned bits = kOokMinBits; bits <= kOokMaxBits; ++bits) {
                length += snprintf(bitOptions + length, sizeof(bitOptions) - length, "\n%u", bits);
            }
            const unsigned selected = config.ookBits ? config.ookBits - kOokMinBits + 1 : 0;
            auto* width = dropdown(428, 171, "Frame width (bits)", bitOptions, selected, Option::OokBits);
            lv_obj_set_style_max_height(lv_dropdown_get_list(width), 260, LV_PART_MAIN);
        }
        return;
    }
    panel("Spectrum settings", 35, 44, 1210, 632);
    receiverControls();
    dropdown(26, 405, "Detector", "Peak\nAverage\nMax Hold\nQuasi-Peak approx.", index(config.detector), Option::Detector);
    dropdown(26, 483, "Demodulation", "Off\nWFM\nNFM\nAM\nASK\nOOK\nFSK\nDSB product", index(config.demod), Option::Demod);

    dropdown(430, 93, "CISPR 32 radiated / 10 m", "Off\nClass B\nClass A\nClass A and B", index(config.limits), Option::Limits);
    dropdown(430, 171, "Field calibration", "Off (dBFS)\nManual offset (dBuV/m estimate)", config.calibrated, Option::Calibrated);
    number(430, 249, "Field calibration offset (dB)", config.calibration, -30, 180, 1, Option::Offset);
    number(430, 327, "Reference level (dBFS)", config.reference, -85, 0, 5, Option::Reference);
    number(430, 405, "Vertical range (dB)", config.range, 30, 120, 10, Option::Range);
    if (waterPixels) dropdown(834, 93, "Display view", "Spectrum\nWaterfall\nBoth", index(displayView), Option::View);
    audioOutputSelect = dropdown(834, 171, "Audio output", "Mute\nSpeaker\nHeadphones", index(audioOutput()), Option::AudioOutput);
    number(834, 249, "Audio volume (%)", config.volume, 0, 100, 5, Option::Volume);
    number(834, 327, "Audio squelch (dBFS)", config.squelch, -100, -20, 5, Option::Squelch);
    number(834, 405, "Backlight (0-255)", config.brightness, 25, 255, 15, Option::Brightness);
    label(overlay, 26, 574, "* Quasi-Peak uses a 120 kHz FFT window approximation. Use an external reference for field calibration.",
          &lv_font_montserrat_16, kMuted);
}

void updatePacketLog() {
    char lines[1800]{};
    size_t start = 0;
    for (size_t i = 0; i < packetCount; ++i) {
        const auto& p = receivedPackets[(packetNext + receivedPackets.size() - 1 - i) % receivedPackets.size()];
        start += snprintf(lines + start, sizeof(lines) - start, "%.2f MHz    %s%s", p.frequency / 1e6, p.text,
                          i + 1 < packetCount ? "\n" : "");
        if (start >= sizeof(lines) - 1) break;
    }
    lv_label_set_text(packetText, packetCount ? lines : "No packets received.");
}

uint32_t radioIndicator() { return usbResumeAt ? kRed : radio.streaming ? kCyan : kAmber; }

void updateStatus() {
    auto* status = packetMode ? packetStatus : radioText;
    auto* dot = packetMode ? packetDot : radioDot;
    lv_label_set_text_fmt(status, "%s%s%s", radio.text, *radio.model ? "  /  " : "", radio.model);
    lv_obj_set_style_bg_color(dot, color(radioIndicator()), 0);
}

void setPacketMode(bool enabled) {
    if (packetMode == enabled) return;
    closeOverlay();
    if (lv_dropdown_is_open(packetDecoder)) lv_dropdown_close(packetDecoder);
    gesture = {};
    packetMode = enabled;
    if (enabled && config.decoder == Decoder::Off) config.decoder = Decoder::FixedCode;
    lv_obj_set_flag(spectrumPage, LV_OBJ_FLAG_HIDDEN, enabled);
    lv_obj_set_flag(packetPage, LV_OBJ_FLAG_HIDDEN, !enabled);
    apply();
    updateStatus();
}

void buildPageHeader(lv_obj_t* page, const char* title, const char* otherMode,
                     lv_obj_t*& dot, lv_obj_t*& status, lv_obj_t*& frequency) {
    label(page, 28, 20, title, &lv_font_montserrat_16, kMuted);
    dot = plain(page, 266, 25, 8, 8, kAmber);
    lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
    status = label(page, 283, 20, "", &lv_font_montserrat_16, kMuted);
    lv_obj_set_width(status, 718);
    lv_label_set_long_mode(status, LV_LABEL_LONG_DOT);
    button(page, 1044, 14, 134, 46, otherMode, [](lv_event_t*) { setPacketMode(!packetMode); },
           nullptr, kCyan, &lv_font_montserrat_20);
    button(page, 1190, 14, 60, 46, LV_SYMBOL_SETTINGS, [](lv_event_t*) { showSettings(); },
           nullptr, kInk, &lv_font_montserrat_24);
    auto* tuning = plain(page, 28, 52, 455, 68);
    frequency = label(tuning, 0, 5, "", &lv_font_montserrat_48);
    enableTouchTuning(tuning);
}

void buildPacketPage() {
    packetPage = plain(screen, 0, 0, kWidth, kHeight);
    lv_obj_add_flag(packetPage, LV_OBJ_FLAG_HIDDEN);
    buildPageHeader(packetPage, "RF PACKETS", "Spectrum", packetDot, packetStatus, packetTuning);
    packetDecoder = createDropdown(packetPage, "OOK\nLoRa", config.decoder == Decoder::LoRa, Option::Decoder);
    lv_obj_set_size(packetDecoder, 206, 56);
    lv_obj_align(packetDecoder, LV_ALIGN_TOP_RIGHT, -30, 66);
    lv_obj_set_style_text_font(packetDecoder, &lv_font_montserrat_24, LV_PART_MAIN);
    label(packetPage, 28, 140, "Receiver presets", &lv_font_montserrat_16, kMuted);
    static uint32_t presets[] = {315000000, 433920000, 868100000, 915000000};
    static const char* const captions[] = {"315.00 MHz", "433.92 MHz", "868.10 MHz", "915.00 MHz"};
    for (int i = 0; i < 4; ++i) {
        button(packetPage, 28 + i * 164, 167, 152, 48, captions[i], [](lv_event_t* event) {
            const uint32_t hz = *static_cast<const uint32_t*>(lv_event_get_user_data(event));
            const Decoder decoder = hz < 500000000 ? Decoder::FixedCode : Decoder::LoRa;
            if (config.decoder == decoder && packetReceiver.frequency == hz) return;
            config.decoder = decoder;
            packetReceiver.frequency = hz;
            apply();
        }, &presets[i], kInk, &lv_font_montserrat_20);
    }
    auto* log = plain(packetPage, 28, 236, 1222, 463, 0x060d11);
    label(log, 20, 24, "Received packets", &lv_font_montserrat_24);
    button(log, 1032, 14, 170, 46, "Clear packets", [](lv_event_t*) {
        packetCount = 0;
        updatePacketLog();
    }, nullptr, kInk, &lv_font_montserrat_20);
    plain(log, 20, 72, 1182, 1, kLine);
    packetText = label(log, 20, 87, "", &lv_font_montserrat_20);
    lv_obj_set_size(packetText, 1182, 364);
    lv_label_set_long_mode(packetText, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_line_space(packetText, 6, 0);
    updatePacketLog();
}

void buildSpectrumPage() {
    spectrumPage = plain(screen, 0, 0, kWidth, kHeight);
    buildPageHeader(spectrumPage, "SPECTRUM ANALYZER", "Packets", radioDot, radioText, frequencyText);
    detectorText = button(spectrumPage, 488, 66, 226, 56, "", [](lv_event_t*) {
        requestOption(Option::Detector, (index(config.detector) + 1) % std::size(kDetector));
    }, nullptr, kInk, &lv_font_montserrat_24);
    demodText = button(spectrumPage, 726, 66, 200, 56, "", [](lv_event_t*) {
        if (sweeping) return;
        config.demod = static_cast<Demod>((index(config.demod) + 1) % 8);
        apply();
    }, nullptr, kInk, &lv_font_montserrat_24);
    button(spectrumPage, 938, 66, 168, 56, "Range / Sweep", [](lv_event_t*) {
        sweepDraft = sweepSettings;
        showSweepSettings();
    }, nullptr, kCyan, &lv_font_montserrat_16);
    subtitleText = label(spectrumPage, 28, 134, "", &lv_font_montserrat_16, kMuted);
    markerText = label(spectrumPage, 684, 134, "", &lv_font_montserrat_16, kAmber);
    clipText = label(spectrumPage, 1014, 134, "", &lv_font_montserrat_16, kRed);
    freezeText = button(spectrumPage, 1118, 66, 132, 56, "Freeze", [](lv_event_t*) {
        frozen = !frozen;
        lv_label_set_text(freezeText, frozen ? "Resume" : "Freeze");
    }, nullptr, kInk, &lv_font_montserrat_20);
    rangeText = plain(spectrumPage, 0, kPlotY - 8, kPlotX - 4, 0);
    for (int i = 0; i <= 4; ++i) {
        auto* tick = label(rangeText, 0, 0, "", &lv_font_montserrat_16, kMuted);
        lv_obj_set_width(tick, kPlotX - 14);
        lv_obj_set_style_text_align(tick, LV_TEXT_ALIGN_RIGHT, 0);
    }
    graph = plain(spectrumPage, kPlotX, kPlotY, kPlotW, 0);
    lv_obj_add_event_cb(graph, drawGraph, LV_EVENT_DRAW_MAIN, nullptr);
    enableTouchTuning(graph);
    for (int i = 0; i <= 6; ++i) {
        const int x = kPlotX - 40 + i * (kPlotW - 1) / 6 - (i == 6 ? 14 : 0);
        tickLabels[i] = label(spectrumPage, x, 0, "", &lv_font_montserrat_16, kMuted);
        lv_obj_set_width(tickLabels[i], 82);
        lv_obj_set_style_text_align(tickLabels[i], LV_TEXT_ALIGN_CENTER, 0);
    }
    frequencyUnit = label(spectrumPage, 8, 0, "MHz", &lv_font_montserrat_16, kMuted);
    waterNow = label(spectrumPage, 26, 0, "Now", &lv_font_montserrat_16, kMuted);
    waterOlder = label(spectrumPage, 26, 0, "Older", &lv_font_montserrat_16, kMuted);
    waterfall = lv_image_create(spectrumPage);
    lv_obj_set_x(waterfall, kPlotX);
    if (waterPixels) {
        waterImage.header.magic = LV_IMAGE_HEADER_MAGIC;
        waterImage.header.cf = LV_COLOR_FORMAT_RGB565;
        waterImage.header.w = kWaterW;
        waterImage.header.stride = kWaterW * sizeof(uint16_t);
        waterImage.data = reinterpret_cast<const uint8_t*>(waterPixels);
    }
    layoutPlots();
}

void buildUi() {
    screen = lv_screen_active();
    lv_obj_remove_style_all(screen);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(screen, color(0), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    waterPixels = static_cast<uint16_t*>(heap_caps_calloc(2 * kWaterW * kWaterRows, sizeof(uint16_t), MALLOC_CAP_SPIRAM));
    buildSpectrumPage();
    buildPacketPage();
    for (int i = 0; i < 256; ++i) {
        const float x = i / 255.0f;
        const auto level = [&](float start, float scale) { return std::clamp((x - start) * scale, 0.0f, 1.0f); };
        const uint16_t r = level(0.61f, 2.6f) * 31;
        const uint16_t g = level(0.20f, 1.22f) * 63;
        const uint16_t b = (level(0.03f, 1.65f) - level(0.61f, 1.75f)) * 31;
        heatPalette[i] = (r << 11) | (g << 5) | b;
    }
    updateHeader();
    updateStatus();
}

void drawFrame(const Spectrum& frame) {
    int low = plotHeight - 1, high = 0;
    const auto includeTrace = [&](const Spectrum& view) {
        for (int i = 0; i < view.bins; ++i) {
            const int y = yFor(view.db[i] + (fieldUnits() ? config.calibration : 0));
            low = std::min(low, y);
            high = std::max(high, y);
        }
    };
    const bool spectrumVisible = showsSpectrum();
    if (spectrumVisible && haveSpectrum) includeTrace(spectrum);
    spectrum = frame;
    haveSpectrum = true;
    updateMarker();
    lv_label_set_text(clipText, spectrum.clipped ? "ADC CLIP" : "");
    if (spectrumVisible) {
        includeTrace(spectrum);
        const lv_area_t dirty = {kPlotX, kPlotY + std::max(0, low - 7),
            kPlotX + kPlotW - 1, kPlotY + std::min(plotHeight - 1, high + 7)};
        lv_obj_invalidate_area(graph, &dirty);
    }
    const uint32_t now = millis();
    if (showsWaterfall() && now - waterTime >= kWaterIntervalMs) {
        waterTime = now;
        // Write just the newest row. Its mirror keeps the visible window contiguous across wrap.
        waterHead = (waterHead + kWaterRows - 1) % kWaterRows;
        auto* row = waterPixels + waterHead * kWaterW;
        const auto bins = plotBins(frame);
        for (int x = 0; x < kWaterW; ++x) {
            const int bin = std::clamp<int>(bins.first + x * bins.width / kWaterW, 0, frame.bins - 1);
            const float db = frame.db[bin];
            const int level = std::clamp(static_cast<int>((db - config.reference + config.range) * 255 / config.range), 0, 255);
            row[x] = row[x + kWaterRows * kWaterW] = heatPalette[level];
        }
        waterImage.data = reinterpret_cast<const uint8_t*>(row);
        lv_obj_invalidate(waterfall);
    }
}

void pollSweep(Spectrum& tile, uint32_t now) {
    if (!radio.streaming) {
        tileObserved = false;
        return;
    }
    if (frozen || !getSpectrum(tile) || tile.generation != config.generation || tile.center != sweep.center) return;
    if (!tileObserved || now - lastTileFrame > 250) {
        tileSince = now;
        tileObserved = true;
    }
    lastTileFrame = now;
    sweep.frame.clipped |= tile.clipped;
    const uint32_t dwell = config.detector == Detector::QuasiPeak ?
        std::max(sweepSettings.dwellMs, kQuasiPeakSweepDwell) : sweepSettings.dwellMs;
    if (now - tileSince < dwell) return;
    if (sweep.append(tile)) {
        std::copy_n(sweep.frequency, sweep.frame.bins, sweptFrequencies);
        drawFrame(sweep.frame);
        beginSweepPass();
    }
    tileObserved = false;
    ++config.generation;
    configureRadio(receiverSettings());
    updateFrequency();
    updateSweepProgress();
}

void key(const char* name) {
    Serial.printf("KEY %s\n", name);
    if (!strcasecmp(name, "ESC")) {
        if (frequencyEntry && frequencyField != FrequencyField::Tune) showSweepSettings();
        else if (shade) closeOverlay();
        else setPacketMode(false);
        return;
    }
    if (frequencyEntry) {
        if (!strcasecmp(name, "ENTER")) enterFrequency();
        else if (!strcasecmp(name, "BACKSPACE") || !strcasecmp(name, "DEL")) backspaceFrequency();
        else if (strlen(name) == 1 && (isdigit(static_cast<unsigned char>(name[0])) || name[0] == '.'))
            appendFrequencyDigit(name[0]);
        return;
    }
    if (!strcasecmp(name, "LEFT") || !strcmp(name, "-")) nudge(-1);
    else if (!strcasecmp(name, "RIGHT") || !strcmp(name, "+")) nudge(1);
    else if (!strcasecmp(name, "UP")) nudge(10);
    else if (!strcasecmp(name, "DOWN")) nudge(-10);
    else if (!strcasecmp(name, "M") || !strcasecmp(name, "SPACE") || !strcmp(name, " ")) toggleAudio();
    else if (!strcasecmp(name, "F") || !strcasecmp(name, "ENTER")) showFrequency();
    else if (!strcasecmp(name, "S")) showSettings();
    else if (!strcasecmp(name, "P")) setPacketMode(!packetMode);
    else if (strlen(name) == 1 && isdigit(static_cast<unsigned char>(name[0]))) {
        showFrequency();
        appendFrequencyDigit(name[0]);
    }
}

void cycleUsb() {
    if (usbResumeAt) return;
    Serial.println("USB-A power off for 1200 ms");
    M5.Power.setExtOutput(false, m5::ext_USB);
    usbResumeAt = millis() + 1200;
    usbCooldownUntil = millis() + 30000;
}

void pollUsb() {
    const uint32_t now = millis();
    if (usbResumeAt && static_cast<int32_t>(now - usbResumeAt) >= 0) {
        M5.Power.setExtOutput(true, m5::ext_USB);
        Serial.println("USB-A power restored");
        usbResumeAt = 0;
    }
    if (!radio.streaming && radio.needsUsbPowerCycle && static_cast<int32_t>(now - usbCooldownUntil) >= 0)
        cycleUsb();
}

bool onScreen(int x, int y) { return x >= 0 && x < kWidth && y >= 0 && y < kHeight; }

void serialCommand(const char* command) {
    unsigned long hz;
    unsigned value;
    int x, y, endX, endY;
    if (sscanf(command, "tune %lu", &hz) == 1) tune(hz);
    else if (sscanf(command, "detector %u", &value) == 1 && value <= 3 && !packetMode) changeOption(Option::Detector, value);
    else if (sscanf(command, "rate %u", &value) == 1 && value <= 2) changeOption(Option::Rate, value);
    else if (sscanf(command, "decoder %u", &value) == 1 && value <= 2) {
        if (!value) setPacketMode(false);
        else if (packetMode) {
            closeOverlay();
            changeOption(Option::Decoder, value);
        }
        else {
            config.decoder = static_cast<Decoder>(value);
            setPacketMode(true);
        }
    }
    else if (sscanf(command, "tap %d %d", &x, &y) == 2 && onScreen(x, y))
        tab5::injectTouch(x, y, x, y, 100);
    else if (sscanf(command, "hold %d %d", &x, &y) == 2 && onScreen(x, y))
        tab5::injectTouch(x, y, x, y, 650);
    else if (sscanf(command, "drag %d %d %d %d", &x, &y, &endX, &endY) == 4 && onScreen(x, y) && onScreen(endX, endY))
        tab5::injectTouch(x, y, endX, endY, 500);
    else if (!strcmp(command, "mute") && !packetMode) setAudioOutput(AudioOutput::Mute);
    else if (!strcmp(command, "unmute") && !packetMode) unmuteAudio();
    else if (!strcmp(command, "usb-cycle")) cycleUsb();
    else if (!strcmp(command, "tone")) tab5::playTestTone();
    else if (!strncmp(command, "key ", 4)) key(command + 4);
    else if (!strcmp(command, "screen")) tab5::captureDisplay();
    else if (!strcmp(command, "status")) {
        const auto audio = tab5::audioStatus();
        const Settings receiver = receiverSettings();
        Serial.printf("STATUS freq=%lu center=%lu rate=%lu live=%u iq=%llu drops=%lu usb=%lu disconnects=%lu frames=%lu peak=%.0f peak_db=%.1f marker=%s detector=%u waterfall=%u view=%s muted=%u output=%s jack=%u audio=%lu pcm=%u amp=%u codec=%02x mclk=%02x ppa=%lu mode=%s decoder=%u demod=%u keyboard=%u usb_timeouts=%lu iq_restarts=%lu\n",
            static_cast<unsigned long>(receiver.frequency), static_cast<unsigned long>(iqCenter(receiver)),
            static_cast<unsigned long>(kRates[receiver.rate]), radio.streaming, radio.bytes,
            static_cast<unsigned long>(radio.drops), static_cast<unsigned long>(radio.errors),
            static_cast<unsigned long>(radio.reconnects),
            static_cast<unsigned long>(haveSpectrum ? spectrum.sequence : 0),
            haveSpectrum ? markerFrequency(spectrum.peak) : 0, haveSpectrum ? spectrum.db[spectrum.peak] : -150.0,
            peakMarker ? "peak" : "manual", index(receiver.detector),
            showsWaterfall(), kViews[index(waterPixels ? displayView : DisplayView::Spectrum)], receiver.muted,
            kAudioOutputs[index(receiver.muted ? AudioOutput::Mute : audioOutput())],
            tab5::headphonesPresent(), static_cast<unsigned long>(audio.blocks), audio.pcmPeak, audio.amplifier,
            audio.codecControl, audio.codecClock, static_cast<unsigned long>(tab5::acceleratedFlushes()),
            packetMode ? "packets" : "spectrum", index(receiver.decoder), index(receiver.demod), tab5::hasKeyboard(),
            static_cast<unsigned long>(radio.usbTimeouts), static_cast<unsigned long>(radio.iqRestarts));
    }
}

void pollSerial() {
    static char input[80];
    static size_t length = 0;
    for (int n = 0; n < 96 && Serial.available(); ++n) {
        const char c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (length) {
                input[length] = 0;
                serialCommand(input);
                length = 0;
            }
        } else if (length < sizeof(input) - 1) input[length++] = c;
    }
}

}

namespace analyzer::ui {

bool begin() {
    vTaskPrioritySet(nullptr, 2);
    config = loadSettings(displayView, packetReceiver, sweepSettings);
    if (!tab5::beginDisplay(config.brightness)) return false;
    tab5::beginKeyboard();
    tab5::beginAudio();
    M5.Power.setExtOutput(true, m5::ext_USB);
    buildUi();
    startRadio(receiverSettings());
    Serial.printf("BOOT Tab5 LVGL %dx%d UI core=%d muted=1\n", kWidth, kHeight, xPortGetCoreID());
    return true;
}

void update() {
    if (!screen) {
        delay(500);
        return;
    }
    M5.update();
    pollSerial();
    getRadioStatus(radio);
    pollUsb();
    tab5::pollKeyboard(key, radioIndicator());
    tab5::pollAudio();
    const uint32_t now = millis();
    static Spectrum frame;
    if (!packetMode && sweeping) {
        pollSweep(frame, now);
    } else if (!packetMode && !shade && !gesture.moved) {
        if (!radio.streaming && haveSpectrum && !frozen) clearTrace();
        if (!frozen && radio.streaming && now - traceTime >= kTraceIntervalMs &&
            getSpectrum(frame) && frame.generation == config.generation) {
            traceTime = now;
            drawFrame(frame);
        }
    }
    Packet packet;
    while (getPacket(packet)) {
        if (!packetMode || packet.generation != config.generation) continue;
        receivedPackets[packetNext] = packet;
        packetNext = (packetNext + 1) % receivedPackets.size();
        packetCount = std::min(receivedPackets.size(), packetCount + 1);
        Serial.printf("PACKET %lu %s\n", static_cast<unsigned long>(packet.frequency), packet.text);
        if (packet.length) {
            Serial.printf("LORA %u ", packet.length);
            for (unsigned i = 0; i < packet.length; ++i) Serial.printf("%02X", packet.payload[i]);
            Serial.println();
        }
        updatePacketLog();
    }
    if (now - uiAt >= 600) {
        updateStatus();
        uiAt = now;
    }
    if (saveAt && static_cast<int32_t>(now - saveAt) >= 0) {
        saveAt = 0;
        saveSettings(config, displayView, packetReceiver, sweepSettings);
    }
    const uint32_t next = lv_timer_handler();
    if (optionChange.pending) {
        const OptionChange change = optionChange;
        optionChange.pending = false;
        changeOption(change.option, change.value);
    }
    delay(std::clamp<uint32_t>(next, 4, 12));
}
}
