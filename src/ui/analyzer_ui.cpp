#include "ui/analyzer_ui.hpp"
#include "drivers/rtl_sdr.hpp"
#include "drivers/tab5_audio.hpp"
#include "drivers/tab5_display.hpp"
#include "drivers/tab5_keyboard.hpp"
#include "firmware/settings.hpp"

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
constexpr int kPlotX = 83, kPlotY = 146, kPlotW = 1167, kPlotH = 343;
constexpr int kWaterY = 528, kWaterH = 126;
constexpr int kWaterW = 1168; // Even width keeps the RGB565 canvas stride aligned.
constexpr uint32_t kTraceIntervalMs = 67, kWaterIntervalMs = 120;
constexpr uint32_t kInk = 0xe7f0f3, kMuted = 0x92a8b2, kLine = 0x29404b;
constexpr uint32_t kCyan = 0x48e0db, kAmber = 0xffc36a, kRed = 0xff7b82;
const char* const kDetector[] = {"Peak", "Average", "Max Hold", "Quasi-Peak*"};
const char* const kDemod[] = {"Off", "WFM", "NFM", "AM", "ASK", "OOK", "FSK", "DSB"};
const char* const kLimits[] = {"Off", "Class B", "Class A", "Class A + B"};

Settings config;
Spectrum spectrum;
RadioStatus radio;
lv_obj_t *screen, *graph, *waterfall, *waterNow, *waterOlder, *frequencyText, *radioText, *radioDot, *markerText, *rangeText;
lv_obj_t *detectorText, *demodText, *audioText, *footerText, *clipText, *subtitleText, *freezeText;
lv_obj_t *shade, *overlay, *frequencyEntry, *frequencyHint, *packetText, *packetDecoder, *packetTuning, *packetStatus;
lv_obj_t* tickLabels[7];
uint16_t* waterPixels;
lv_image_dsc_t waterImage{};
unsigned waterHead = 0;
uint16_t heatPalette[256];
bool haveSpectrum = false, frozen = false, peakMarker = true;
bool freshFrequency = false;
bool packetMode = false;
uint32_t packetFrequency = 433920000;
int markerBin = 0;
uint32_t traceTime = 0, waterTime = 0;
uint32_t saveAt = 0, uiAt = 0;
uint32_t usbResumeAt = 0, usbCooldownUntil = 0;
std::array<Packet, 6> receivedPackets{};
size_t packetNext = 0, packetCount = 0;

lv_color_t color(uint32_t hex) { return lv_color_hex(hex); }

template <typename T> unsigned index(T value) { return static_cast<unsigned>(value); }

Settings receiverSettings() {
    Settings receiver = config;
    if (packetMode) {
        receiver.frequency = packetFrequency;
        receiver.demod = Demod::Off;
        receiver.muted = true;
    } else receiver.decoder = Decoder::Off;
    return receiver;
}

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
                 Handler handler, void* data = nullptr, uint32_t tint = kInk) {
    auto* object = plain(parent, x, y, w, h, 0x060d11);
    lv_obj_set_style_bg_color(object, color(0x18313a), LV_STATE_PRESSED);
    lv_obj_set_style_border_width(object, 1, 0);
    lv_obj_set_style_border_color(object, color(kLine), 0);
    lv_obj_set_style_radius(object, 6, 0);
    auto* caption = label(object, 0, 0, text, &lv_font_montserrat_16, tint);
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
    return static_cast<int>(std::clamp((top - amplitude) / config.range, 0.0f, 1.0f) * (kPlotH - 1));
}

void drawLimit(lv_layer_t* layer, int left, int top, float low, float high, int base, uint32_t tint) {
    const auto xFor = [&](float hz) {
        return left + static_cast<int>((hz - low) / (high - low) * (kPlotW - 1));
    };
    constexpr float edge = 230e6f;
    const int firstY = top + yFor(base);
    const int secondY = top + yFor(base + 7);
    if (low < edge && high >= 30e6f)
        line(layer, xFor(std::max(low, 30e6f)), firstY, xFor(std::min(high, edge)), firstY, tint, 2);
    if (high > edge && low <= 1000e6f)
        line(layer, xFor(std::max(low, edge)), secondY, xFor(std::min(high, 1000e6f)), secondY, tint, 2);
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
        const int y = box.y1 + i * (kPlotH - 1) / 4;
        line(layer, box.x1, y, box.x2, y, kLine);
    }
    const int tuneX = box.x1 + 3 * (kPlotW - 1) / 8;
    line(layer, tuneX, box.y1, tuneX, box.y2, 0x28555c);
    if (fieldUnits() && config.limits != Limit::Off) {
        const float half = kRates[config.rate] / 2.0f;
        const float low = iqCenter(config) - half, high = iqCenter(config) + half;
        if (config.limits == Limit::ClassA || config.limits == Limit::Both)
            drawLimit(layer, box.x1, box.y1, low, high, 40, kAmber);
        if (config.limits == Limit::ClassB || config.limits == Limit::Both)
            drawLimit(layer, box.x1, box.y1, low, high, 30, kRed);
    }
    if (!haveSpectrum) return;
    const float offset = fieldUnits() ? config.calibration : 0;
    int previousX = box.x1, previousY = box.y1 + yFor(spectrum.db[0] + offset);
    for (int i = 1; i < kBins; ++i) {
        const int x = box.x1 + i * (kPlotW - 1) / kBins;
        const int y = box.y1 + yFor(spectrum.db[i] + offset);
        line(layer, previousX, previousY, x, y, kCyan);
        previousX = x;
        previousY = y;
    }
    const int markerX = box.x1 + markerBin * (kPlotW - 1) / kBins;
    const int markerY = box.y1 + yFor(spectrum.db[markerBin] + offset);
    line(layer, markerX, markerY - 5, markerX, markerY + 5, kAmber, 2);
    line(layer, markerX - 5, markerY, markerX + 5, markerY, kAmber, 2);
}

void updateScales() {
    const float center = iqCenter(config), rate = kRates[config.rate];
    const int offset = fieldUnits() ? config.calibration : 0;
    for (int i = 0; i <= 6; ++i) {
        char text[24];
        snprintf(text, sizeof(text), "%.3f", (center + (i / 6.0f - 0.5f) * rate) / 1e6);
        lv_label_set_text(tickLabels[i], text);
    }
    for (int i = 0; i <= 4; ++i) {
        lv_label_set_text_fmt(lv_obj_get_child(rangeText, i), "%d",
                              config.reference + offset - i * config.range / 4);
    }
    if (config.limits != Limit::Off && !fieldUnits()) {
        lv_label_set_text(subtitleText, "Set fixed gain and a field calibration offset to show CISPR 32 limits.");
    } else if (config.limits != Limit::Off) {
        lv_label_set_text_fmt(subtitleText, "CISPR 32 %s / 10 m / 30-1000 MHz   |   dBuV/m estimated",
                              kLimits[index(config.limits)]);
    } else {
        lv_label_set_text_fmt(subtitleText, "SPAN  %lu kHz     |     %s",
            static_cast<unsigned long>(kRates[config.rate] / 1000), fieldUnits() ? "dBuV/m estimated" : "dBFS");
    }
}

void updateMarker() {
    if (!haveSpectrum) {
        lv_label_set_text(markerText, "");
        return;
    }
    if (peakMarker) markerBin = spectrum.peak;
    char text[75];
    const float level = spectrum.db[markerBin] + (fieldUnits() ? config.calibration : 0);
    snprintf(text, sizeof(text), "%s   %.4f MHz    %+.1f %s", peakMarker ? "PEAK" : "MKR",
             binFrequency(spectrum, markerBin) / 1e6, level, fieldUnits() ? "dBuV/m" : "dBFS");
    lv_label_set_text(markerText, text);
}

void updateHeader() {
    char text[36];
    snprintf(text, sizeof(text), "%.6f MHz", config.frequency / 1e6);
    lv_label_set_text(frequencyText, text);
    lv_label_set_text(detectorText, kDetector[index(config.detector)]);
    lv_label_set_text(demodText, kDemod[index(config.demod)]);
    lv_label_set_text(audioText, config.muted ? "Unmute" : "Mute");
    updateScales();
    if (packetTuning) {
        snprintf(text, sizeof(text), "%.6f MHz", packetFrequency / 1e6);
        lv_label_set_text(packetTuning, text);
    }
    if (packetDecoder) lv_dropdown_set_selected(packetDecoder, index(config.decoder) - 1);
}

void clearTrace() {
    haveSpectrum = false;
    if (waterPixels) {
        memset(waterPixels, 0, 2 * kWaterW * kWaterH * sizeof(uint16_t));
        waterImage.data = reinterpret_cast<const uint8_t*>(waterPixels);
        waterHead = 0;
    }
    lv_obj_invalidate(graph);
    lv_obj_invalidate(waterfall);
    updateMarker();
}

void apply(bool newTrace = true, bool receiverChange = true) {
    if (newTrace) {
        ++config.generation;
        frozen = false;
        lv_label_set_text(freezeText, "Freeze");
        clearTrace();
    }
    if (receiverChange) {
        const Settings receiver = receiverSettings();
        tab5::configureAudio(!receiver.muted && receiver.demod != Demod::Off, receiver.volume);
        configureRadio(receiver);
    }
    updateHeader();
    saveAt = millis() + 1000;
}

void tune(int64_t hz) {
    hz = std::clamp<int64_t>(hz, 24000000, 1765000000);
    uint32_t& frequency = packetMode ? packetFrequency : config.frequency;
    if (hz == frequency) return;
    frequency = hz;
    peakMarker = true;
    apply();
}

void nudge(int units) {
    const int64_t hz = packetMode ? packetFrequency : config.frequency;
    tune(hz + units * static_cast<int64_t>(kSteps[config.step]));
}

void toggleAudio() {
    config.muted = !config.muted;
    apply(false);
}

void closeOverlay() {
    if (shade) lv_obj_delete(shade);
    shade = overlay = frequencyEntry = frequencyHint = packetText = nullptr;
    packetDecoder = packetTuning = packetStatus = nullptr;
    if (packetMode) {
        packetMode = false;
        apply();
    }
}

void panel(const char* title, int x, int y, int width, int height, const char* closeText = "Close") {
    closeOverlay();
    shade = plain(screen, 0, 0, kWidth, kHeight);
    overlay = plain(shade, x, y, width, height);
    lv_obj_set_style_border_width(overlay, 1, 0);
    lv_obj_set_style_border_color(overlay, color(kLine), 0);
    lv_obj_set_style_radius(overlay, 8, 0);
    label(overlay, 26, 24, title, &lv_font_montserrat_36);
    button(overlay, width - 134, 25, 106, 44, closeText, [](lv_event_t*) { closeOverlay(); });
}

void enterFrequency() {
    if (!frequencyEntry) return;
    const char* text = lv_textarea_get_text(frequencyEntry);
    char* end;
    const double mhz = strtod(text, &end);
    if (*end || end == text || mhz < 24 || mhz > 1765) {
        lv_label_set_text(frequencyHint, "Enter a frequency between 24 and 1765 MHz.");
        return;
    }
    closeOverlay();
    tune(llround(mhz * 1e6));
}

void appendFrequencyDigit(char digit) {
    if (freshFrequency) lv_textarea_set_text(frequencyEntry, "");
    freshFrequency = false;
    lv_textarea_add_char(frequencyEntry, digit);
}

void backspaceFrequency() {
    freshFrequency = false;
    lv_textarea_delete_char(frequencyEntry);
}

void showFrequency() {
    panel("Tune frequency", 365, 104, 550, 520);
    frequencyHint = label(overlay, 27, 80, "24 to 1765 MHz", &lv_font_montserrat_16, kMuted);
    frequencyEntry = lv_textarea_create(overlay);
    lv_obj_set_pos(frequencyEntry, 26, 109);
    lv_obj_set_size(frequencyEntry, 497, 63);
    lv_obj_set_style_text_font(frequencyEntry, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(frequencyEntry, color(kInk), 0);
    lv_obj_set_style_bg_color(frequencyEntry, color(0x071218), 0);
    lv_obj_set_style_border_color(frequencyEntry, color(kLine), 0);
    lv_textarea_set_one_line(frequencyEntry, true);
    lv_textarea_set_accepted_chars(frequencyEntry, "0123456789.");
    lv_textarea_set_max_length(frequencyEntry, 11);
    char text[20];
    snprintf(text, sizeof(text), "%.6f", config.frequency / 1e6);
    lv_textarea_set_text(frequencyEntry, text);
    freshFrequency = true;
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
    button(overlay, 26, 447, 158, 48, "Clear", [](lv_event_t*) { lv_textarea_set_text(frequencyEntry, ""); });
    button(overlay, 195, 447, 328, 48, "Apply frequency", [](lv_event_t*) { enterFrequency(); }, nullptr, kCyan);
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
    Reference, Range, Ppm, Volume, Brightness, Squelch, Slicer, Offset, Calibrated, Waterfall, LoRaSf, LoRaBw };
constexpr int kGains[] = {-1, 0, 90, 190, 280, 370, 490};
struct OptionChange { Option option; int value; bool pending; };
OptionChange optionChange{};

void requestOption(Option option, int value) { optionChange = {option, value, true}; }

void setWaterfallVisibility() {
    const bool hide = !config.waterfall || !waterPixels;
    lv_obj_set_flag(waterfall, LV_OBJ_FLAG_HIDDEN, hide);
    lv_obj_set_flag(waterNow, LV_OBJ_FLAG_HIDDEN, hide);
    lv_obj_set_flag(waterOlder, LV_OBJ_FLAG_HIDDEN, hide);
}

void changeOption(Option option, int value) {
    bool reset = false;
    switch (option) {
        case Option::Rate: config.rate = value; reset = true; break;
        case Option::Step: config.step = value; break;
        case Option::Gain: config.gain = kGains[value]; reset = true; break;
        case Option::Detector: config.detector = static_cast<Detector>(value); reset = true; break;
        case Option::Demod: config.demod = static_cast<Demod>(value); reset = true; break;
        case Option::Decoder: config.decoder = static_cast<Decoder>(value); reset = true; break;
        case Option::Limits: config.limits = static_cast<Limit>(value); break;
        case Option::Reference: config.reference = value; break;
        case Option::Range: config.range = value; break;
        case Option::Ppm: config.ppm = value; reset = true; break;
        case Option::Volume: config.volume = value; break;
        case Option::Brightness: config.brightness = value; tab5::setBacklight(config.brightness); break;
        case Option::Squelch: config.squelch = value; reset = true; break;
        case Option::Slicer: config.slicer = value; reset = true; break;
        case Option::Offset: config.calibration = value; break;
        case Option::Calibrated: config.calibrated = value; break;
        case Option::Waterfall:
            config.waterfall = value;
            setWaterfallVisibility();
            saveAt = millis() + 1000;
            return;
        case Option::LoRaSf: config.loraSf = value + 7; reset = true; break;
        case Option::LoRaBw: config.loraBandwidth = value; reset = true; break;
    }
    apply(reset, reset || option == Option::Volume);
    updateMarker();
    lv_obj_invalidate(graph);
}

void dropdown(int x, int y, const char* title, const char* options, unsigned selected, Option option) {
    label(overlay, x, y, title, &lv_font_montserrat_16, kMuted);
    auto* object = lv_dropdown_create(overlay);
    lv_obj_set_pos(object, x, y + 23);
    lv_obj_set_size(object, 350, 39);
    lv_dropdown_set_options(object, options);
    lv_dropdown_set_selected(object, selected);
    styleDropdown(object);
    lv_obj_add_event_cb(object, [](lv_event_t* event) {
        auto* object = lv_event_get_target_obj(event);
        const auto id = static_cast<Option>(reinterpret_cast<uintptr_t>(lv_event_get_user_data(event)));
        requestOption(id, lv_dropdown_get_selected(object));
    }, LV_EVENT_VALUE_CHANGED, reinterpret_cast<void*>(index(option)));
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

void showSettings() {
    panel("Settings", 35, 44, 1210, 632);
    numericCount = 0;
    int gain = 0;
    for (size_t i = 0; i < std::size(kGains); ++i) if (kGains[i] == config.gain) gain = i;
    dropdown(26, 93, "Sample rate / span", "256 kS/s\n1.024 MS/s\n2.048 MS/s", config.rate, Option::Rate);
    dropdown(26, 171, "Tuning step", "1 kHz\n5 kHz\n12.5 kHz\n25 kHz\n100 kHz\n1 MHz", config.step, Option::Step);
    dropdown(26, 249, "Tuner gain", "Auto\n0 dB\n9 dB\n19 dB\n28 dB\n37 dB\n49 dB", gain, Option::Gain);
    number(26, 327, "Frequency correction (ppm)", config.ppm, -200, 200, 1, Option::Ppm);
    dropdown(26, 405, "Detector", "Peak\nAverage\nMax Hold\nQuasi-Peak approx.", index(config.detector), Option::Detector);
    dropdown(26, 483, "Demodulation", "Off\nWFM\nNFM\nAM\nASK\nOOK\nFSK\nDSB product", index(config.demod), Option::Demod);

    dropdown(430, 93, "CISPR 32 radiated / 10 m", "Off\nClass B\nClass A\nClass A and B", index(config.limits), Option::Limits);
    dropdown(430, 171, "Field calibration", "Off (dBFS)\nManual offset (dBuV/m estimate)", config.calibrated, Option::Calibrated);
    number(430, 249, "Field calibration offset (dB)", config.calibration, -30, 180, 1, Option::Offset);
    number(430, 327, "Reference level (dBFS)", config.reference, -85, 0, 5, Option::Reference);
    number(430, 405, "Vertical range (dB)", config.range, 30, 120, 10, Option::Range);
    label(overlay, 430, 483, "Waterfall", &lv_font_montserrat_16, kMuted);
    button(overlay, 430, 506, 350, 39, config.waterfall ? "Visible" : "Hidden", [](lv_event_t* event) {
        const bool visible = !config.waterfall;
        lv_label_set_text(lv_obj_get_child(lv_event_get_target_obj(event), 0), visible ? "Visible" : "Hidden");
        requestOption(Option::Waterfall, visible);
    });

    number(834, 93, "Audio squelch (dBFS)", config.squelch, -100, -20, 5, Option::Squelch);
    number(834, 171, "Audio volume (%)", config.volume, 0, 100, 5, Option::Volume);
    number(834, 249, "Backlight (0-255)", config.brightness, 25, 255, 15, Option::Brightness);
    label(overlay, 26, 574, "* Quasi-Peak uses a 120 kHz FFT window approximation. Use an external reference for field calibration.",
          &lv_font_montserrat_16, kMuted);
}

void updatePacketLog() {
    if (!packetText) return;
    char lines[1080]{};
    size_t start = 0;
    for (size_t i = 0; i < packetCount; ++i) {
        const auto& p = receivedPackets[(packetNext + receivedPackets.size() - 1 - i) % receivedPackets.size()];
        start += snprintf(lines + start, sizeof(lines) - start, "%.3f MHz    %s\n", p.frequency / 1e6, p.text);
        if (start >= sizeof(lines) - 1) break;
    }
    lv_label_set_text(packetText, packetCount ? lines : "No packets received.");
}

void showPackets() {
    if (packetMode) return;
    panel("RF packets", 133, 126, 1014, 454, "Spectrum");
    packetMode = true;
    if (config.decoder == Decoder::Off) config.decoder = Decoder::FixedCode;
    packetTuning = label(overlay, 450, 39, "", &lv_font_montserrat_20, kCyan);
    packetStatus = label(overlay, 686, 41, radio.streaming ? "Live IQ" : "Waiting for SDR",
                         &lv_font_montserrat_16, kMuted);
    label(overlay, 27, 85, "Receiver presets", &lv_font_montserrat_16, kMuted);
    static uint32_t presets[] = {315000000, 433920000, 868100000, 915000000};
    static const char* const captions[] = {"315 MHz", "433.92 MHz", "868.1 MHz", "915 MHz"};
    for (int i = 0; i < 4; ++i) {
        button(overlay, 26 + i * 142, 114, 132, 43, captions[i], [](lv_event_t* event) {
            const uint32_t hz = *static_cast<const uint32_t*>(lv_event_get_user_data(event));
            config.decoder = hz < 500000000 ? Decoder::FixedCode : Decoder::LoRa;
            if (hz == packetFrequency) apply();
            else tune(hz);
        }, &presets[i]);
    }
    button(overlay, 827, 114, 161, 43, "Clear packets", [](lv_event_t*) {
        packetCount = 0;
        updatePacketLog();
    });
    packetText = label(overlay, 27, 179, "", &lv_font_montserrat_16);
    lv_obj_set_width(packetText, 955);
    lv_label_set_long_mode(packetText, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_line_space(packetText, 6, 0);
    label(overlay, 27, 373, "Decoder", &lv_font_montserrat_16, kMuted);
    packetDecoder = lv_dropdown_create(overlay);
    lv_obj_set_pos(packetDecoder, 109, 360);
    lv_obj_set_size(packetDecoder, 156, 39);
    lv_dropdown_set_options(packetDecoder, "OOK 24-bit\nLoRa");
    styleDropdown(packetDecoder);
    lv_obj_add_event_cb(packetDecoder, [](lv_event_t* event) {
        requestOption(Option::Decoder, lv_dropdown_get_selected(lv_event_get_target_obj(event)) + 1);
    }, LV_EVENT_VALUE_CHANGED, nullptr);
    label(overlay, 296, 373, "LoRa", &lv_font_montserrat_16, kMuted);
    auto* sf = lv_dropdown_create(overlay);
    lv_obj_set_pos(sf, 367, 360);
    lv_obj_set_size(sf, 109, 39);
    lv_dropdown_set_options(sf, "SF7\nSF8\nSF9\nSF10\nSF11\nSF12");
    lv_dropdown_set_selected(sf, config.loraSf - 7);
    styleDropdown(sf);
    lv_obj_add_event_cb(sf, [](lv_event_t* event) {
        requestOption(Option::LoRaSf, lv_dropdown_get_selected(lv_event_get_target_obj(event)));
    }, LV_EVENT_VALUE_CHANGED, nullptr);
    auto* bw = lv_dropdown_create(overlay);
    lv_obj_set_pos(bw, 488, 360);
    lv_obj_set_size(bw, 158, 39);
    lv_dropdown_set_options(bw, "62.5 kHz\n125 kHz\n250 kHz");
    lv_dropdown_set_selected(bw, config.loraBandwidth);
    styleDropdown(bw);
    lv_obj_add_event_cb(bw, [](lv_event_t* event) {
        requestOption(Option::LoRaBw, lv_dropdown_get_selected(lv_event_get_target_obj(event)));
    }, LV_EVENT_VALUE_CHANGED, nullptr);
    label(overlay, 27, 412, "LoRa explicit header  |  Use 1.024 or 2.048 MS/s with 250 kHz bandwidth.",
          &lv_font_montserrat_16, kMuted);
    numericCount = 0;
    number(655, 338, "OOK threshold (%)", config.slicer, 10, 90, 5, Option::Slicer);
    apply();
    updatePacketLog();
}

void updateStatus() {
    lv_label_set_text_fmt(radioText, "%s%s%s", radio.text, *radio.model ? "  /  " : "", radio.model);
    lv_obj_set_style_bg_color(radioDot, color(radio.streaming ? kCyan : kAmber), 0);
    if (packetStatus) lv_label_set_text(packetStatus, radio.streaming ? "Live IQ" : "Waiting for SDR");
    lv_label_set_text_fmt(footerText, "IQ  %lu KiB     DROPS  %lu     USB ERR  %lu     KEYBOARD  %s     AUDIO  %s",
        static_cast<unsigned long>(radio.bytes / 1024), static_cast<unsigned long>(radio.drops),
        static_cast<unsigned long>(radio.errors), tab5::hasKeyboard() ? "I2C" : "--",
        config.muted || config.demod == Demod::Off ? "MUTED" : tab5::headphonesPresent() ? "3.5 mm" : "SPEAKER");
}

void buildUi() {
    screen = lv_screen_active();
    lv_obj_remove_style_all(screen);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(screen, color(0), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    label(screen, 28, 20, "SPECTRUM ANALYZER", &lv_font_montserrat_16, kMuted);
    radioDot = plain(screen, 270, 25, 8, 8, kAmber);
    lv_obj_set_style_radius(radioDot, LV_RADIUS_CIRCLE, 0);
    radioText = label(screen, 290, 20, "", &lv_font_montserrat_16, kMuted);
    frequencyText = label(screen, 28, 45, "", &lv_font_montserrat_48);
    button(screen, 518, 52, 63, 49, "- STEP", [](lv_event_t*) { nudge(-1); });
    button(screen, 590, 52, 63, 49, "+ STEP", [](lv_event_t*) { nudge(1); });
    button(screen, 662, 52, 79, 49, "Tune", [](lv_event_t*) { showFrequency(); }, nullptr, kCyan);
    detectorText = button(screen, 751, 52, 119, 49, "", [](lv_event_t*) {
        config.detector = static_cast<Detector>((index(config.detector) + 1) % 4);
        apply();
    });
    demodText = button(screen, 880, 52, 71, 49, "", [](lv_event_t*) {
        config.demod = static_cast<Demod>((index(config.demod) + 1) % 8);
        apply();
    });
    audioText = button(screen, 961, 52, 76, 49, "", [](lv_event_t*) { toggleAudio(); });
    button(screen, 1047, 52, 86, 49, "Packets", [](lv_event_t*) { showPackets(); });
    button(screen, 1143, 52, 108, 49, "Settings", [](lv_event_t*) { showSettings(); });
    subtitleText = label(screen, 28, 116, "", &lv_font_montserrat_16, kMuted);
    markerText = label(screen, 595, 116, "", &lv_font_montserrat_16, kAmber);
    clipText = label(screen, 1001, 116, "", &lv_font_montserrat_16, kRed);
    button(screen, 1069, 110, 84, 29, "Peak Mkr", [](lv_event_t*) {
        peakMarker = true;
        updateMarker();
        lv_obj_invalidate(graph);
    });
    freezeText = button(screen, 1160, 110, 91, 29, "Freeze", [](lv_event_t*) {
        frozen = !frozen;
        lv_label_set_text(freezeText, frozen ? "Resume" : "Freeze");
    });
    rangeText = plain(screen, 0, kPlotY - 8, kPlotX - 4, kPlotH + 24);
    for (int i = 0; i <= 4; ++i) {
        auto* tick = label(rangeText, 0, i * (kPlotH - 1) / 4, "", &lv_font_montserrat_16, kMuted);
        lv_obj_set_width(tick, kPlotX - 14);
        lv_obj_set_style_text_align(tick, LV_TEXT_ALIGN_RIGHT, 0);
    }
    graph = plain(screen, kPlotX, kPlotY, kPlotW, kPlotH);
    lv_obj_add_event_cb(graph, drawGraph, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_event_cb(graph, [](lv_event_t*) {
        lv_point_t point;
        lv_indev_get_point(lv_indev_active(), &point);
        markerBin = std::clamp<int>((point.x - kPlotX) * kBins / kPlotW, 0, kBins - 1);
        peakMarker = false;
        updateMarker();
        lv_obj_invalidate(graph);
    }, LV_EVENT_CLICKED, nullptr);
    for (int i = 0; i <= 6; ++i) {
        const int x = kPlotX - 40 + i * (kPlotW - 1) / 6 - (i == 6 ? 14 : 0);
        tickLabels[i] = label(screen, x, 496, "", &lv_font_montserrat_16, kMuted);
        lv_obj_set_width(tickLabels[i], 82);
        lv_obj_set_style_text_align(tickLabels[i], LV_TEXT_ALIGN_CENTER, 0);
    }
    label(screen, 26, 496, "MHz", &lv_font_montserrat_16, kMuted);
    waterNow = label(screen, 26, 533, "Now", &lv_font_montserrat_16, kMuted);
    waterOlder = label(screen, 26, 632, "Older", &lv_font_montserrat_16, kMuted);
    waterfall = lv_image_create(screen);
    lv_obj_set_pos(waterfall, kPlotX, kWaterY);
    waterPixels = static_cast<uint16_t*>(heap_caps_calloc(2 * kWaterW * kWaterH, sizeof(uint16_t), MALLOC_CAP_SPIRAM));
    if (waterPixels) {
        waterImage.header.magic = LV_IMAGE_HEADER_MAGIC;
        waterImage.header.cf = LV_COLOR_FORMAT_RGB565;
        waterImage.header.w = kWaterW;
        waterImage.header.h = kWaterH;
        waterImage.header.stride = kWaterW * sizeof(uint16_t);
        waterImage.data_size = kWaterW * kWaterH * sizeof(uint16_t);
        waterImage.data = reinterpret_cast<const uint8_t*>(waterPixels);
        lv_image_set_src(waterfall, &waterImage);
    }
    plain(screen, 26, 673, 1225, 1, kLine);
    footerText = label(screen, 28, 685, "", &lv_font_montserrat_16, kMuted);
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
    setWaterfallVisibility();
}

void drawFrame(const Spectrum& frame) {
    int low = kPlotH - 1, high = 0;
    const auto includeTrace = [&](const Spectrum& view) {
        for (float db : view.db) {
            const int y = yFor(db + (fieldUnits() ? config.calibration : 0));
            low = std::min(low, y);
            high = std::max(high, y);
        }
    };
    if (haveSpectrum) includeTrace(spectrum);
    spectrum = frame;
    haveSpectrum = true;
    includeTrace(spectrum);
    updateMarker();
    lv_label_set_text(clipText, spectrum.clipped ? "ADC CLIP" : "");
    const lv_area_t dirty = {kPlotX, kPlotY + std::max(0, low - 7),
        kPlotX + kPlotW - 1, kPlotY + std::min(kPlotH - 1, high + 7)};
    lv_obj_invalidate_area(graph, &dirty);
    const uint32_t now = millis();
    if (waterPixels && config.waterfall && now - waterTime >= kWaterIntervalMs) {
        waterTime = now;
        // Write just the newest row. Its mirror keeps the visible window contiguous across wrap.
        waterHead = (waterHead + kWaterH - 1) % kWaterH;
        auto* row = waterPixels + waterHead * kWaterW;
        for (int x = 0; x < kWaterW; ++x) {
            const float db = frame.db[x * kBins / kWaterW];
            const int level = std::clamp(static_cast<int>((db - config.reference + config.range) * 255 / config.range), 0, 255);
            row[x] = row[x + kWaterH * kWaterW] = heatPalette[level];
        }
        waterImage.data = reinterpret_cast<const uint8_t*>(row);
        lv_obj_invalidate(waterfall);
    }
}

void key(const char* name) {
    Serial.printf("KEY %s\n", name);
    if (!strcasecmp(name, "ESC")) {
        closeOverlay();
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
    else if (!strcasecmp(name, "P")) showPackets();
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

void serialCommand(const char* command) {
    unsigned long hz;
    unsigned value;
    int x, y;
    if (sscanf(command, "tune %lu", &hz) == 1) tune(hz);
    else if (sscanf(command, "detector %u", &value) == 1 && value <= 3) changeOption(Option::Detector, value);
    else if (sscanf(command, "rate %u", &value) == 1 && value <= 2) changeOption(Option::Rate, value);
    else if (sscanf(command, "decoder %u", &value) == 1 && value <= 2) {
        if (!value) { if (packetMode) closeOverlay(); }
        else if (packetMode) changeOption(Option::Decoder, value);
        else {
            config.decoder = static_cast<Decoder>(value);
            showPackets();
        }
    }
    else if (sscanf(command, "tap %d %d", &x, &y) == 2 && x >= 0 && x < kWidth && y >= 0 && y < kHeight)
        tab5::injectTouch(x, y);
    else if (!strcmp(command, "mute")) { config.muted = true; apply(false); }
    else if (!strcmp(command, "unmute")) { config.muted = false; apply(false); }
    else if (!strcmp(command, "usb-cycle")) cycleUsb();
    else if (!strcmp(command, "tone")) tab5::playTestTone();
    else if (!strncmp(command, "key ", 4)) key(command + 4);
    else if (!strcmp(command, "screen")) tab5::captureDisplay();
    else if (!strcmp(command, "status")) {
        const auto audio = tab5::audioStatus();
        const Settings receiver = receiverSettings();
        Serial.printf("STATUS freq=%lu center=%lu rate=%lu live=%u iq=%llu drops=%lu usb=%lu disconnects=%lu frames=%lu peak=%.0f peak_db=%.1f waterfall=%u muted=%u jack=%u audio=%lu pcm=%u amp=%u codec=%02x ppa=%lu mode=%s decoder=%u demod=%u\n",
            static_cast<unsigned long>(receiver.frequency), static_cast<unsigned long>(iqCenter(receiver)),
            static_cast<unsigned long>(kRates[config.rate]), radio.streaming, radio.bytes,
            static_cast<unsigned long>(radio.drops), static_cast<unsigned long>(radio.errors),
            static_cast<unsigned long>(radio.reconnects),
            static_cast<unsigned long>(haveSpectrum ? spectrum.sequence : 0),
            haveSpectrum ? binFrequency(spectrum, spectrum.peak) : 0, haveSpectrum ? spectrum.db[spectrum.peak] : -150.0,
            config.waterfall, receiver.muted, tab5::headphonesPresent(), static_cast<unsigned long>(audio.blocks),
            audio.pcmPeak, audio.amplifier, audio.codecControl, static_cast<unsigned long>(tab5::acceleratedFlushes()),
            packetMode ? "packets" : "spectrum", index(receiver.decoder), index(receiver.demod));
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
    config = loadSettings();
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
    tab5::pollKeyboard(key);
    tab5::pollAudio();
    getRadioStatus(radio);
    pollUsb();
    const uint32_t now = millis();
    if (!shade) {
        if (!radio.streaming && haveSpectrum && !frozen) clearTrace();
        static Spectrum frame;
        if (!frozen && radio.streaming && now - traceTime >= kTraceIntervalMs &&
            getSpectrum(frame) && frame.generation == config.generation) {
            traceTime = now;
            drawFrame(frame);
        }
    }
    Packet packet;
    while (getPacket(packet)) {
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
        saveSettings(config);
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
