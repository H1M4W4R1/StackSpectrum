#pragma once

#include <cstddef>
#include <cstdint>

namespace analyzer {

constexpr int kBins = 512;
constexpr int kFft = 1024;
constexpr int kQuasiPeakBins = kFft;
constexpr uint32_t kMinFrequency = 24000000, kMaxFrequency = 1765000000;
constexpr uint32_t kMinSweepDwell = 100, kMaxSweepDwell = 2000, kQuasiPeakSweepDwell = 500;
constexpr uint32_t kRates[] = {256000, 1024000, 2048000};
constexpr uint32_t kSteps[] = {1000, 5000, 12500, 25000, 100000, 1000000};
constexpr uint32_t kAudioRate = 32000;
constexpr uint32_t kLoRaBandwidths[] = {62500, 125000, 250000};

enum class Detector : uint8_t { Peak, Average, MaxHold, QuasiPeak };
enum class Demod : uint8_t { Off, Wfm, Nfm, Am, Ask, Ook, Fsk, Dsb };
enum class Decoder : uint8_t { Off, FixedCode, LoRa };
enum class Limit : uint8_t { Off, ClassB, ClassA, Both };
enum class DisplayView : uint8_t { Spectrum, Waterfall, Both };

struct SweepSettings {
    uint32_t start = kMinFrequency;
    uint32_t stop = kMaxFrequency;
    uint32_t dwellMs = 100;
};

struct PacketReceiverSettings {
    uint32_t frequency = 433920000;
    int16_t gain = 280;
    int16_t ppm = 0;
    uint8_t rate = 1;
    uint8_t step = 4;
};

struct Settings {
    uint32_t frequency = 100000000;
    uint8_t rate = 1;
    uint8_t step = 4;
    int16_t gain = 280; // -1 selects tuner AGC; otherwise tenths of a dB
    int16_t ppm = 0;
    int16_t calibration = 0; // dB from dBFS to dBuV/m at this frequency and gain
    int8_t reference = -10;
    uint8_t range = 80;
    uint8_t volume = 20;
    uint8_t brightness = 180;
    uint8_t ookBits = 0; // 0 selects Auto. Uses the former orientation byte in NVS.
    int8_t squelch = -85;
    uint8_t slicer = 35;
    uint8_t loraSf = 7;
    uint8_t loraBandwidth = 1;
    Detector detector = Detector::Peak;
    Demod demod = Demod::Wfm;
    Decoder decoder = Decoder::Off;
    Limit limits = Limit::Off;
    bool calibrated = false;
    bool legacyWaterfall = true; // Read when migrating a record without a display view.
    bool muted = true;
    uint16_t generation = 1;
};

struct Spectrum {
    float db[kQuasiPeakBins];
    uint32_t center = 0;
    uint32_t rate = 0;
    uint16_t generation = 0;
    uint32_t sequence = 0;
    uint16_t bins = kBins;
    uint16_t peak = 0;
    uint8_t clipped = 0;
};

struct RadioStatus {
    char text[80] = "Starting USB host";
    char model[36] = "";
    uint64_t bytes = 0;
    uint32_t drops = 0;
    uint32_t errors = 0;
    uint32_t usbTimeouts = 0;
    uint32_t reconnects = 0;
    uint32_t iqRestarts = 0;
    bool needsUsbPowerCycle = false;
    bool streaming = false;
};

struct Packet {
    uint32_t frequency = 0;
    char text[116]{};
    uint8_t payload[255]{};
    uint8_t length = 0;
    uint16_t generation = 0;
};

}
