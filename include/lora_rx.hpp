#pragma once

#include <cstdint>

namespace analyzer {

struct Complex { float re, im; };

struct LoRaPacket {
    uint8_t data[255];
    uint8_t length;
    uint8_t sync;
    uint8_t codingRate;
    bool hasCrc;
};

class LoRaReceiver {
public:
    static constexpr unsigned kMaxChips = 4096;
    static constexpr unsigned kHistory = 1u << 18;
    using Report = void (*)(const LoRaPacket&, void*);

    void reset(unsigned spreadingFactor, unsigned bandwidth, uint32_t sampleRate,
               Report report, void* context);
    void feed(Complex sample);

private:
    struct Peak { int bin; float power; float total; };
    enum class Stage { Preamble, Sync, Header, Payload };

    Complex history[kHistory];
    Complex chirp[kMaxChips], twiddle[kMaxChips / 2], fft[kMaxChips];
    uint16_t reversed[kMaxChips];
    uint8_t nibbles[530];
    unsigned chips = 0, symbol = 0, sf = 0, bandwidth = 0;
    unsigned chipsOut = 0, inputRate = 0, integration = 0;
    Complex sum{};
    uint32_t cursor = 0, next = 0, syncWindow = 0, payloadAt = 0;
    int preamble = 0;
    Peak earlier[2]{};
    int repeats[2]{};
    unsigned window = 0, nibbleCount = 0, length = 0, cr = 0;
    float correction = 0;
    bool crc = false, lowRate = false;
    uint8_t syncWord = 0;
    Stage stage = Stage::Preamble;
    Report notify = nullptr;
    void* context = nullptr;

    int modulo(int bin) const;
    int signedBin(int bin) const;
    void lookForPreamble();
    bool alignHeader();
    void readPayload();
    void finishPacket();
    Peak dechirp(uint32_t start, bool up, float shift = 0);
    void block(uint32_t start, unsigned width, bool reduced, unsigned coding, float shift, uint8_t* out);
    void searchAgain();
};

}
