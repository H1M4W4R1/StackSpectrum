#pragma once
#include "firmware/types.hpp"

namespace analyzer {

void startRadio(const Settings& settings);
void configureRadio(const Settings& settings);
bool getSpectrum(Spectrum& spectrum);
bool getRadioStatus(RadioStatus& status);
bool getPacket(Packet& packet);
uint32_t iqCenter(const Settings& settings);
double binFrequency(const Spectrum& spectrum, int bin);

}
