# Spectrum Analyzer for M5Stack Tab5

Arduino firmware for the ESP32-P4. The Tab5 receives IQ samples from an RTL-SDR plugged into USB-A, draws the spectrum and waterfall in LVGL, and plays the demodulated channel. The Tab5 keyboard connects to Ext.Port1 over I²C. The display runs in landscape orientation with the keyboard below it.

## Getting started

1. Plug the RTL-SDR into the Tab5’s USB-A port and connect the Tab5 to your computer over USB-C.
2. Build the firmware with `pio run -e tab5`.
3. Upload it with `pio run -e tab5 -t upload --upload-port COM24`. Replace `COM24` with the port shown by `pio device list`.
4. Press and hold the frequency readout, then enter a value in MHz. Once samples start streaming, the header shows `Live IQ` and the keyboard LEDs turn cyan.

If the Tab5 stays in download mode after uploading over USB Serial/JTAG, restart it with the power button. With esptool 5, you can also run `esptool --chip esp32p4 --port COM24 --after watchdog-reset read-mac`. If the Windows console interrupts an upload while rendering progress bars, run PlatformIO from its Python environment with `python -X utf8 -m platformio`.

## Controls

| Feature | Control |
| --- | --- |
| Tuning | Drag across the frequency readout to tune in increments of the selected step. Press and hold the readout, press `F`, or type a digit to open the on-screen keypad. Left and right arrows tune by one step. Up and down arrows tune by ten steps. |
| Spectrum | Drag the plot horizontally to tune the receiver. Tap the trace to place a marker. Change the detector to resume peak tracking. `Freeze` pauses the view. The cyan line marks the demodulation frequency. |
| Range and sweep | Tap `Range / Sweep` and enter the start and stop frequencies in MHz. `Apply fixed range` bounds manual tuning and shows the part of the range covered by the live receiver. `Start sweep` scans the full range repeatedly. |
| View | Open the gear menu and choose `Spectrum`, `Waterfall`, or `Both` under `Display view`. |
| Audio | Choose `Mute`, `Speaker`, or `Headphones` under `Audio output`. Press `M` to toggle audio. The Tab5 speaker shares its signal with the 3.5 mm jack, so headphones plugged in during `Speaker` mode also play audio. Audio starts muted. |
| Settings | Tap the gear in the top-right corner or press `S` to open settings for the current mode. Settings are saved in NVS. Audio returns to muted on each startup. |
| Packet decoding | Tap `Packets` or press `P` to open the full-screen packet receiver. Choose `OOK` or `LoRa` from the dropdown on the right. The 315 and 433.92 MHz presets select OOK. The 868.1 and 915 MHz presets select LoRa. The gear opens the selected decoder’s settings. Tap `Spectrum` to restore the analyzer’s settings and audio state. |
| Keyboard LEDs | Cyan indicates an active IQ stream. Amber indicates waiting or reconnecting. Red indicates a USB-A power cycle. |

MHz readouts show two decimal places. Manual tuning also supports finer keypad entries and tuning steps. A sweep retunes the SDR across the range and updates the trace and waterfall after each pass. The display shows progress by tuner step. Set the dwell from 100 to 2,000 ms per step. Higher sample rates cover more spectrum per step. A sweep pauses demodulated audio, and `Stop sweep` restores fixed tuning.

The detectors include Peak, power averaging, Max Hold, and an approximate Quasi-Peak detector. Quasi-Peak evaluates 1,024 frequency points per live span with a 120 kHz measurement bandwidth. Quasi-Peak sweeps use a minimum dwell of 500 ms and a minimum sample rate of 1.024 MS/s. Mono audio supports WFM, NFM, AM, ASK, OOK, FSK through a frequency discriminator, and DSB through a product detector. The `status` serial command reports IQ throughput, dropped blocks, and USB transfer errors.

## EMI and decoders

- The CISPR 32 Class A and Class B radiated limit lines cover 30–1000 MHz at 10 m. In the spectrum settings, select a fixed gain, enable `Field calibration`, and enter the correction in dB determined for the antenna, cable, frequency, and gain. The dBµV/m scale and Quasi-Peak detector provide an approximate assessment within the current span. [CISPR 32 limits](https://www.analog.com/en/resources/technical-articles/reducing-radiated-emi-for-the-cispr32compliant-nanopower-buck-converter-with-the-max38643.html) · [Quasi-Peak detector parameters](https://scdn.rohde-schwarz.com/ur/pws/dl_downloads/dl_common_library/dl_manuals/dl_user_manual/ESCI_OperatingManual_en_03.pdf)
- The OOK decoder recognizes repeated fixed-code frames with EV1527-style pulse timing. Under `Frame width (bits)`, leave `Auto` selected to detect widths from 8 to 64 bits, or select a fixed width in that range. The decoder requires two consecutive matching frames and displays their width and hexadecimal code. For 24-bit frames it also shows the transmitter ID and button code.
- LoRa supports explicit PHY headers, SF7–SF12, and 62.5, 125, or 250 kHz bandwidths. Match the transmitter’s frequency, spreading factor, and bandwidth. For 250 kHz, select a sample rate of at least 1.024 MS/s. The panel shows the start of the payload and the USB console prints it in full as hexadecimal. Encrypted LoRaWAN payloads remain encrypted.
- Receiver compatibility depends on the tuner and USB profile. The driver includes profiles for the RTL-SDR Blog V3/V3c, V4, V4L, and Nooelec NESDR SMArt V5. [esp-rtl-sdr profiles](https://github.com/hardcoreerik/esp-rtl-sdr/blob/bf99e997f396623c017ae7db213db5903950a208/docs/PROFILES.md)

## Serial diagnostics

The serial monitor runs at 115200 baud. The `status` command includes counts for USB disconnects, USB transfer timeouts, and IQ watchdog restarts, as well as peak PCM level and PPA display rotations. An `IQ STALL` line records the USB and IQ idle times, transfer and drop counters, and last sample metadata before a watchdog restart. `usb-cycle` cycles power to the receiver. `tone` plays a short test tone when audio is enabled.

## Firmware layout

- `src/drivers/` handles the USB SDR, display, audio, and Tab5 keyboard.
- `src/ui/` contains the LVGL interface and settings panel.
- `src/firmware/` contains DSP and settings persistence, and `src/firmware/decoders/` contains the OOK and LoRa decoders.

The USB host and DSP run as separate tasks on core 0. Core 1 handles LVGL and I²S audio output. Receiver tasks pass IQ buffers with stream continuity metadata. Hardware DMA handles USB and I²S, and the PPA rotates image regions directly into the DSI scanout buffer. [USB Scatter/Gather DMA](https://docs.espressif.com/projects/esp-idf/en/v5.5.5/esp32p4/api-reference/peripherals/usb_host/usb_host_notes_dwc_otg.html) · [Pixel-Processing Accelerator](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32p4/api-reference/peripherals/ppa.html)

## Dependencies

[PlatformIO with pioarduino](https://github.com/pioarduino/platform-espressif32), [LVGL](https://github.com/lvgl/lvgl), [M5Unified](https://github.com/m5stack/M5Unified), [M5GFX](https://github.com/m5stack/M5GFX), and [esp-rtl-sdr](https://github.com/hardcoreerik/esp-rtl-sdr) (AGPL-3.0-only). See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for licensing information on the LoRa routines.
