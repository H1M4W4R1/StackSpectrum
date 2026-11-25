# Analizator widma na M5Stack Tab5

Firmware Arduino dla ESP32-P4. Tab5 odbiera próbki IQ z RTL-SDR w USB-A, rysuje widmo i waterfall w LVGL oraz odtwarza demodulowany kanał. Klawiatura Tab5 korzysta z Ext.Port1 I²C. Ekran jest ustawiony poziomo, z klawiaturą pod ekranem.

## Uruchomienie

1. Podłącz RTL-SDR do USB-A w Tab5, a Tab5 do komputera przez USB-C.
2. Zbuduj firmware poleceniem `pio run -e tab5`.
3. Wgraj go poleceniem `pio run -e tab5 -t upload --upload-port COM24`. Podstaw numer portu z `pio device list`.
4. Przytrzymaj częstotliwość i wpisz wartość w MHz. Po uruchomieniu strumienia nagłówek pokaże `Live IQ`, a diody klawiatury zaświecą się na turkusowo.

Jeżeli po wgraniu przez USB Serial/JTAG Tab5 pozostał w trybie pobierania, uruchom go ponownie przyciskiem zasilania. W esptool 5 można też użyć `esptool --chip esp32p4 --port COM24 --after watchdog-reset read-mac`. Jeżeli konsola Windows przerywa wgrywanie na znakach pasków postępu, uruchom PlatformIO przez `python -X utf8 -m platformio` z jego środowiska Pythona.

## Obsługa

| Funkcja | Sterowanie |
| --- | --- |
| Strojenie | Przeciągnij po częstotliwości, aby zmieniać ją o ustawiony krok. Przytrzymaj wartość, naciśnij `F` lub wpisz cyfrę, aby otworzyć klawiaturę ekranową. Strzałki lewo/prawo zmieniają częstotliwość o krok, góra/dół o dziesięć kroków. |
| Widmo | Przeciągnij wykres w poziomie, aby przestroić odbiornik. Dotknij śladu, aby ustawić marker. Zmień detektor, aby wrócić do śledzenia maksimum. `Freeze` zatrzymuje widok. Kreska turkusowa wskazuje częstotliwość kanału demodulacji. |
| Widok | Otwórz zębatkę i wybierz `Spectrum`, `Waterfall` lub `Both` w polu `Display view`. |
| Audio | W ustawieniach wybierz `Mute`, `Speaker` albo `Headphones` w polu `Audio output`. `M` włącza lub wycisza odsłuch. Głośnik Tab5 korzysta z tego samego sygnału co jack 3,5 mm, więc w trybie `Speaker` podłączone słuchawki też odbierają dźwięk. Po starcie dźwięk jest wyciszony. |
| Konfiguracja | Zębatka w prawym górnym rogu lub `S` otwiera ustawienia bieżącego trybu. Ustawienia zapisują się w NVS, a wyciszenie wraca przy każdym starcie. |
| Dekodowanie | `Packets` lub `P` przełącza na pełnoekranowy odbiór pakietów. Presety 315/433,92 MHz wybierają dekoder EV1527, a 868,1/915 MHz wybierają LoRa. Zębatka otwiera próg OOK albo parametry LoRa. `Spectrum` przywraca ustawienia i stan odsłuchu analizatora. |
| Diody klawiatury | Turkusowy oznacza aktywny strumień IQ, bursztynowy oczekiwanie lub ponowne łączenie, a czerwony cykl zasilania USB-A. |

Detektory obejmują Peak, uśrednianie mocy, Max Hold i przybliżony Quasi-Peak z pasmem 120 kHz. Odsłuch mono obsługuje WFM, NFM, AM, ASK, OOK, FSK przez dyskryminator częstotliwości oraz demodulację iloczynową DSB. Przepływ próbek, utracone bloki i błędy transferów USB są dostępne przez polecenie szeregowe `status`.

## EMI i dekodery

- Linie promieniowane CISPR 32 dla klas A i B obejmują 30–1000 MHz przy 10 m. W ustawieniach widma wybierz stałe wzmocnienie, włącz `Field calibration` i wprowadź korektę w dB wyznaczoną dla anteny, kabla, częstotliwości i wzmocnienia. Skala dBµV/m i Quasi-Peak służą do oceny orientacyjnej w aktualnym wycinku widma. [Limity CISPR 32](https://www.analog.com/en/resources/technical-articles/reducing-radiated-emi-for-the-cispr32compliant-nanopower-buck-converter-with-the-max38643.html) · [Parametry detektora Quasi-Peak](https://scdn.rohde-schwarz.com/ur/pws/dl_downloads/dl_common_library/dl_manuals/dl_user_manual/ESCI_OperatingManual_en_03.pdf)
- Dekoder pilotów rozpoznaje powtarzane stałe ramki OOK 24 bit w formacie EV1527 i zbliżonych. Panel wyświetla kod, identyfikator i kod przycisku.
- LoRa odbiera jawny nagłówek PHY, SF7–SF12 i pasma 62,5, 125 lub 250 kHz. Ustaw właściwą częstotliwość, SF i pasmo nadajnika. Dla 250 kHz ustaw próbkowanie co najmniej 1,024 MS/s. Panel pokazuje początek ładunku, a konsola USB wypisuje cały ładunek szesnastkowo. Zaszyfrowany ładunek LoRaWAN pozostaje zaszyfrowany.
- Zgodność odbiorników zależy od układu tunera i profilu USB. Sterownik ma profile m.in. dla RTL-SDR Blog V3/V3c, V4, V4L i Nooelec NESDR SMArt V5. [Profile esp-rtl-sdr](https://github.com/hardcoreerik/esp-rtl-sdr/blob/bf99e997f396623c017ae7db213db5903950a208/docs/PROFILES.md)

Monitor szeregowy pracuje z prędkością 115200. Polecenie `status` pokazuje m.in. liczbę utrat połączenia USB, szczytowy poziom próbek PCM i licznik rotacji obrazu przez PPA. `usb-cycle` ponawia zasilanie odbiornika. `tone` odtwarza krótki sygnał kontrolny przy włączonym odsłuchu.

## Struktura firmware

- `src/drivers/` obsługuje USB SDR, ekran, audio i klawiaturę Tab5.
- `src/ui/` zawiera ekran LVGL i panel ustawień.
- `src/firmware/` zawiera DSP i zapis konfiguracji, a `src/firmware/decoders/` zawiera dekodery EV1527 i LoRa.

Na rdzeniu 0 host USB i DSP pracują w osobnych zadaniach. Rdzeń 1 obsługuje LVGL i wyjście audio I²S. Zadania odbiornika przekazują sobie bufory IQ z metadanymi ciągłości strumienia. Sprzętowy DMA obsługuje USB i I²S, a PPA obraca fragmenty obrazu bezpośrednio do bufora skanowania DSI. [USB Scatter/Gather DMA](https://docs.espressif.com/projects/esp-idf/en/v5.5.5/esp32p4/api-reference/peripherals/usb_host/usb_host_notes_dwc_otg.html) · [Pixel-Processing Accelerator](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32p4/api-reference/peripherals/ppa.html)

## Zależności

[PlatformIO z pioarduino](https://github.com/pioarduino/platform-espressif32), [LVGL](https://github.com/lvgl/lvgl), [M5Unified](https://github.com/m5stack/M5Unified), [M5GFX](https://github.com/m5stack/M5GFX) oraz [esp-rtl-sdr](https://github.com/hardcoreerik/esp-rtl-sdr) (AGPL-3.0-only). Informacja o licencji wykorzystanych procedur LoRa jest w [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
