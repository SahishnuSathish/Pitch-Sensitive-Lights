# Sound-reactive LED strip (ESP32)

An ESP32 listens through a digital microphone and lights a WS2812B strip in response. Loudness sets how many LEDs light, and an FFT finds the strongest pitch. Written in C with ESP-IDF.

## Status
- [x] Loudness-reactive lights
- [x] Pitch detection with an FFT
- [x] Color by pitch (pitch to light wavelength to RGB)
- [ ] MQTT and Home Assistant control over Tailscale

## Hardware
- ESP32 dev board (30-pin, USB-C, CP2102)
- INMP441 I2S microphone
- WS2812B LED strip, 5 V, 60 LEDs
- SN74AHCT125N level shifter (3.3 V to 5 V data)
- 330 Ω data resistor, 1000 µF capacitor
- 5 V USB-C supply with screw-terminal breakout

## Wiring
| From | To |
|---|---|
| ESP32 D13 | 74AHCT125 pin 2 |
| 74AHCT125 pin 3 | 330 Ω resistor, then strip DIN |
| D14 | mic SCK |
| D15 | mic WS |
| D32 | mic SD |
| 3V3 | mic VDD |
| GND | mic GND and L/R |

All grounds (ESP32, level shifter, strip, supply) must be connected together. Power the microphone from 3.3 V only.

## How it works
1. Read 2048 samples at 16 kHz (128 ms).
2. Take the loudest sample and scale it to 0-60 LEDs.
3. Apply a Hann window and run an FFT.
4. Pick the strongest bin. Each bin is about 7.8 Hz wide.
5. Double the frequency until it falls in the light range, convert it to a wavelength, then to RGB (Dan Bruton's approximation).

## Build
With ESP-IDF 6.1.1, from the project folder:

    idf.py build
    idf.py -p <your COM port> flash monitor
