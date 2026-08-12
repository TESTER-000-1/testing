# Premium ESP32 WS2812B Backlight Firmware

This repository contains production-oriented Arduino ESP32 firmware for a premium push-button controlled WS2812B RGB backlight.

## Requirements analysis

The firmware is designed for a single ESP32 GPIO driving a WS2812B LED chain and one physical button connected from a GPIO to ground with `INPUT_PULLUP`. The user interaction is intentionally simple and reliable: short press advances to the next premium color, long press changes brightness, and double click selects a warm-white accent.

## ESP32 and WS2812B reliability considerations

WS2812B LEDs require tight one-wire timing, substantial 5 V current, and a clean shared reference between the ESP32 and LED power supply. The firmware uses FastLED's ESP32-compatible WS2812B driver and avoids blocking delays during normal operation so button handling stays responsive while transitions are running. The code also applies global power limiting and a configurable brightness ceiling to reduce current spikes.

Recommended hardware practices:

- Use a 5 V power supply sized for the LED count. A full-white WS2812B can draw roughly 60 mA per LED.
- Connect ESP32 ground and LED power-supply ground together.
- Add a large electrolytic capacitor, typically 1000 µF or greater, across 5 V and GND near the first LED.
- Add a 220-470 ohm resistor in series with the data line near the first LED.
- Keep the data wire short. For longer runs, use a 3.3 V to 5 V logic-level shifter such as 74AHCT125/74HCT245.
- Inject power at multiple points for long strips to avoid voltage drop and color shift.
- Avoid ESP32 boot-strapping pins for the button or LED data in production hardware unless you fully understand the boot-mode implications.

## Architecture

The firmware is split into clear sections:

- Configuration and hardware definitions
- HSV-based premium color engine
- Debounced button handling with short, long, and double-click events
- Non-blocking transition engine with eased color blending
- Brightness limiting and adjustment
- ESP32 Preferences persistence with delayed/coalesced flash writes
- Setup and loop orchestration

## Library choice

FastLED is used because it provides mature HSV-to-RGB conversion, `CRGB` blending, temporal dithering, global power management helpers, and ESP32-compatible WS2812B timing support. Install **FastLED** from the Arduino Library Manager before compiling.

## Constants to configure

Edit the top of `premium_esp32_ws2812b_backlight.ino`:

- `LED_DATA_PIN`: ESP32 GPIO connected to WS2812B DIN.
- `BUTTON_PIN`: ESP32 GPIO connected to the button; the other side of the button goes to GND.
- `LED_COUNT`: number of LEDs.
- `COLOR_ORDER`: usually `GRB` for WS2812B.
- `MAX_BRIGHTNESS`: global brightness/power ceiling.
- `SUPPLY_MILLIAMPS`: current limit used by FastLED power management.
- `TRANSITION_DURATION_MS`: smooth color-transition duration.

## Button behavior

The button uses `INPUT_PULLUP`, so released reads HIGH and pressed reads LOW. Debouncing is time-based and event-driven:

- Short press: advances to the next generated premium color.
- Long press: cycles through brightness levels.
- Double click: transitions to a warm-white accent when enabled.

Short presses are confirmed after the double-click window so accidental bounce is ignored and double-clicks are recognized cleanly.

## Color-generation system

The color engine generates deterministic, intentional colors rather than random RGB values. It walks through a 65,536-position virtual palette using a low-discrepancy hue sequence so adjacent button presses feel varied while the complete sequence densely covers the HSV color space. Slow sine/cosine shaping and rotating color families vary saturation and value to produce saturated jewel tones, pastels, deep lounge colors, subtle near-whites, warm colors, cool colors, teals, blues, purples, pinks, ambers, yellows, and greens. Optional warm/cool white RGB mixtures are inserted as premium accent colors.

## Persistence

The ESP32 `Preferences` NVS store saves the current color index and brightness. Writes are delayed and coalesced by `SETTINGS_SAVE_DELAY_MS`, so flash is not written every frame or every animation step.

## Upload

Open `premium_esp32_ws2812b_backlight.ino` in Arduino IDE, select an ESP32 board, install FastLED, configure the constants for your hardware, and upload.
