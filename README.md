# STM8S003F3P6TR WS2812 Example (Cosmic + STVD)

This repository contains a minimal `main.c` example to drive a WS2812 LED strip from **STM8S003F3P6TR** using bit-banging.

## Target/toolchain
- MCU: STM8S003F3P6TR
- IDE: STVD
- Compiler: Cosmic C for STM8
- Clock: 16 MHz HSI (configured in code)
- Data output pin: `PD3` (change `WS_PIN_MASK` in `main.c` if required)
- LED count: `10` RGB LEDs (`LED_COUNT`)

## Effect implemented
- Breathing effect on all 10 LEDs using a brightness ramp (fade in/out).
- Color sequence: red -> green -> blue -> white.

## How to use in STVD
1. Create/open an STM8 Cosmic project in STVD.
2. Add `main.c` to the project.
3. Ensure the device header `iostm8s003f3.h` is available in Cosmic include paths.
4. Build and flash.

## Notes
- WS2812 timing is very sensitive. If LEDs are unstable, tune the NOP counts in:
  - `ws_send_bit_1()`
  - `ws_send_bit_0()`
- Keep interrupts disabled while sending each full LED frame (already done in `ws_show_rgb`).
- Breath speed/brightness can be tuned with:
  - `BREATH_MAX`
  - `BREATH_STEP_DELAY_US`
