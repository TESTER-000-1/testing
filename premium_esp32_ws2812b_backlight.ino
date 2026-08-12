/*
  Premium ESP32 WS2812B Backlight Controller

  Target: Arduino ESP32 + FastLED
  Input : Momentary push button wired between BUTTON_PIN and GND, using INPUT_PULLUP
  Output: WS2812B / NeoPixel RGB LEDs on LED_DATA_PIN

  Library choice: FastLED is used because it provides a mature HSV color model,
  high-quality color blending, global brightness scaling, and ESP32-compatible
  WS2812B timing support without dynamic allocation in this firmware.
*/

#include <Arduino.h>
#include <FastLED.h>
#include <Preferences.h>

// =============================================================================
// Configuration - change these constants first for your hardware/product tuning
// =============================================================================

static constexpr uint8_t LED_DATA_PIN = 5;       // WS2812B DIN GPIO; change to your data pin
static constexpr uint8_t BUTTON_PIN = 27;        // Button to GND; choose a non-boot-strap GPIO
static constexpr uint16_t LED_COUNT = 60;        // Number of LEDs in the strip/panel
static constexpr EOrder COLOR_ORDER = GRB;       // Most WS2812B strips are GRB, not RGB
static constexpr uint8_t MAX_BRIGHTNESS = 150;   // 0-255 global power/thermal/comfort limit
static constexpr uint8_t STARTUP_BRIGHTNESS = 96;

static constexpr uint16_t TRANSITION_DURATION_MS = 850;
static constexpr uint16_t STARTUP_ANIMATION_MS = 1400;
static constexpr uint16_t LOOP_FRAME_INTERVAL_MS = 12; // ~83 FPS max; smooth without wasting CPU

static constexpr uint16_t DEBOUNCE_MS = 28;
static constexpr uint16_t LONG_PRESS_MS = 850;
static constexpr uint16_t DOUBLE_CLICK_MS = 320;

static constexpr uint8_t BRIGHTNESS_STEP = 24;
static constexpr uint8_t MIN_USER_BRIGHTNESS = 24;
static constexpr uint32_t SETTINGS_SAVE_DELAY_MS = 2500; // Coalesce writes to protect flash

// Palette shaping. Increase COLOR_INDEX_STEP to move farther per click.
static constexpr uint32_t COLOR_INDEX_STEP = 1;
static constexpr uint32_t COLOR_INDEX_MODULUS = 65536UL; // 65k intentional positions before wrap
static constexpr bool INCLUDE_WHITE_ACCENTS = true;
static constexpr bool AVOID_EXTREME_SATURATION = true;
static constexpr bool ENABLE_DOUBLE_CLICK_WARM_WHITE = true;

// Conservative current estimate for FastLED power limiting. Adjust to your power supply.
static constexpr uint16_t SUPPLY_MILLIAMPS = 3500;
static constexpr uint8_t SUPPLY_VOLTS = 5;

// =============================================================================
// Hardware state
// =============================================================================

CRGB leds[LED_COUNT];
Preferences preferences;

struct PersistedSettings {
  uint32_t colorIndex = 0;
  uint8_t brightness = STARTUP_BRIGHTNESS;
};

PersistedSettings settings;

// =============================================================================
// Utility easing and color helpers
// =============================================================================

static uint8_t ease8(uint8_t x) {
  return ease8InOutCubic(x);
}

static CRGB scaleColorPreserveHue(const CRGB &color, uint8_t brightness) {
  CRGB out = color;
  out.nscale8_video(brightness);
  return out;
}

static CRGB warmWhite(uint8_t warmth) {
  // warmth 0 = cool white, 255 = candle/warm white. RGB LEDs cannot render true
  // high-CRI white, but these mixes create useful backlight white accents.
  const uint8_t r = lerp8by8(185, 255, warmth);
  const uint8_t g = lerp8by8(210, 205, warmth);
  const uint8_t b = lerp8by8(255, 145, warmth);
  return CRGB(r, g, b);
}

// =============================================================================
// Color engine
// =============================================================================

class PremiumColorEngine {
public:
  CRGB colorForIndex(uint32_t index) const {
    index %= COLOR_INDEX_MODULUS;

    // A low-discrepancy hue walk gives the user intentional variety without the
    // "random RGB" look. Nearby clicks are distinct, while the full 16-bit space
    // still covers the spectrum very densely.
    const uint16_t hue16 = static_cast<uint16_t>((index * 40503UL + (index >> 3) * 97UL) & 0xFFFF);
    const uint8_t hue = hue16 >> 8;

    // Slow aesthetic cycles shape saturation/value through rich, pastel, deep,
    // and near-white families. The sine waves avoid repetitive hard bands.
    const uint8_t satWaveA = sin8(static_cast<uint8_t>((index * 19UL) & 0xFF));
    const uint8_t satWaveB = cos8(static_cast<uint8_t>((index * 7UL + 53UL) & 0xFF));
    uint8_t saturation = lerp8by8(96, 232, qadd8(satWaveA / 2, satWaveB / 3));

    const uint8_t valWave = sin8(static_cast<uint8_t>((index * 11UL + 91UL) & 0xFF));
    uint8_t value = lerp8by8(150, 255, valWave);

    const uint8_t family = static_cast<uint8_t>((index / 17UL) % 8UL);
    switch (family) {
      case 0: saturation = 230; value = 245; break;                 // saturated jewel tones
      case 1: saturation = 145; value = 255; break;                 // premium pastels
      case 2: saturation = 205; value = 180; break;                 // deep lounge shades
      case 3: saturation = 178; value = 235; break;                 // balanced colors
      case 4: saturation = 112; value = 250; break;                 // soft/desaturated shades
      case 5: saturation = 245; value = 210; break;                 // vivid but not max-bright
      case 6: saturation = 80;  value = 255; break;                 // near-white tint family
      default: break;                                               // shaped continuous cycle
    }

    if (AVOID_EXTREME_SATURATION) {
      saturation = constrain(saturation, 58, 245);
      value = constrain(value, 135, 255);
    }

    if (INCLUDE_WHITE_ACCENTS && (index % 97UL == 0UL)) {
      return warmWhite(static_cast<uint8_t>((index * 41UL) & 0xFF));
    }

    CRGB rgb;
    hsv2rgb_rainbow(CHSV(hue, saturation, value), rgb);
    return rgb;
  }
};

PremiumColorEngine colorEngine;

// =============================================================================
// Button handling
// =============================================================================

class ButtonHandler {
public:
  enum class Event : uint8_t { None, ShortPress, LongPress, DoubleClick };

  void begin() {
    pinMode(BUTTON_PIN, INPUT_PULLUP);
    stableState_ = rawState_ = digitalRead(BUTTON_PIN);
    lastRawChangeMs_ = millis();
  }

  Event update(uint32_t now) {
    const bool raw = digitalRead(BUTTON_PIN);
    if (raw != rawState_) {
      rawState_ = raw;
      lastRawChangeMs_ = now;
    }

    if ((now - lastRawChangeMs_) >= DEBOUNCE_MS && rawState_ != stableState_) {
      stableState_ = rawState_;
      if (isPressed()) {
        pressStartMs_ = now;
        longReported_ = false;
      } else {
        if (!longReported_) {
          if (clickPending_ && (now - lastReleaseMs_) <= DOUBLE_CLICK_MS) {
            clickPending_ = false;
            return Event::DoubleClick;
          }
          clickPending_ = true;
          lastReleaseMs_ = now;
        }
      }
    }

    if (isPressed() && !longReported_ && (now - pressStartMs_) >= LONG_PRESS_MS) {
      longReported_ = true;
      clickPending_ = false;
      return Event::LongPress;
    }

    if (clickPending_ && (now - lastReleaseMs_) > DOUBLE_CLICK_MS) {
      clickPending_ = false;
      return Event::ShortPress;
    }

    return Event::None;
  }

private:
  bool isPressed() const { return stableState_ == LOW; }

  bool rawState_ = HIGH;
  bool stableState_ = HIGH;
  bool longReported_ = false;
  bool clickPending_ = false;
  uint32_t lastRawChangeMs_ = 0;
  uint32_t pressStartMs_ = 0;
  uint32_t lastReleaseMs_ = 0;
};

ButtonHandler button;

// =============================================================================
// Animation / transition engine
// =============================================================================

class TransitionEngine {
public:
  void begin(const CRGB &initial) {
    current_ = target_ = initial;
    active_ = false;
    fill_solid(leds, LED_COUNT, scaleColorPreserveHue(current_, settings.brightness));
    FastLED.show();
  }

  void transitionTo(const CRGB &target, uint32_t now, uint16_t durationMs = TRANSITION_DURATION_MS) {
    start_ = current_;
    target_ = target;
    startMs_ = now;
    durationMs_ = durationMs == 0 ? 1 : durationMs;
    active_ = true;
  }

  void update(uint32_t now) {
    if (active_) {
      const uint32_t elapsed = now - startMs_;
      if (elapsed >= durationMs_) {
        current_ = target_;
        active_ = false;
      } else {
        const uint8_t amount = ease8(static_cast<uint8_t>((elapsed * 255UL) / durationMs_));
        current_ = blend(start_, target_, amount);
      }
    }

    fill_solid(leds, LED_COUNT, scaleColorPreserveHue(current_, settings.brightness));
    FastLED.show();
  }

  const CRGB &currentColor() const { return current_; }

private:
  CRGB start_ = CRGB::Black;
  CRGB current_ = CRGB::Black;
  CRGB target_ = CRGB::Black;
  bool active_ = false;
  uint32_t startMs_ = 0;
  uint16_t durationMs_ = TRANSITION_DURATION_MS;
};

TransitionEngine transition;

// =============================================================================
// Persistence
// =============================================================================

bool savePending = false;
uint32_t saveRequestedMs = 0;

static void requestSettingsSave(uint32_t now) {
  savePending = true;
  saveRequestedMs = now;
}

static void loadSettings() {
  preferences.begin("backlight", false);
  settings.colorIndex = preferences.getUInt("color", 0) % COLOR_INDEX_MODULUS;
  settings.brightness = preferences.getUChar("bright", STARTUP_BRIGHTNESS);
  settings.brightness = constrain(settings.brightness, MIN_USER_BRIGHTNESS, MAX_BRIGHTNESS);
}

static void serviceSettingsSave(uint32_t now) {
  if (!savePending || (now - saveRequestedMs) < SETTINGS_SAVE_DELAY_MS) {
    return;
  }
  preferences.putUInt("color", settings.colorIndex);
  preferences.putUChar("bright", settings.brightness);
  savePending = false;
}

// =============================================================================
// Product behavior
// =============================================================================

static void runStartupAnimation() {
  const CRGB target = colorEngine.colorForIndex(settings.colorIndex);
  const uint32_t start = millis();
  while ((millis() - start) < STARTUP_ANIMATION_MS) {
    const uint32_t elapsed = millis() - start;
    const uint8_t phase = ease8(static_cast<uint8_t>((elapsed * 255UL) / STARTUP_ANIMATION_MS));
    const uint16_t sparklePos = static_cast<uint16_t>((elapsed * LED_COUNT) / STARTUP_ANIMATION_MS);
    CRGB frame = blend(CRGB::Black, target, phase);
    frame.nscale8_video(settings.brightness);
    fill_solid(leds, LED_COUNT, frame);
    if (LED_COUNT > 0) {
      leds[sparklePos % LED_COUNT] += CRGB(18, 18, 18);
    }
    FastLED.show();
    delay(8); // Startup only; loop operation remains fully non-blocking.
  }
}

static void nextPremiumColor(uint32_t now) {
  settings.colorIndex = (settings.colorIndex + COLOR_INDEX_STEP) % COLOR_INDEX_MODULUS;
  transition.transitionTo(colorEngine.colorForIndex(settings.colorIndex), now);
  requestSettingsSave(now);
}

static void adjustBrightness(uint32_t now) {
  uint16_t next = settings.brightness + BRIGHTNESS_STEP;
  if (next > MAX_BRIGHTNESS) {
    next = MIN_USER_BRIGHTNESS;
  }
  settings.brightness = static_cast<uint8_t>(next);
  requestSettingsSave(now);
}

static void specialWarmWhite(uint32_t now) {
  settings.colorIndex = (((settings.colorIndex / 97UL) + 1UL) * 97UL) % COLOR_INDEX_MODULUS;
  transition.transitionTo(colorEngine.colorForIndex(settings.colorIndex), now, TRANSITION_DURATION_MS + 250);
  requestSettingsSave(now);
}

// =============================================================================
// Setup and main loop
// =============================================================================

void setup() {
  loadSettings();

  FastLED.addLeds<WS2812B, LED_DATA_PIN, COLOR_ORDER>(leds, LED_COUNT);
  FastLED.setCorrection(TypicalLEDStrip);
  FastLED.setDither(MAX_BRIGHTNESS < 255);
  FastLED.setBrightness(255); // Firmware applies calibrated brightness per pixel.
  FastLED.setMaxPowerInVoltsAndMilliamps(SUPPLY_VOLTS, SUPPLY_MILLIAMPS);
  FastLED.clear(true);

  button.begin();
  runStartupAnimation();
  transition.begin(colorEngine.colorForIndex(settings.colorIndex));
}

void loop() {
  const uint32_t now = millis();

  switch (button.update(now)) {
    case ButtonHandler::Event::ShortPress:
      nextPremiumColor(now);
      break;
    case ButtonHandler::Event::LongPress:
      adjustBrightness(now);
      break;
    case ButtonHandler::Event::DoubleClick:
      if (ENABLE_DOUBLE_CLICK_WARM_WHITE) {
        specialWarmWhite(now);
      } else {
        nextPremiumColor(now);
      }
      break;
    case ButtonHandler::Event::None:
      break;
  }

  static uint32_t lastFrameMs = 0;
  if ((now - lastFrameMs) >= LOOP_FRAME_INTERVAL_MS) {
    lastFrameMs = now;
    transition.update(now);
  }

  serviceSettingsSave(now);
}
