#include <Arduino.h>

#if __has_include("driver/i2s_std.h")
  #include "driver/i2s_std.h"
  #define HAS_I2S_STD_API 1
#else
  #include "driver/i2s.h"
  #define HAS_I2S_STD_API 0
#endif

// ============================================================
//                     CONFIGURATION
// ============================================================
namespace AudioConfig {

// Test runtime.
static constexpr uint32_t kRunDurationMs = 10000;

// Audio format.
static constexpr uint32_t kSampleRateHz = 16000;
static constexpr uint8_t  kMicBitsPerSample = 32;  // INMP441 native.
static constexpr uint8_t  kDacBitsPerSample = 16;  // MAX98357A effective output.
static constexpr uint8_t  kChannels = 1;           // Mono in/out.

// DMA tuning for low-latency and stable streaming.
// 8 x 256-sample buffers is usually a good balance on ESP32.
static constexpr uint16_t kDmaFrameCount = 256;
static constexpr uint8_t  kDmaDescCount = 8;

// GPIO mapping: INMP441 (RX).
static constexpr gpio_num_t kMicWsPin   = GPIO_NUM_25; // LRCLK / WS
static constexpr gpio_num_t kMicBclkPin = GPIO_NUM_26; // SCK / BCLK
static constexpr gpio_num_t kMicDataPin = GPIO_NUM_22; // SD

// GPIO mapping: MAX98357A (TX).
static constexpr gpio_num_t kDacWsPin   = GPIO_NUM_27; // LRC / WS
static constexpr gpio_num_t kDacBclkPin = GPIO_NUM_14; // BCLK
static constexpr gpio_num_t kDacDataPin = GPIO_NUM_13; // DIN

// Signal processing controls.
static constexpr bool  kEnableDcRemoval     = true;
static constexpr bool  kEnableGain          = true;
static constexpr float kDigitalGain         = 1.2f; // Keep conservative for clipping margin.
static constexpr bool  kEnableSoftLimiter   = true;
static constexpr bool  kEnableLowPassFilter = true;

// Optional simple one-pole low-pass smoothing coefficient.
// 0.0 -> no smoothing, 1.0 -> heavy smoothing.
static constexpr float kLowPassAlpha = 0.15f;

// Diagnostics print period.
static constexpr uint32_t kDiagnosticsPeriodMs = 1000;

// Audio chunk length in samples. Static only (no heap allocations in loop).
static constexpr size_t kChunkSamples = 256;

} // namespace AudioConfig

// ============================================================
//                     RUNTIME DIAGNOSTICS
// ============================================================
struct AudioDiagnostics {
  uint64_t totalBytesRead = 0;
  uint64_t totalBytesWritten = 0;
  uint32_t readUnderruns = 0;
  uint32_t writeUnderruns = 0;
  uint32_t processingCycles = 0;
  uint32_t startMs = 0;
  uint32_t lastDiagMs = 0;
};

// ============================================================
//                   AUDIO ENGINE CLASS
// ============================================================
class AudioLoopbackEngine {
public:
  bool begin();
  void service();
  bool isCompleted() const { return completed_; }

private:
  bool initI2S();
  void stopI2S();
  void processBlock(int32_t* in32, int16_t* out16, size_t samples);
  int16_t processSample(int32_t raw);
  int16_t softLimit(int32_t sample);
  void printDiagnostics(bool force = false);

private:
#if HAS_I2S_STD_API
  i2s_chan_handle_t rxHandle_ = nullptr;
  i2s_chan_handle_t txHandle_ = nullptr;
#else
  static constexpr i2s_port_t kRxPort = I2S_NUM_0;
  static constexpr i2s_port_t kTxPort = I2S_NUM_1;
#endif

  AudioDiagnostics diag_{};

  // Persistent filter states.
  float dcEstimate_ = 0.0f;
  float lpState_ = 0.0f;

  bool running_ = false;
  bool completed_ = false;
};

// ============================================================
//                    STATIC AUDIO BUFFERS
// ============================================================
// 32-bit raw mic chunk and 16-bit playback chunk.
// Static lifetime prevents fragmentation/jitter from heap use.
static int32_t gMicRawBuffer[AudioConfig::kChunkSamples];
static int16_t gDacOutBuffer[AudioConfig::kChunkSamples];

bool AudioLoopbackEngine::begin() {
  Serial.println("[Audio] Initializing full-duplex loopback...");

  if (!initI2S()) {
    Serial.println("[Audio] ERROR: I2S initialization failed.");
    return false;
  }

  diag_.startMs = millis();
  diag_.lastDiagMs = diag_.startMs;
  running_ = true;

  Serial.printf("[Audio] Started: SR=%lu Hz, Mic=%u-bit, DAC=%u-bit\n",
                static_cast<unsigned long>(AudioConfig::kSampleRateHz),
                AudioConfig::kMicBitsPerSample,
                AudioConfig::kDacBitsPerSample);
  return true;
}

void AudioLoopbackEngine::service() {
  if (!running_) {
    return;
  }

  const uint32_t now = millis();
  const uint32_t elapsed = now - diag_.startMs;

  if (elapsed >= AudioConfig::kRunDurationMs) {
    stopI2S();
    running_ = false;
    completed_ = true;
    printDiagnostics(true);
    Serial.printf("[Audio] Completed %lu ms loopback test successfully.\n",
                  static_cast<unsigned long>(elapsed));
    return;
  }

  // Keep read/write calls short to minimize blocking and reduce latency.
  size_t bytesRead = 0;
  size_t bytesWritten = 0;

#if HAS_I2S_STD_API
  esp_err_t rxErr = i2s_channel_read(
      rxHandle_,
      gMicRawBuffer,
      sizeof(gMicRawBuffer),
      &bytesRead,
      5 /* timeout ms */);

  if (rxErr == ESP_ERR_TIMEOUT || bytesRead == 0) {
    diag_.readUnderruns++;
  } else if (rxErr != ESP_OK) {
    Serial.printf("[Audio] RX error: %s\n", esp_err_to_name(rxErr));
    diag_.readUnderruns++;
    return;
  }
#else
  esp_err_t rxErr = i2s_read(
      kRxPort,
      gMicRawBuffer,
      sizeof(gMicRawBuffer),
      &bytesRead,
      pdMS_TO_TICKS(5));

  if (rxErr != ESP_OK || bytesRead == 0) {
    if (rxErr != ESP_OK) {
      Serial.printf("[Audio] RX error: %s\n", esp_err_to_name(rxErr));
    }
    diag_.readUnderruns++;
  }
#endif

  if (bytesRead > 0) {
    const size_t sampleCount = bytesRead / sizeof(int32_t);
    processBlock(gMicRawBuffer, gDacOutBuffer, sampleCount);

#if HAS_I2S_STD_API
    esp_err_t txErr = i2s_channel_write(
        txHandle_,
        gDacOutBuffer,
        sampleCount * sizeof(int16_t),
        &bytesWritten,
        5 /* timeout ms */);

    if (txErr == ESP_ERR_TIMEOUT || bytesWritten == 0) {
      diag_.writeUnderruns++;
    } else if (txErr != ESP_OK) {
      Serial.printf("[Audio] TX error: %s\n", esp_err_to_name(txErr));
      diag_.writeUnderruns++;
      return;
    }
#else
    esp_err_t txErr = i2s_write(
        kTxPort,
        gDacOutBuffer,
        sampleCount * sizeof(int16_t),
        &bytesWritten,
        pdMS_TO_TICKS(5));

    if (txErr != ESP_OK || bytesWritten == 0) {
      if (txErr != ESP_OK) {
        Serial.printf("[Audio] TX error: %s\n", esp_err_to_name(txErr));
      }
      diag_.writeUnderruns++;
    }
#endif

    diag_.totalBytesRead += bytesRead;
    diag_.totalBytesWritten += bytesWritten;
    diag_.processingCycles++;
  }

  printDiagnostics(false);
}

void AudioLoopbackEngine::processBlock(int32_t* in32, int16_t* out16, size_t samples) {
  for (size_t i = 0; i < samples; ++i) {
    out16[i] = processSample(in32[i]);
  }
}

int16_t AudioLoopbackEngine::processSample(int32_t raw) {
  // INMP441 is typically left-justified 24-bit in 32-bit frame.
  // Shift down to signed 24-bit equivalent domain first.
  int32_t s24 = raw >> 8;

  // DC offset removal via running-average high-pass style correction.
  if (AudioConfig::kEnableDcRemoval) {
    constexpr float dcTrack = 0.0015f;
    dcEstimate_ = (1.0f - dcTrack) * dcEstimate_ + dcTrack * static_cast<float>(s24);
    s24 = static_cast<int32_t>(static_cast<float>(s24) - dcEstimate_);
  }

  // Convert 24-bit-ish sample to 16-bit with rounding.
  int32_t s16 = (s24 + (1 << 7)) >> 8;

  if (AudioConfig::kEnableGain) {
    s16 = static_cast<int32_t>(static_cast<float>(s16) * AudioConfig::kDigitalGain);
  }

  if (AudioConfig::kEnableSoftLimiter) {
    return softLimit(s16);
  }

  // Hard clamp if limiter disabled.
  if (s16 > 32767) s16 = 32767;
  if (s16 < -32768) s16 = -32768;

  int16_t y = static_cast<int16_t>(s16);

  if (AudioConfig::kEnableLowPassFilter) {
    lpState_ = lpState_ + AudioConfig::kLowPassAlpha * (static_cast<float>(y) - lpState_);
    y = static_cast<int16_t>(lpState_);
  }

  return y;
}

int16_t AudioLoopbackEngine::softLimit(int32_t sample) {
  // Simple cubic soft clip in normalized domain for anti-clipping behavior.
  float x = static_cast<float>(sample) / 32768.0f;
  if (x > 1.5f) x = 1.5f;
  if (x < -1.5f) x = -1.5f;

  float y;
  if (fabsf(x) <= 1.0f) {
    y = x - (x * x * x) / 3.0f;
  } else {
    y = (x > 0.0f) ? (2.0f / 3.0f) : (-2.0f / 3.0f);
  }

  int32_t s = static_cast<int32_t>(y * 32767.0f);

  if (AudioConfig::kEnableLowPassFilter) {
    lpState_ = lpState_ + AudioConfig::kLowPassAlpha * (static_cast<float>(s) - lpState_);
    s = static_cast<int32_t>(lpState_);
  }

  if (s > 32767) s = 32767;
  if (s < -32768) s = -32768;
  return static_cast<int16_t>(s);
}

void AudioLoopbackEngine::printDiagnostics(bool force) {
  const uint32_t now = millis();
  if (!force && (now - diag_.lastDiagMs) < AudioConfig::kDiagnosticsPeriodMs) {
    return;
  }

  const uint32_t elapsed = now - diag_.startMs;
  Serial.printf("[Diag] SR=%lu Hz | Read=%llu B | Written=%llu B | RX_Underrun=%lu | TX_Underrun=%lu | Elapsed=%lu ms\n",
                static_cast<unsigned long>(AudioConfig::kSampleRateHz),
                static_cast<unsigned long long>(diag_.totalBytesRead),
                static_cast<unsigned long long>(diag_.totalBytesWritten),
                static_cast<unsigned long>(diag_.readUnderruns),
                static_cast<unsigned long>(diag_.writeUnderruns),
                static_cast<unsigned long>(elapsed));

  diag_.lastDiagMs = now;
}

bool AudioLoopbackEngine::initI2S() {
#if HAS_I2S_STD_API
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num = AudioConfig::kDmaDescCount;
  chanCfg.dma_frame_num = AudioConfig::kDmaFrameCount;

  esp_err_t err = i2s_new_channel(&chanCfg, &txHandle_, &rxHandle_);
  if (err != ESP_OK) {
    Serial.printf("[Audio] i2s_new_channel failed: %s\n", esp_err_to_name(err));
    return false;
  }

  i2s_std_config_t rxStd = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AudioConfig::kSampleRateHz),
      .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
      .gpio_cfg = {
          .mclk = I2S_GPIO_UNUSED,
          .bclk = AudioConfig::kMicBclkPin,
          .ws = AudioConfig::kMicWsPin,
          .dout = I2S_GPIO_UNUSED,
          .din = AudioConfig::kMicDataPin,
          .invert_flags = {
              .mclk_inv = false,
              .bclk_inv = false,
              .ws_inv = false,
          },
      },
  };

  i2s_std_config_t txStd = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AudioConfig::kSampleRateHz),
      .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
      .gpio_cfg = {
          .mclk = I2S_GPIO_UNUSED,
          .bclk = AudioConfig::kDacBclkPin,
          .ws = AudioConfig::kDacWsPin,
          .dout = AudioConfig::kDacDataPin,
          .din = I2S_GPIO_UNUSED,
          .invert_flags = {
              .mclk_inv = false,
              .bclk_inv = false,
              .ws_inv = false,
          },
      },
  };

  err = i2s_channel_init_std_mode(rxHandle_, &rxStd);
  if (err != ESP_OK) {
    Serial.printf("[Audio] RX std init failed: %s\n", esp_err_to_name(err));
    return false;
  }

  err = i2s_channel_init_std_mode(txHandle_, &txStd);
  if (err != ESP_OK) {
    Serial.printf("[Audio] TX std init failed: %s\n", esp_err_to_name(err));
    return false;
  }

  err = i2s_channel_enable(rxHandle_);
  if (err != ESP_OK) {
    Serial.printf("[Audio] RX enable failed: %s\n", esp_err_to_name(err));
    return false;
  }

  err = i2s_channel_enable(txHandle_);
  if (err != ESP_OK) {
    Serial.printf("[Audio] TX enable failed: %s\n", esp_err_to_name(err));
    return false;
  }

#else
  i2s_config_t rxCfg = {
      .mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX),
      .sample_rate = static_cast<int>(AudioConfig::kSampleRateHz),
      .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
      .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
      .communication_format = I2S_COMM_FORMAT_STAND_I2S,
      .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
      .dma_buf_count = AudioConfig::kDmaDescCount,
      .dma_buf_len = AudioConfig::kDmaFrameCount,
      .use_apll = false,
      .tx_desc_auto_clear = false,
      .fixed_mclk = 0,
  };

  i2s_pin_config_t rxPins = {
      .bck_io_num = AudioConfig::kMicBclkPin,
      .ws_io_num = AudioConfig::kMicWsPin,
      .data_out_num = I2S_PIN_NO_CHANGE,
      .data_in_num = AudioConfig::kMicDataPin,
  };

  i2s_config_t txCfg = {
      .mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX),
      .sample_rate = static_cast<int>(AudioConfig::kSampleRateHz),
      .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
      .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
      .communication_format = I2S_COMM_FORMAT_STAND_I2S,
      .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
      .dma_buf_count = AudioConfig::kDmaDescCount,
      .dma_buf_len = AudioConfig::kDmaFrameCount,
      .use_apll = false,
      .tx_desc_auto_clear = true,
      .fixed_mclk = 0,
  };

  i2s_pin_config_t txPins = {
      .bck_io_num = AudioConfig::kDacBclkPin,
      .ws_io_num = AudioConfig::kDacWsPin,
      .data_out_num = AudioConfig::kDacDataPin,
      .data_in_num = I2S_PIN_NO_CHANGE,
  };

  esp_err_t err = i2s_driver_install(kRxPort, &rxCfg, 0, nullptr);
  if (err != ESP_OK) {
    Serial.printf("[Audio] RX driver install failed: %s\n", esp_err_to_name(err));
    return false;
  }
  err = i2s_set_pin(kRxPort, &rxPins);
  if (err != ESP_OK) {
    Serial.printf("[Audio] RX pin set failed: %s\n", esp_err_to_name(err));
    return false;
  }

  err = i2s_driver_install(kTxPort, &txCfg, 0, nullptr);
  if (err != ESP_OK) {
    Serial.printf("[Audio] TX driver install failed: %s\n", esp_err_to_name(err));
    return false;
  }
  err = i2s_set_pin(kTxPort, &txPins);
  if (err != ESP_OK) {
    Serial.printf("[Audio] TX pin set failed: %s\n", esp_err_to_name(err));
    return false;
  }
#endif

  return true;
}

void AudioLoopbackEngine::stopI2S() {
#if HAS_I2S_STD_API
  if (rxHandle_) {
    i2s_channel_disable(rxHandle_);
    i2s_del_channel(rxHandle_);
    rxHandle_ = nullptr;
  }
  if (txHandle_) {
    i2s_channel_disable(txHandle_);
    i2s_del_channel(txHandle_);
    txHandle_ = nullptr;
  }
#else
  i2s_stop(kRxPort);
  i2s_stop(kTxPort);
  i2s_driver_uninstall(kRxPort);
  i2s_driver_uninstall(kTxPort);
#endif
}

// ============================================================
//                 ARDUINO ENTRY POINTS
// ============================================================
AudioLoopbackEngine gAudioEngine;

void setup() {
  Serial.begin(115200);
  delay(250);

  Serial.println("\n=== ESP32 Full-Duplex Audio Test (10s) ===");
  if (!gAudioEngine.begin()) {
    Serial.println("[System] Fatal init error. Audio test not started.");
  }
}

void loop() {
  // Non-blocking service model.
  gAudioEngine.service();

  if (gAudioEngine.isCompleted()) {
    // Keep loop non-blocking after completion.
    delay(10);
  }
}
