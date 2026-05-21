#include <Arduino.h>

#if __has_include("driver/i2s_std.h")
  #include "driver/i2s_std.h"
  #define HAS_I2S_STD_API 1
#else
  #include "driver/i2s.h"
  #define HAS_I2S_STD_API 0
#endif

#if __has_include("esp_heap_caps.h")
  #include "esp_heap_caps.h"
#endif

namespace AudioConfig {
static constexpr uint32_t kRunDurationMs = 10000;
static constexpr uint32_t kSampleRateHz = 16000;
static constexpr uint8_t kMicBitsPerSample = 32;
static constexpr uint8_t kDacBitsPerSample = 16;

static constexpr uint16_t kDmaFrameCount = 256;
static constexpr uint8_t kDmaDescCount = 8;
static constexpr size_t kChunkSamples = 256;

// Button input: press to start record+playback cycle.
static constexpr gpio_num_t kButtonPin = GPIO_NUM_0;
static constexpr uint8_t kButtonPressedLevel = LOW; // active low with INPUT_PULLUP

// INMP441 RX pins
static constexpr gpio_num_t kMicWsPin = GPIO_NUM_25;
static constexpr gpio_num_t kMicBclkPin = GPIO_NUM_26;
static constexpr gpio_num_t kMicDataPin = GPIO_NUM_22;

// MAX98357A TX pins
static constexpr gpio_num_t kDacWsPin = GPIO_NUM_27;
static constexpr gpio_num_t kDacBclkPin = GPIO_NUM_14;
static constexpr gpio_num_t kDacDataPin = GPIO_NUM_13;

static constexpr bool kEnableDcRemoval = true;
static constexpr bool kEnableGain = true;
static constexpr float kDigitalGain = 1.15f;
static constexpr bool kEnableSoftLimiter = true;
static constexpr bool kEnableLowPassFilter = true;
static constexpr float kLowPassAlpha = 0.12f;

static constexpr uint32_t kDiagnosticsPeriodMs = 1000;

static constexpr size_t kTotalSamples = (kSampleRateHz * kRunDurationMs) / 1000;
} // namespace AudioConfig

struct AudioDiagnostics {
  uint64_t totalBytesRead = 0;
  uint64_t totalBytesWritten = 0;
  uint32_t readUnderruns = 0;
  uint32_t writeUnderruns = 0;
  uint32_t startMs = 0;
  uint32_t lastDiagMs = 0;
};

class AudioRecorderPlayer {
public:
  bool begin();
  void service();

private:
  enum class State : uint8_t { Idle, Recording, Playback, Completed, Error };

  bool initI2S();
  void stopI2S();
  bool allocateRecordBuffer();
  bool isButtonPressed();
  void handleIdle();
  void handleRecording();
  void handlePlayback();

  void processBlock(const int32_t* in32, int16_t* out16, size_t samples);
  int16_t processSample(int32_t raw);
  int16_t softLimit(int32_t sample);
  void printDiagnostics(bool force = false);

#if HAS_I2S_STD_API
  i2s_chan_handle_t rxHandle_ = nullptr;
  i2s_chan_handle_t txHandle_ = nullptr;
#else
  static constexpr i2s_port_t kRxPort = I2S_NUM_0;
  static constexpr i2s_port_t kTxPort = I2S_NUM_1;
#endif

  AudioDiagnostics diag_{};
  State state_ = State::Idle;

  float dcEstimate_ = 0.0f;
  float lpState_ = 0.0f;

  size_t recordedSamples_ = 0;
  size_t playedSamples_ = 0;
  bool buttonLatch_ = false;

  int16_t* recordBuffer_ = nullptr;
};

static int32_t gMicRawBuffer[AudioConfig::kChunkSamples];
static int16_t gWorkOutBuffer[AudioConfig::kChunkSamples];

bool AudioRecorderPlayer::allocateRecordBuffer() {
#if __has_include("esp_heap_caps.h")
  recordBuffer_ = static_cast<int16_t*>(heap_caps_malloc(
      AudioConfig::kTotalSamples * sizeof(int16_t),
      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!recordBuffer_) {
    recordBuffer_ = static_cast<int16_t*>(heap_caps_malloc(
        AudioConfig::kTotalSamples * sizeof(int16_t),
        MALLOC_CAP_8BIT));
  }
#else
  recordBuffer_ = static_cast<int16_t*>(malloc(AudioConfig::kTotalSamples * sizeof(int16_t)));
#endif
  return (recordBuffer_ != nullptr);
}

bool AudioRecorderPlayer::begin() {
  Serial.println("[Audio] Initializing record/playback engine...");
  pinMode(static_cast<uint8_t>(AudioConfig::kButtonPin), INPUT_PULLUP);

  if (!allocateRecordBuffer()) {
    Serial.println("[Audio] ERROR: Failed to allocate 10-second audio buffer.");
    state_ = State::Error;
    return false;
  }

  if (!initI2S()) {
    Serial.println("[Audio] ERROR: I2S initialization failed.");
    state_ = State::Error;
    return false;
  }

  Serial.printf("[Audio] Ready. Press button (GPIO %d) to record 10s then playback. SR=%lu Hz\n",
                AudioConfig::kButtonPin,
                static_cast<unsigned long>(AudioConfig::kSampleRateHz));
  state_ = State::Idle;
  return true;
}

bool AudioRecorderPlayer::isButtonPressed() {
  const bool pressed = (digitalRead(static_cast<uint8_t>(AudioConfig::kButtonPin)) == AudioConfig::kButtonPressedLevel);
  if (pressed && !buttonLatch_) {
    buttonLatch_ = true;
    return true;
  }
  if (!pressed) {
    buttonLatch_ = false;
  }
  return false;
}

void AudioRecorderPlayer::handleIdle() {
  if (!isButtonPressed()) return;

  recordedSamples_ = 0;
  playedSamples_ = 0;
  dcEstimate_ = 0.0f;
  lpState_ = 0.0f;
  diag_ = {};
  diag_.startMs = millis();
  diag_.lastDiagMs = diag_.startMs;

  state_ = State::Recording;
  Serial.println("[Audio] Recording started (10s)...");
}

void AudioRecorderPlayer::handleRecording() {
  size_t bytesRead = 0;
#if HAS_I2S_STD_API
  esp_err_t rxErr = i2s_channel_read(rxHandle_, gMicRawBuffer, sizeof(gMicRawBuffer), &bytesRead, 5);
#else
  esp_err_t rxErr = i2s_read(kRxPort, gMicRawBuffer, sizeof(gMicRawBuffer), &bytesRead, pdMS_TO_TICKS(5));
#endif

  if (rxErr != ESP_OK || bytesRead == 0) {
    diag_.readUnderruns++;
    return;
  }

  size_t samples = bytesRead / sizeof(int32_t);
  processBlock(gMicRawBuffer, gWorkOutBuffer, samples);

  size_t writable = AudioConfig::kTotalSamples - recordedSamples_;
  if (samples > writable) samples = writable;
  memcpy(&recordBuffer_[recordedSamples_], gWorkOutBuffer, samples * sizeof(int16_t));
  recordedSamples_ += samples;

  diag_.totalBytesRead += bytesRead;
  printDiagnostics(false);

  if (recordedSamples_ >= AudioConfig::kTotalSamples) {
    state_ = State::Playback;
    Serial.println("[Audio] Recording complete. Playback started...");
  }
}

void AudioRecorderPlayer::handlePlayback() {
  if (playedSamples_ >= recordedSamples_) {
    state_ = State::Completed;
    printDiagnostics(true);
    Serial.printf("[Audio] Completed: recorded+played %u samples (%lu ms).\n",
                  static_cast<unsigned>(recordedSamples_),
                  static_cast<unsigned long>(AudioConfig::kRunDurationMs));
    return;
  }

  size_t remaining = recordedSamples_ - playedSamples_;
  size_t chunk = (remaining > AudioConfig::kChunkSamples) ? AudioConfig::kChunkSamples : remaining;

  size_t bytesWritten = 0;
#if HAS_I2S_STD_API
  esp_err_t txErr = i2s_channel_write(txHandle_, &recordBuffer_[playedSamples_], chunk * sizeof(int16_t), &bytesWritten, 5);
#else
  esp_err_t txErr = i2s_write(kTxPort, &recordBuffer_[playedSamples_], chunk * sizeof(int16_t), &bytesWritten, pdMS_TO_TICKS(5));
#endif

  if (txErr != ESP_OK || bytesWritten == 0) {
    diag_.writeUnderruns++;
    return;
  }

  playedSamples_ += (bytesWritten / sizeof(int16_t));
  diag_.totalBytesWritten += bytesWritten;
  printDiagnostics(false);
}

void AudioRecorderPlayer::service() {
  switch (state_) {
    case State::Idle: handleIdle(); break;
    case State::Recording: handleRecording(); break;
    case State::Playback: handlePlayback(); break;
    case State::Completed:
      // Non-blocking, wait for next button press to restart.
      handleIdle();
      break;
    case State::Error:
      delay(50);
      break;
  }
}

void AudioRecorderPlayer::processBlock(const int32_t* in32, int16_t* out16, size_t samples) {
  for (size_t i = 0; i < samples; ++i) {
    out16[i] = processSample(in32[i]);
  }
}

int16_t AudioRecorderPlayer::processSample(int32_t raw) {
  int32_t s24 = raw >> 8;

  if (AudioConfig::kEnableDcRemoval) {
    constexpr float dcTrack = 0.0015f;
    dcEstimate_ = (1.0f - dcTrack) * dcEstimate_ + dcTrack * static_cast<float>(s24);
    s24 = static_cast<int32_t>(static_cast<float>(s24) - dcEstimate_);
  }

  int32_t s16 = (s24 + (1 << 7)) >> 8;

  if (AudioConfig::kEnableGain) {
    s16 = static_cast<int32_t>(static_cast<float>(s16) * AudioConfig::kDigitalGain);
  }

  if (AudioConfig::kEnableSoftLimiter) {
    return softLimit(s16);
  }

  if (s16 > 32767) s16 = 32767;
  if (s16 < -32768) s16 = -32768;

  int16_t y = static_cast<int16_t>(s16);
  if (AudioConfig::kEnableLowPassFilter) {
    lpState_ = lpState_ + AudioConfig::kLowPassAlpha * (static_cast<float>(y) - lpState_);
    y = static_cast<int16_t>(lpState_);
  }
  return y;
}

int16_t AudioRecorderPlayer::softLimit(int32_t sample) {
  float x = static_cast<float>(sample) / 32768.0f;
  if (x > 1.5f) x = 1.5f;
  if (x < -1.5f) x = -1.5f;

  float y = (fabsf(x) <= 1.0f) ? (x - (x * x * x) / 3.0f) : ((x > 0.0f) ? (2.0f / 3.0f) : (-2.0f / 3.0f));
  int32_t s = static_cast<int32_t>(y * 32767.0f);

  if (AudioConfig::kEnableLowPassFilter) {
    lpState_ = lpState_ + AudioConfig::kLowPassAlpha * (static_cast<float>(s) - lpState_);
    s = static_cast<int32_t>(lpState_);
  }

  if (s > 32767) s = 32767;
  if (s < -32768) s = -32768;
  return static_cast<int16_t>(s);
}

void AudioRecorderPlayer::printDiagnostics(bool force) {
  const uint32_t now = millis();
  if (!force && (now - diag_.lastDiagMs) < AudioConfig::kDiagnosticsPeriodMs) return;

  const uint32_t elapsed = now - diag_.startMs;
  Serial.printf("[Diag] SR=%lu | Read=%llu B | Written=%llu B | RX_U=%lu | TX_U=%lu | Elapsed=%lu ms\n",
                static_cast<unsigned long>(AudioConfig::kSampleRateHz),
                static_cast<unsigned long long>(diag_.totalBytesRead),
                static_cast<unsigned long long>(diag_.totalBytesWritten),
                static_cast<unsigned long>(diag_.readUnderruns),
                static_cast<unsigned long>(diag_.writeUnderruns),
                static_cast<unsigned long>(elapsed));
  diag_.lastDiagMs = now;
}

bool AudioRecorderPlayer::initI2S() {
#if HAS_I2S_STD_API
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num = AudioConfig::kDmaDescCount;
  chanCfg.dma_frame_num = AudioConfig::kDmaFrameCount;

  esp_err_t err = i2s_new_channel(&chanCfg, &txHandle_, &rxHandle_);
  if (err != ESP_OK) return false;

  i2s_std_config_t rxStd = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AudioConfig::kSampleRateHz),
      .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
      .gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = AudioConfig::kMicBclkPin, .ws = AudioConfig::kMicWsPin, .dout = I2S_GPIO_UNUSED, .din = AudioConfig::kMicDataPin, .invert_flags = {.mclk_inv = false, .bclk_inv = false, .ws_inv = false}},
  };
  i2s_std_config_t txStd = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AudioConfig::kSampleRateHz),
      .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
      .gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = AudioConfig::kDacBclkPin, .ws = AudioConfig::kDacWsPin, .dout = AudioConfig::kDacDataPin, .din = I2S_GPIO_UNUSED, .invert_flags = {.mclk_inv = false, .bclk_inv = false, .ws_inv = false}},
  };

  if (i2s_channel_init_std_mode(rxHandle_, &rxStd) != ESP_OK) return false;
  if (i2s_channel_init_std_mode(txHandle_, &txStd) != ESP_OK) return false;
  if (i2s_channel_enable(rxHandle_) != ESP_OK) return false;
  if (i2s_channel_enable(txHandle_) != ESP_OK) return false;
#else
  i2s_config_t rxCfg = {.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX),
                        .sample_rate = static_cast<int>(AudioConfig::kSampleRateHz),
                        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
                        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
                        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
                        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
                        .dma_buf_count = AudioConfig::kDmaDescCount,
                        .dma_buf_len = AudioConfig::kDmaFrameCount,
                        .use_apll = false,
                        .tx_desc_auto_clear = false,
                        .fixed_mclk = 0};

  i2s_config_t txCfg = {.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX),
                        .sample_rate = static_cast<int>(AudioConfig::kSampleRateHz),
                        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
                        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
                        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
                        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
                        .dma_buf_count = AudioConfig::kDmaDescCount,
                        .dma_buf_len = AudioConfig::kDmaFrameCount,
                        .use_apll = false,
                        .tx_desc_auto_clear = true,
                        .fixed_mclk = 0};

  i2s_pin_config_t rxPins = {.bck_io_num = AudioConfig::kMicBclkPin, .ws_io_num = AudioConfig::kMicWsPin, .data_out_num = I2S_PIN_NO_CHANGE, .data_in_num = AudioConfig::kMicDataPin};
  i2s_pin_config_t txPins = {.bck_io_num = AudioConfig::kDacBclkPin, .ws_io_num = AudioConfig::kDacWsPin, .data_out_num = AudioConfig::kDacDataPin, .data_in_num = I2S_PIN_NO_CHANGE};

  if (i2s_driver_install(kRxPort, &rxCfg, 0, nullptr) != ESP_OK) return false;
  if (i2s_set_pin(kRxPort, &rxPins) != ESP_OK) return false;
  if (i2s_driver_install(kTxPort, &txCfg, 0, nullptr) != ESP_OK) return false;
  if (i2s_set_pin(kTxPort, &txPins) != ESP_OK) return false;
#endif
  return true;
}

void AudioRecorderPlayer::stopI2S() {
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

AudioRecorderPlayer gAudio;

void setup() {
  Serial.begin(115200);
  delay(250);
  Serial.println("\n=== ESP32 Button-Triggered 10s Record + Playback ===");
  if (!gAudio.begin()) {
    Serial.println("[System] Initialization failed.");
  }
}

void loop() {
  gAudio.service();
  delay(1);
}
