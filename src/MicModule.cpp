#include "MicModule.h"
#include <driver/i2s.h>
#include <math.h>

MicModule::MicModule()
    : _initialized(false),
      _lastSampleMs(0),
      _rmsLevel(0.0f),
      _peakLevel(0.0f),
      _voiceActive(false) {}

bool MicModule::begin(int sckPin, int wsPin, int sdPin, uint32_t sampleRate) {
  const i2s_config_t cfg = {
      .mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX),
      .sample_rate = sampleRate,
      .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
      .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT, // L/R tied to GND
      .communication_format = I2S_COMM_FORMAT_STAND_I2S,
      .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
      .dma_buf_count = 4,
      .dma_buf_len = 128,
      .use_apll = false,
      .tx_desc_auto_clear = false,
      .fixed_mclk = 0};

  const i2s_pin_config_t pins = {
      .bck_io_num = sckPin,
      .ws_io_num = wsPin,
      .data_out_num = I2S_PIN_NO_CHANGE,
      .data_in_num = sdPin};

  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) != ESP_OK) {
    return false;
  }
  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    i2s_driver_uninstall(I2S_NUM_0);
    return false;
  }
  i2s_zero_dma_buffer(I2S_NUM_0);
  _initialized = true;
  return true;
}

void MicModule::update() {
  if (!_initialized) {
    return;
  }
  uint32_t now = millis();
  if (now - _lastSampleMs < 40) {
    return;
  }
  _lastSampleMs = now;

  int32_t samples[64];
  size_t bytesRead = 0;
  // Non-blocking read (0 tick wait) so 50 Hz servo loop is never delayed
  esp_err_t err = i2s_read(I2S_NUM_0, samples, sizeof(samples), &bytesRead, 0);
  if (err != ESP_OK || bytesRead < 16) {
    return;
  }

  size_t count = bytesRead / sizeof(int32_t);
  double sumSq = 0.0;
  int32_t peak = 0;
  for (size_t i = 0; i < count; ++i) {
    // INMP441 outputs 24-bit signed left-aligned in 32-bit word
    int32_t s = samples[i] >> 14; // Normalize down to ~18-bit range
    int32_t absS = (s < 0) ? -s : s;
    if (absS > peak) {
      peak = absS;
    }
    sumSq += static_cast<double>(s) * static_cast<double>(s);
  }

  float rms = sqrtf(static_cast<float>(sumSq / static_cast<double>(count)));
  // Map typical indoor speech/claps into 0..100 scale
  float normRms = constrain(rms / 45.0f, 0.0f, 100.0f);
  float normPeak = constrain(static_cast<float>(peak) / 90.0f, 0.0f, 100.0f);

  _rmsLevel = _rmsLevel * 0.6f + normRms * 0.4f;
  _peakLevel = normPeak;
  _voiceActive = (_rmsLevel > 12.0f);
}

