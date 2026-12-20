#pragma once

#include <Arduino.h>

/**
 * INMP441 I2S MEMS Microphone driver (I2S_NUM_0) on ESP32.
 * Pins: SCK=18, WS=19, SD=23, VDD=3V3, L/R=GND (Left channel).
 */
class MicModule {
public:
  MicModule();

  bool begin(int sckPin, int wsPin, int sdPin, uint32_t sampleRate = 16000);
  void update(); // Non-blocking RMS / voice level sampler

  bool isInitialized() const { return _initialized; }
  float getRmsLevel() const { return _rmsLevel; }   // 0..100 normalized audio energy
  float getPeakLevel() const { return _peakLevel; } // 0..100 peak energy
  bool isVoiceActive() const { return _voiceActive; }

private:
  bool _initialized;
  uint32_t _lastSampleMs;
  float _rmsLevel;
  float _peakLevel;
  bool _voiceActive;
};

