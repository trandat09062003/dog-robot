#pragma once

#include <Arduino.h>

// Non-blocking, interrupt-driven dual HC-SR04 driver for SpotMicro's two angled front sensors.
// Alternates Left/Right triggers every 60 ms to avoid acoustic crosstalk and never blocks the 50 Hz servo loop.
class DualUltrasonic {
public:
  DualUltrasonic();

  void begin(int trigLeft, int echoLeft, int trigRight, int echoRight);
  void update(); // Call frequently in loop(); completely non-blocking

  // Filtered distances in cm (999.0f means clear / out of range / no echo)
  float getLeftCm() const { return _leftCm; }
  float getRightCm() const { return _rightCm; }
  bool hasLeftEcho() const { return _leftCm < 350.0f; }
  bool hasRightEcho() const { return _rightCm < 350.0f; }

private:
  int _trigL, _echoL;
  int _trigR, _echoR;
  bool _initialized;

  uint32_t _lastTriggerMs;
  bool _nextIsRight;
  bool _waitingLeft;
  bool _waitingRight;

  float _leftHist[3];
  float _rightHist[3];
  uint8_t _leftIdx;
  uint8_t _rightIdx;
  float _leftCm;
  float _rightCm;

  static float median3(float a, float b, float c);
  void triggerPin(int pin);

  // ISR shared state (single instance)
  static volatile uint32_t _isrStartL, _isrPulseL;
  static volatile bool _isrDoneL;
  static volatile uint32_t _isrStartR, _isrPulseR;
  static volatile bool _isrDoneR;
  static int _isrEchoLPin, _isrEchoRPin;

  static void IRAM_ATTR onEchoLeftChange();
  static void IRAM_ATTR onEchoRightChange();
};
