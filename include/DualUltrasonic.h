#pragma once

#include <Arduino.h>

// Non-blocking, interrupt-driven ultrasonic driver for 2 front HC-SR04 + 1 rear HY-SRF05.
// Staggers Left -> Right -> Rear triggers every 55 ms to avoid acoustic crosstalk and never blocks the 50 Hz servo loop.
class DualUltrasonic {
public:
  DualUltrasonic();

  void begin(int trigLeft, int echoLeft, int trigRight, int echoRight,
             int trigRear = -1, int echoRear = -1);
  void update(); // Call frequently in loop(); completely non-blocking

  // Filtered distances in cm (999.0f means clear / out of range / no echo)
  float getLeftCm() const { return _leftCm; }
  float getRightCm() const { return _rightCm; }
  float getRearCm() const { return _rearCm; }
  bool hasLeftEcho() const { return _leftCm < 350.0f; }
  bool hasRightEcho() const { return _rightCm < 350.0f; }
  bool hasRearEcho() const { return _rearCm < 350.0f; }
  bool hasRearSensor() const { return _trigB >= 0 && _echoB >= 0; }

private:
  int _trigL, _echoL;
  int _trigR, _echoR;
  int _trigB, _echoB;
  bool _initialized;

  uint32_t _lastTriggerMs;
  uint8_t _pingSlot; // 0 = Left, 1 = Right, 2 = Rear
  bool _waitingLeft;
  bool _waitingRight;
  bool _waitingRear;

  float _leftHist[3];
  float _rightHist[3];
  float _rearHist[3];
  uint8_t _leftIdx;
  uint8_t _rightIdx;
  uint8_t _rearIdx;
  float _leftCm;
  float _rightCm;
  float _rearCm;

  static float median3(float a, float b, float c);
  void triggerPin(int pin);

  // ISR shared state (single instance)
  static volatile uint32_t _isrStartL, _isrPulseL;
  static volatile bool _isrDoneL;
  static volatile uint32_t _isrStartR, _isrPulseR;
  static volatile bool _isrDoneR;
  static volatile uint32_t _isrStartB, _isrPulseB;
  static volatile bool _isrDoneB;
  static int _isrEchoLPin, _isrEchoRPin, _isrEchoBPin;

  static void IRAM_ATTR onEchoLeftChange();
  static void IRAM_ATTR onEchoRightChange();
  static void IRAM_ATTR onEchoRearChange();
};
