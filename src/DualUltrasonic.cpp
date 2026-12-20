#include "DualUltrasonic.h"

static constexpr uint32_t PING_INTERVAL_MS = 60;  // Alternate L/R every 60 ms (~8.3 Hz pair rate)
static constexpr uint32_t ECHO_TIMEOUT_US = 25000; // ~4.2 m max
static constexpr float CLEAR_DIST_CM = 999.0f;

volatile uint32_t DualUltrasonic::_isrStartL = 0;
volatile uint32_t DualUltrasonic::_isrPulseL = 0;
volatile bool DualUltrasonic::_isrDoneL = false;
volatile uint32_t DualUltrasonic::_isrStartR = 0;
volatile uint32_t DualUltrasonic::_isrPulseR = 0;
volatile bool DualUltrasonic::_isrDoneR = false;
int DualUltrasonic::_isrEchoLPin = -1;
int DualUltrasonic::_isrEchoRPin = -1;

void IRAM_ATTR DualUltrasonic::onEchoLeftChange() {
  if (digitalRead(_isrEchoLPin) == HIGH) {
    _isrStartL = micros();
  } else if (_isrStartL != 0) {
    _isrPulseL = micros() - _isrStartL;
    _isrStartL = 0;
    _isrDoneL = true;
  }
}

void IRAM_ATTR DualUltrasonic::onEchoRightChange() {
  if (digitalRead(_isrEchoRPin) == HIGH) {
    _isrStartR = micros();
  } else if (_isrStartR != 0) {
    _isrPulseR = micros() - _isrStartR;
    _isrStartR = 0;
    _isrDoneR = true;
  }
}

DualUltrasonic::DualUltrasonic()
    : _trigL(-1), _echoL(-1), _trigR(-1), _echoR(-1),
      _initialized(false),
      _lastTriggerMs(0),
      _nextIsRight(false),
      _waitingLeft(false),
      _waitingRight(false),
      _leftIdx(0),
      _rightIdx(0),
      _leftCm(CLEAR_DIST_CM),
      _rightCm(CLEAR_DIST_CM) {
  for (uint8_t i = 0; i < 3; ++i) {
    _leftHist[i] = CLEAR_DIST_CM;
    _rightHist[i] = CLEAR_DIST_CM;
  }
}

void DualUltrasonic::begin(int trigLeft, int echoLeft, int trigRight, int echoRight) {
  _trigL = trigLeft;
  _echoL = echoLeft;
  _trigR = trigRight;
  _echoR = echoRight;

  pinMode(_trigL, OUTPUT);
  digitalWrite(_trigL, LOW);
  pinMode(_echoL, INPUT);

  pinMode(_trigR, OUTPUT);
  digitalWrite(_trigR, LOW);
  pinMode(_echoR, INPUT);

  _isrEchoLPin = _echoL;
  _isrEchoRPin = _echoR;
  attachInterrupt(digitalPinToInterrupt(_echoL), onEchoLeftChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(_echoR), onEchoRightChange, CHANGE);

  _lastTriggerMs = millis();
  _initialized = true;
}

float DualUltrasonic::median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void DualUltrasonic::triggerPin(int pin) {
  digitalWrite(pin, LOW);
  delayMicroseconds(2);
  digitalWrite(pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(pin, LOW);
}

void DualUltrasonic::update() {
  if (!_initialized) {
    return;
  }

  // Harvest completed Left echo
  if (_waitingLeft && _isrDoneL) {
    noInterrupts();
    uint32_t us = _isrPulseL;
    _isrDoneL = false;
    interrupts();
    _waitingLeft = false;

    float cm = CLEAR_DIST_CM;
    if (us >= 120 && us <= ECHO_TIMEOUT_US) {
      cm = static_cast<float>(us) * 0.01715f; // speed of sound / 2
    }
    _leftHist[_leftIdx] = cm;
    _leftIdx = (_leftIdx + 1) % 3;
    _leftCm = median3(_leftHist[0], _leftHist[1], _leftHist[2]);
  }

  // Harvest completed Right echo
  if (_waitingRight && _isrDoneR) {
    noInterrupts();
    uint32_t us = _isrPulseR;
    _isrDoneR = false;
    interrupts();
    _waitingRight = false;

    float cm = CLEAR_DIST_CM;
    if (us >= 120 && us <= ECHO_TIMEOUT_US) {
      cm = static_cast<float>(us) * 0.01715f;
    }
    _rightHist[_rightIdx] = cm;
    _rightIdx = (_rightIdx + 1) % 3;
    _rightCm = median3(_rightHist[0], _rightHist[1], _rightHist[2]);
  }

  uint32_t now = millis();
  if (now - _lastTriggerMs < PING_INTERVAL_MS) {
    return;
  }
  _lastTriggerMs = now;

  // Timeout any unanswered previous echo -> treat as clear
  if (_waitingLeft) {
    _waitingLeft = false;
    _leftHist[_leftIdx] = CLEAR_DIST_CM;
    _leftIdx = (_leftIdx + 1) % 3;
    _leftCm = median3(_leftHist[0], _leftHist[1], _leftHist[2]);
  }
  if (_waitingRight) {
    _waitingRight = false;
    _rightHist[_rightIdx] = CLEAR_DIST_CM;
    _rightIdx = (_rightIdx + 1) % 3;
    _rightCm = median3(_rightHist[0], _rightHist[1], _rightHist[2]);
  }

  // Alternate L and R triggers to prevent ultrasonic crosstalk
  if (!_nextIsRight) {
    noInterrupts();
    _isrStartL = 0;
    _isrDoneL = false;
    interrupts();
    _waitingLeft = true;
    triggerPin(_trigL);
  } else {
    noInterrupts();
    _isrStartR = 0;
    _isrDoneR = false;
    interrupts();
    _waitingRight = true;
    triggerPin(_trigR);
  }
  _nextIsRight = !_nextIsRight;
}
