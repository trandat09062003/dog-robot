#pragma once

#include <Arduino.h>
#include <Wire.h>

/**
 * Safety & Peripheral Hub for Robot Dog:
 * - Optional PCF8574 (0x20 on Wire) for 2x foot IR + U-slot drop sensors
 * - Rear PIR blind-spot sensor (GPIO 39)
 * - Robot Battery % via ADC1 (GPIO 36 VP)
 * - DFPlayer Mini 3W voice alerts (9600bps TX on GPIO 15 -> 1k -> RX)
 */
class SafetySystem {
public:
  SafetySystem();

  void begin(TwoWire &wire, uint8_t pcfAddr, int pirPin, int vbatPin, int dfpTxPin, int dfpRxPin = -1,
             int radarPin = -1);
  void update(); // Non-blocking

  bool isPcfDetected() const { return _pcfDetected; }
  bool isDropDetected() const { return _dropDetected; }
  bool isPirTriggered() const { return _pirActive; }
  bool isRadarHumanDetected() const { return _radarHuman; }
  bool isRadarUartOk() const { return _radarUartOk && (millis() - _radarLastUartMs < 3000); }
  uint8_t getRadarState() const { return _radarState; }
  uint16_t getRadarDistCm() const { return _radarDistCm; }
  void pollRadarUart(Stream &s);
  bool isDfpOk() const { return _dfpOk; }
  uint8_t getDfpFileCount() const { return _dfpFiles; }
  uint8_t getBatteryPct() const { return _batPct; }
  float getBatteryVolts() const { return _batVolts; }

  // DFPlayer Mini playback & 2-way diagnostic via PIN_DFPLAYER_RX
  void playVoiceTrack(uint16_t track, uint32_t cooldownMs = 2500, uint8_t cmd = 0x12);
  void setVoiceVolume(uint8_t vol0to30);
  void ensureDfpInit();
  int queryDfp(uint8_t cmd, uint8_t paramH, uint8_t paramL, uint8_t *replyBuf, int maxLen,
               uint8_t ack = 0x01, uint32_t timeoutMs = 250);

private:
  TwoWire *_wire;
  uint8_t _pcfAddr;
  bool _pcfDetected;
  int _pirPin;
  int _vbatPin;
  int _dfpTxPin;
  int _dfpRxPin;
  int _radarPin;

  bool _dropDetected;
  bool _pirActive;
  bool _radarHuman;
  bool _radarUartOk = false;
  uint8_t _radarState = 0;
  uint16_t _radarDistCm = 0;
  uint32_t _radarLastUartMs = 0;
  uint8_t _radarBuf[7] = {0};
  uint8_t _radarIdx = 0;
  uint8_t _batPct;
  float _batVolts;

  uint32_t _beginMs;
  bool _dfpInited;
  bool _dfpOk;
  uint8_t _dfpFiles;
  uint32_t _lastPollMs;
  uint32_t _lastVbatMs;
  uint32_t _lastVoiceMs;
  uint16_t _lastTrack;
  uint32_t _autoStopAtMs;

  static uint32_t getTrackDurationMs(uint16_t track);

  void sendDfpFrame(uint8_t cmd, uint8_t paramH, uint8_t paramL, uint8_t ack = 0x00);
  void txByte9600(uint8_t b);
  bool rxByte9600(uint8_t &outByte, uint32_t timeoutUs);
};

