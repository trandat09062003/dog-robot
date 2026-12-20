#pragma once

#include <Arduino.h>
#include <esp_now.h>
#include "EspNowProtocol.h"

/**
 * Bidirectional ESP-NOW sync between Robot (#1) and Smart Handle (#2).
 * Failsafe: once paired with Handle, triggers failsafe if link drops > 1000 ms.
 */
class EspNowLink {
public:
  EspNowLink();

  bool begin(); // Call AFTER WiFi.mode(WIFI_AP_STA) & WiFi.softAP(..., channel 1)
  void update(const RobotToHandlePacket &txPkt);

  bool hasEverConnected() const { return _paired; }
  bool isLinkAlive(uint32_t timeoutMs = 1000) const;
  bool isFailsafeTriggered() const { return _failsafe; }
  uint32_t getLastRxAgeMs() const;

  bool hasNewCommand() const { return _hasNewRx; }
  HandleToRobotPacket consumeCommand();
  const HandleToRobotPacket &getLastCommand() const { return _lastRx; }

private:
  bool _initialized;
  bool _paired;
  bool _failsafe;
  bool _hasNewRx;
  uint8_t _peerMac[6];
  uint32_t _lastRxMs;
  uint32_t _lastTxMs;
  HandleToRobotPacket _lastRx;

  static EspNowLink *_instance;
  static void onDataRecv(const uint8_t *mac, const uint8_t *data, int len);
};

