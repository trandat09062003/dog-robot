#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>
#include <WiFiUdp.h>

/**
 * Receives structured vision events from ESP32-CAM (OV3660) over UART1 + Wi-Fi UDP:
 *   $VIS,<hazard 0..3>,<dir NONE|LEFT|CENTER|RIGHT>,<action GO|SLOW|LEFT|RIGHT|STOP>,<label>
 *   $VIS_HB,<camOk 0|1>,<ip>
 */
class VisionBridge {
public:
  VisionBridge();

  void begin(HardwareSerial &serial, int rxPin, int txPin, uint32_t baud = 115200);
  void beginUdp(uint16_t rxPort = 4211, uint16_t cmdPort = 4212);
  void update(); // Non-blocking

  void sendCommand(const char *cmd); // e.g. "FLASH:1", "FLASH:0", "PING"

  bool isConnected(uint32_t maxAgeMs = 3500) const;
  bool isCameraOk() const { return _camOk; }
  uint8_t getHazardLevel() const { return _hazardLevel; } // 0..3
  uint8_t getDirCode() const { return _dirCode; }         // 0:NONE, 1:L, 2:C, 3:R
  const String &getDirection() const { return _direction; }
  const String &getAction() const { return _action; }
  const String &getLabel() const { return _label; }
  const String &getCamIp() const { return _camIp; }
  bool consumeMoneyDenom(String &denomOut);

private:
  HardwareSerial *_serial;
  WiFiUDP _udp;
  bool _udpReady;
  uint16_t _udpCmdPort;
  IPAddress _udpCamIp;
  String _line;
  bool _camOk;
  uint8_t _hazardLevel;
  uint8_t _dirCode;
  String _direction;
  String _action;
  String _label;
  String _camIp;
  String _moneyDenom;
  bool _hasNewMoney;
  uint32_t _lastMsgMs;

  void parseLine(const String &line);
};

