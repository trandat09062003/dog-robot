#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>

/**
 * Receives structured vision events from ESP32-CAM (OV3660) over UART1:
 *   $VIS,<hazard 0..3>,<dir NONE|LEFT|CENTER|RIGHT>,<action GO|SLOW|LEFT|RIGHT|STOP>,<label>
 *   $VIS_HB,<camOk 0|1>,<ip>
 */
class VisionBridge {
public:
  VisionBridge();

  void begin(HardwareSerial &serial, int rxPin, int txPin, uint32_t baud = 115200);
  void update(); // Non-blocking

  void sendCommand(const char *cmd); // e.g. "FLASH:1", "FLASH:0", "PING"

  bool isConnected(uint32_t maxAgeMs = 3000) const;
  bool isCameraOk() const { return _camOk; }
  uint8_t getHazardLevel() const { return _hazardLevel; } // 0..3
  uint8_t getDirCode() const { return _dirCode; }         // 0:NONE, 1:L, 2:C, 3:R
  const String &getDirection() const { return _direction; }
  const String &getAction() const { return _action; }
  const String &getLabel() const { return _label; }
  const String &getCamIp() const { return _camIp; }

private:
  HardwareSerial *_serial;
  String _line;
  bool _camOk;
  uint8_t _hazardLevel;
  uint8_t _dirCode;
  String _direction;
  String _action;
  String _label;
  String _camIp;
  uint32_t _lastMsgMs;

  void parseLine(const String &line);
};

