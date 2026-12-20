#include "VisionBridge.h"

VisionBridge::VisionBridge()
    : _serial(nullptr),
      _camOk(false),
      _hazardLevel(0),
      _dirCode(0),
      _direction("NONE"),
      _action("GO"),
      _label("none"),
      _camIp("0.0.0.0"),
      _lastMsgMs(0) {}

void VisionBridge::begin(HardwareSerial &serial, int rxPin, int txPin, uint32_t baud) {
  _serial = &serial;
  _serial->begin(baud, SERIAL_8N1, rxPin, txPin);
}

void VisionBridge::sendCommand(const char *cmd) {
  if (_serial && cmd) {
    _serial->println(cmd);
  }
}

bool VisionBridge::isConnected(uint32_t maxAgeMs) const {
  if (_lastMsgMs == 0) {
    return false;
  }
  return (millis() - _lastMsgMs) <= maxAgeMs;
}

void VisionBridge::update() {
  if (!_serial) {
    return;
  }
  while (_serial->available() > 0) {
    char c = static_cast<char>(_serial->read());
    if (c == '\n' || c == '\r') {
      _line.trim();
      if (_line.length() > 3) {
        parseLine(_line);
      }
      _line = "";
    } else if (_line.length() < 120) {
      _line += c;
    }
  }
}

void VisionBridge::parseLine(const String &line) {
  if (line.startsWith("$VIS_HB,")) {
    // $VIS_HB,<camOk>,<ip>
    int c1 = line.indexOf(',', 8);
    if (c1 > 8) {
      _camOk = (line.substring(8, c1).toInt() != 0);
      _camIp = line.substring(c1 + 1);
      _lastMsgMs = millis();
    }
    return;
  }

  if (line.startsWith("$VIS,")) {
    // $VIS,<hazard>,<dir>,<action>,<label>
    String parts[5];
    int n = 0;
    int start = 0;
    while (start <= static_cast<int>(line.length()) && n < 5) {
      int comma = line.indexOf(',', start);
      if (comma < 0) {
        parts[n++] = line.substring(start);
        break;
      }
      parts[n++] = line.substring(start, comma);
      start = comma + 1;
    }
    if (n >= 5) {
      _hazardLevel = static_cast<uint8_t>(constrain(parts[1].toInt(), 0, 3));
      _direction = parts[2];
      _action = parts[3];
      _label = parts[4];
      _camOk = true;
      _lastMsgMs = millis();

      if (_direction == "LEFT") {
        _dirCode = 1;
      } else if (_direction == "CENTER") {
        _dirCode = 2;
      } else if (_direction == "RIGHT") {
        _dirCode = 3;
      } else {
        _dirCode = 0;
      }
    }
  }
}

