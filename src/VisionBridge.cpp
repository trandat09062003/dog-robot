#include "VisionBridge.h"

VisionBridge::VisionBridge()
    : _serial(nullptr),
      _udpReady(false),
      _udpCmdPort(4212),
      _camOk(false),
      _hazardLevel(0),
      _dirCode(0),
      _direction("NONE"),
      _action("GO"),
      _label("none"),
      _camIp("0.0.0.0"),
      _moneyDenom(""),
      _hasNewMoney(false),
      _lastMsgMs(0) {}

void VisionBridge::begin(HardwareSerial &serial, int rxPin, int txPin, uint32_t baud) {
  _serial = &serial;
  _serial->begin(baud, SERIAL_8N1, rxPin, txPin);
}

void VisionBridge::beginUdp(uint16_t rxPort, uint16_t cmdPort) {
  _udpCmdPort = cmdPort;
  _udpReady = (_udp.begin(rxPort) != 0);
}

void VisionBridge::sendCommand(const char *cmd) {
  if (!cmd) return;
  if (_serial) {
    _serial->println(cmd);
  }
  if (_udpReady) {
    IPAddress dst = (_udpCamIp[0] != 0) ? _udpCamIp : IPAddress(255, 255, 255, 255);
    _udp.beginPacket(dst, _udpCmdPort);
    _udp.print(cmd);
    _udp.print('\n');
    _udp.endPacket();
  }
}

bool VisionBridge::isConnected(uint32_t maxAgeMs) const {
  if (_lastMsgMs == 0) {
    return false;
  }
  return (millis() - _lastMsgMs) <= maxAgeMs;
}

void VisionBridge::update() {
  if (_serial) {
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
  if (_udpReady) {
    int pktSize = _udp.parsePacket();
    while (pktSize > 0) {
      IPAddress srcIp = _udp.remoteIP();
      String uLine;
      while (_udp.available() > 0) {
        char c = static_cast<char>(_udp.read());
        if (c == '\n' || c == '\r') {
          uLine.trim();
          if (uLine.length() > 3) {
            if (srcIp[0] != 0) _udpCamIp = srcIp;
            parseLine(uLine);
          }
          uLine = "";
        } else if (uLine.length() < 120) {
          uLine += c;
        }
      }
      uLine.trim();
      if (uLine.length() > 3) {
        if (srcIp[0] != 0) _udpCamIp = srcIp;
        parseLine(uLine);
      }
      pktSize = _udp.parsePacket();
    }
  }
}

bool VisionBridge::consumeMoneyDenom(String &denomOut) {
  if (!_hasNewMoney) return false;
  _hasNewMoney = false;
  denomOut = _moneyDenom;
  return denomOut.length() > 0;
}

void VisionBridge::parseLine(const String &line) {
  if (line.startsWith("$MONEY,")) {
    String d = line.substring(7);
    d.trim();
    if (d.length() > 0) {
      _moneyDenom = d;
      _hasNewMoney = true;
      _camOk = true;
      _lastMsgMs = millis();
    }
    return;
  }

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

