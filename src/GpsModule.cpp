#include "GpsModule.h"
#include <stdlib.h>

GpsModule::GpsModule()
    : _serial(nullptr),
      _hasFix(false),
      _lat(0.0),
      _lon(0.0),
      _satellites(0),
      _lastRxMs(0),
      _sentencesOk(0) {}

void GpsModule::begin(HardwareSerial &serial, int rxPin, int txPin, uint32_t baud) {
  _serial = &serial;
  _serial->begin(baud, SERIAL_8N1, rxPin, txPin);
}

void GpsModule::update() {
  if (!_serial) {
    return;
  }
  while (_serial->available() > 0) {
    char c = static_cast<char>(_serial->read());
    if (c == '\n' || c == '\r') {
      if (_line.length() > 6) {
        parseLine(_line);
      }
      _line = "";
    } else if (_line.length() < 120) {
      _line += c;
    }
  }
}

bool GpsModule::isReceiving(uint32_t maxAgeMs) const {
  if (_lastRxMs == 0) {
    return false;
  }
  return (millis() - _lastRxMs) <= maxAgeMs;
}

bool GpsModule::verifyChecksum(const String &sentence) {
  int star = sentence.indexOf('*');
  if (star < 1 || star + 2 >= static_cast<int>(sentence.length())) {
    return false;
  }
  if (sentence[0] != '$') {
    return false;
  }
  uint8_t cs = 0;
  for (int i = 1; i < star; ++i) {
    cs ^= static_cast<uint8_t>(sentence[i]);
  }
  uint8_t expected = static_cast<uint8_t>(strtol(sentence.substring(star + 1, star + 3).c_str(), nullptr, 16));
  return cs == expected;
}

double GpsModule::nmeaToDecimal(const String &val, const String &hemi) {
  if (val.length() < 4) {
    return 0.0;
  }
  int dot = val.indexOf('.');
  if (dot < 3) {
    return 0.0;
  }
  int degDigits = dot - 2;
  double deg = val.substring(0, degDigits).toDouble();
  double minutes = val.substring(degDigits).toDouble();
  double dec = deg + minutes / 60.0;
  if (hemi == "S" || hemi == "W") {
    dec = -dec;
  }
  return dec;
}

void GpsModule::parseLine(const String &sentence) {
  if (!verifyChecksum(sentence)) {
    return;
  }
  _lastRxMs = millis();
  _sentencesOk++;

  // Split by ','
  String fields[16];
  int n = 0;
  int start = 0;
  int star = sentence.indexOf('*');
  String body = (star > 0) ? sentence.substring(0, star) : sentence;

  while (start <= static_cast<int>(body.length()) && n < 16) {
    int comma = body.indexOf(',', start);
    if (comma < 0) {
      fields[n++] = body.substring(start);
      break;
    }
    fields[n++] = body.substring(start, comma);
    start = comma + 1;
  }
  if (n < 6) {
    return;
  }

  // $GPGGA or $GNGGA
  if (fields[0].endsWith("GGA") && n >= 8) {
    int fixQ = fields[6].toInt();
    _satellites = static_cast<uint8_t>(fields[7].toInt());
    if (fixQ > 0 && fields[2].length() > 0 && fields[4].length() > 0) {
      _lat = nmeaToDecimal(fields[2], fields[3]);
      _lon = nmeaToDecimal(fields[4], fields[5]);
      _hasFix = true;
    } else {
      _hasFix = false;
    }
  } else if (fields[0].endsWith("RMC") && n >= 7) {
    // $GPRMC or $GNRMC: field[2] == 'A' valid, 'V' void
    if (fields[2] == "A" && fields[3].length() > 0 && fields[5].length() > 0) {
      _lat = nmeaToDecimal(fields[3], fields[4]);
      _lon = nmeaToDecimal(fields[5], fields[6]);
      _hasFix = true;
    }
  }
}

