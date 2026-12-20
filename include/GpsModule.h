#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>

/**
 * Non-blocking NMEA parser for NEO-6M V2 GPS on UART2 (GPIO 16 RX / 17 TX).
 * Parses $GPGGA/$GNGGA and $GPRMC/$GNRMC without external library dependencies.
 */
class GpsModule {
public:
  GpsModule();

  void begin(HardwareSerial &serial, int rxPin, int txPin, uint32_t baud = 9600);
  void update(); // Call frequently in loop()

  bool isReceiving(uint32_t maxAgeMs = 3000) const;
  bool hasFix() const { return _hasFix && isReceiving(5000); }
  double getLat() const { return _lat; }
  double getLon() const { return _lon; }
  uint8_t getSatellites() const { return _satellites; }
  uint32_t getSentencesOk() const { return _sentencesOk; }

private:
  HardwareSerial *_serial;
  String _line;
  bool _hasFix;
  double _lat;
  double _lon;
  uint8_t _satellites;
  uint32_t _lastRxMs;
  uint32_t _sentencesOk;

  void parseLine(const String &sentence);
  static double nmeaToDecimal(const String &val, const String &hemi);
  static bool verifyChecksum(const String &sentence);
};

