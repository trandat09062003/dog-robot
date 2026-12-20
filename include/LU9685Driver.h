#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>
#include <Wire.h>

/**
 * Driver for the LU9685-20CU servo controller supporting both I2C and UART.
 */
class LU9685Driver {
public:
  static constexpr uint8_t MAX_CHANNELS = 20;
  static constexpr uint8_t MAX_ANGLE = 180;
  static constexpr uint16_t DEFAULT_FREQUENCY = 50;
  static constexpr uint16_t MIN_FREQUENCY = 20;
  static constexpr uint16_t MAX_FREQUENCY = 300;
  static constexpr uint8_t OUTPUT_DISABLED = 0xFF;

  static constexpr uint8_t CMD_QUERY = 0xFF;
  static constexpr uint8_t CMD_RESET = 0xFB;
  static constexpr uint8_t CMD_FREQUENCY = 0xFC;
  static constexpr uint8_t CMD_SET_ALL = 0xFD;

  enum class Transport : uint8_t {
    NONE = 0,
    I2C = 1,
    UART = 2
  };

  explicit LU9685Driver(TwoWire &wire = Wire);

  /**
   * Scan common LU9685 I2C addresses (0x80-0x9F, 0x40-0x5F, 0x00-0x1F)
   * and initialize the first responsive board.
   */
  bool beginAutoI2C(int sdaPin = 21, int sclPin = 22,
                    uint16_t frequency = DEFAULT_FREQUENCY,
                    uint32_t i2cClockHz = 100000);

  /**
   * Initialize I2C with a known address.
   */
  bool beginI2C(uint8_t address, uint16_t frequency = DEFAULT_FREQUENCY);

  /**
   * Initialize UART mode (default 9600 baud on LU9685).
   */
  bool beginUART(HardwareSerial &serial, int rxPin = 16, int txPin = 17,
                 uint32_t baud = 9600, uint16_t frequency = DEFAULT_FREQUENCY);

  /**
   * Probe an I2C address using LU9685 query command (0xFF 0xFF).
   */
  static bool pingI2C(uint8_t address, TwoWire &wire = Wire);

  bool isConnected() const { return _transport != Transport::NONE && !hasCommError(); }
  bool hasCommError() const { return _commErrors >= 5; }
  uint16_t getCommErrors() const { return _commErrors; }
  Transport getTransport() const { return _transport; }
  uint8_t getAddress() const { return _address; }

  void reset();
  bool setFrequency(uint16_t hz);

  bool setAngle(uint8_t channel, uint8_t angle);
  bool setAngle(uint8_t channel, int angle, bool enable);
  void setAngleBuffered(uint8_t channel, uint8_t angle);
  bool flush();

  bool disableChannel(uint8_t channel);
  bool disableAll();

  uint8_t getAngle(uint8_t channel) const;
  bool isChannelEnabled(uint8_t channel) const;

private:
  TwoWire *_wire;
  HardwareSerial *_serial;
  Transport _transport;
  uint8_t _address;
  uint8_t _positions[MAX_CHANNELS];
  uint32_t _enabledMask;
  uint16_t _commErrors;

  bool writeRegister8(uint8_t reg, uint8_t value);
  bool writeRegister16(uint8_t reg, uint16_t value);
  bool writeAllRaw(const uint8_t payload[MAX_CHANNELS]);
  bool sendUARTFrame(const uint8_t *payload, size_t len);
  uint8_t effectiveAngle(uint8_t channel) const;
};
