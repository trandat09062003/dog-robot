#pragma once

#include <Arduino.h>
#include <Wire.h>

/**
 * Driver for the PCA9685 16-channel 12-bit PWM servo controller over I2C.
 */
class PCA9685Driver {
public:
  static constexpr uint8_t MAX_CHANNELS = 16;
  static constexpr uint8_t MAX_ANGLE = 180;
  static constexpr uint8_t DEFAULT_ADDRESS = 0x40;
  static constexpr uint16_t DEFAULT_FREQUENCY = 50;
  static constexpr uint16_t MIN_FREQUENCY = 24;
  static constexpr uint16_t MAX_FREQUENCY = 1526;
  static constexpr uint16_t DEFAULT_MIN_PULSE_US = 500;
  static constexpr uint16_t DEFAULT_MAX_PULSE_US = 2500;
  static constexpr uint32_t DEFAULT_OSC_HZ = 25000000UL;

  // PCA9685 registers
  static constexpr uint8_t REG_MODE1 = 0x00;
  static constexpr uint8_t REG_MODE2 = 0x01;
  static constexpr uint8_t REG_LED0_ON_L = 0x06;
  static constexpr uint8_t REG_ALL_LED_ON_L = 0xFA;
  static constexpr uint8_t REG_PRESCALE = 0xFE;

  // MODE1 bits
  static constexpr uint8_t MODE1_RESTART = 0x80;
  static constexpr uint8_t MODE1_AI = 0x20;
  static constexpr uint8_t MODE1_SLEEP = 0x10;
  static constexpr uint8_t MODE1_ALLCALL = 0x01;

  // MODE2 bits
  static constexpr uint8_t MODE2_OUTDRV = 0x04;

  explicit PCA9685Driver(TwoWire &wire = Wire);

  /**
   * Initialize Wire on (sdaPin, sclPin), probe common PCA9685 I2C addresses
   * (0x40 first, then 0x41..0x6F excluding 0x68/0x69), and initialize the
   * first responsive board.
   */
  bool beginAutoI2C(int sdaPin = 25, int sclPin = 26,
                    uint16_t frequency = DEFAULT_FREQUENCY,
                    uint32_t i2cClockHz = 100000);

  /**
   * Initialize PCA9685 on an already-started I2C bus with a known 7-bit address.
   */
  bool beginI2C(uint8_t address = DEFAULT_ADDRESS,
                uint16_t frequency = DEFAULT_FREQUENCY);

  /**
   * Probe an I2C address by reading PCA9685 MODE1 register (0x00).
   */
  static bool pingI2C(uint8_t address, TwoWire &wire = Wire);

  bool isConnected() const { return _connected && !hasCommError(); }
  bool hasCommError() const { return _commErrors >= 5; }
  uint16_t getCommErrors() const { return _commErrors; }
  uint8_t getAddress() const { return _address; }
  uint16_t getFrequency() const { return _frequency; }

  void setOscillatorFrequency(uint32_t oscHz) { _oscHz = oscHz; }
  void setPulseRange(uint16_t minUs, uint16_t maxUs);

  bool reset();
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
  bool _connected;
  uint8_t _address;
  uint16_t _frequency;
  uint16_t _minPulseUs;
  uint16_t _maxPulseUs;
  uint32_t _oscHz;
  uint8_t _positions[MAX_CHANNELS];
  uint16_t _enabledMask;
  uint16_t _commErrors;

  bool writeRegister8(uint8_t reg, uint8_t value);
  bool readRegister8(uint8_t reg, uint8_t &outValue);
  bool writeChannelRaw(uint8_t channel, uint16_t onTicks, uint16_t offTicks);
  uint16_t angleToTicks(uint8_t angle) const;
  void recordCommResult(bool ok);
};
