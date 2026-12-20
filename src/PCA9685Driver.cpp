#include "PCA9685Driver.h"
#include <math.h>

PCA9685Driver::PCA9685Driver(TwoWire &wire)
    : _wire(&wire),
      _connected(false),
      _address(DEFAULT_ADDRESS),
      _frequency(DEFAULT_FREQUENCY),
      _minPulseUs(DEFAULT_MIN_PULSE_US),
      _maxPulseUs(DEFAULT_MAX_PULSE_US),
      _oscHz(DEFAULT_OSC_HZ),
      _enabledMask(0),
      _commErrors(0) {
  for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
    _positions[i] = 90;
  }
}

bool PCA9685Driver::pingI2C(uint8_t address, TwoWire &wire) {
  wire.beginTransmission(address);
  wire.write(REG_MODE1);
  if (wire.endTransmission(false) != 0) {
    return false;
  }
  if (wire.requestFrom(address, static_cast<uint8_t>(1)) != 1) {
    return false;
  }
  (void)wire.read();
  return true;
}

bool PCA9685Driver::beginAutoI2C(int sdaPin, int sclPin, uint16_t frequency,
                                 uint32_t i2cClockHz) {
  _wire->begin(sdaPin, sclPin, i2cClockHz);
  _wire->setTimeOut(50);

  // 1) Try default PCA9685 address 0x40 first
  if (pingI2C(DEFAULT_ADDRESS, *_wire)) {
    return beginI2C(DEFAULT_ADDRESS, frequency);
  }

  // 2) Scan remaining standard PCA9685 7-bit addresses (0x41..0x6F, skip MPU6050 0x68/0x69 & All-Call 0x70)
  for (uint8_t addr = 0x41; addr <= 0x6F; ++addr) {
    if (addr == 0x68 || addr == 0x69) {
      continue;
    }
    if (pingI2C(addr, *_wire)) {
      return beginI2C(addr, frequency);
    }
  }

  _connected = false;
  return false;
}

bool PCA9685Driver::beginI2C(uint8_t address, uint16_t frequency) {
  _address = address & 0x7F;
  _connected = true;
  _enabledMask = 0;
  _commErrors = 0;

  if (!reset()) {
    _connected = false;
    return false;
  }
  bool ok = setFrequency(frequency);
  if (!ok) {
    _connected = false;
    return false;
  }
  disableAll();
  return true;
}

void PCA9685Driver::setPulseRange(uint16_t minUs, uint16_t maxUs) {
  if (minUs < 200) {
    minUs = 200;
  }
  if (maxUs <= minUs + 100) {
    maxUs = minUs + 100;
  }
  _minPulseUs = minUs;
  _maxPulseUs = maxUs;
}

bool PCA9685Driver::reset() {
  if (!_connected) {
    return false;
  }
  // Configure normal mode with Auto-Increment and totem-pole outputs
  if (!writeRegister8(REG_MODE1, MODE1_AI | MODE1_ALLCALL)) {
    return false;
  }
  if (!writeRegister8(REG_MODE2, MODE2_OUTDRV)) {
    return false;
  }
  delay(5);
  return true;
}

bool PCA9685Driver::setFrequency(uint16_t hz) {
  if (!_connected) {
    return false;
  }
  if (hz < MIN_FREQUENCY) {
    hz = MIN_FREQUENCY;
  } else if (hz > MAX_FREQUENCY) {
    hz = MAX_FREQUENCY;
  }

  float prescaleVal = (static_cast<float>(_oscHz) / (4096.0f * static_cast<float>(hz))) - 1.0f;
  int prescaleInt = static_cast<int>(lroundf(prescaleVal));
  if (prescaleInt < 3) {
    prescaleInt = 3;
  } else if (prescaleInt > 255) {
    prescaleInt = 255;
  }
  uint8_t prescale = static_cast<uint8_t>(prescaleInt);

  uint8_t oldMode = MODE1_AI | MODE1_ALLCALL;
  readRegister8(REG_MODE1, oldMode);

  // Enter sleep to update PRE_SCALE
  uint8_t sleepMode = (oldMode & ~MODE1_RESTART) | MODE1_SLEEP;
  if (!writeRegister8(REG_MODE1, sleepMode)) {
    return false;
  }
  if (!writeRegister8(REG_PRESCALE, prescale)) {
    return false;
  }

  // Wake up oscillator and enable Auto-Increment
  uint8_t wakeMode = (oldMode & ~MODE1_SLEEP) | MODE1_AI | MODE1_ALLCALL;
  if (!writeRegister8(REG_MODE1, wakeMode)) {
    return false;
  }
  delay(5);

  // Restart PWM channels
  if (!writeRegister8(REG_MODE1, wakeMode | MODE1_RESTART)) {
    return false;
  }

  _frequency = hz;
  return true;
}

bool PCA9685Driver::setAngle(uint8_t channel, uint8_t angle) {
  return setAngle(channel, static_cast<int>(angle), true);
}

bool PCA9685Driver::setAngle(uint8_t channel, int angle, bool enable) {
  if (channel >= MAX_CHANNELS) {
    return false;
  }

  if (!enable || angle < 0) {
    bitClear(_enabledMask, channel);
    return writeChannelRaw(channel, 0, 0x1000); // Full OFF
  }

  if (angle > MAX_ANGLE) {
    angle = MAX_ANGLE;
  }
  _positions[channel] = static_cast<uint8_t>(angle);
  bitSet(_enabledMask, channel);

  uint16_t ticks = angleToTicks(_positions[channel]);
  return writeChannelRaw(channel, 0, ticks);
}

void PCA9685Driver::setAngleBuffered(uint8_t channel, uint8_t angle) {
  if (channel >= MAX_CHANNELS) {
    return;
  }
  if (angle > MAX_ANGLE) {
    angle = MAX_ANGLE;
  }
  _positions[channel] = angle;
  bitSet(_enabledMask, channel);
}

bool PCA9685Driver::flush() {
  if (!_connected) {
    return false;
  }

  // Single burst write for all 16 channels (65 bytes total, uses MODE1 Auto-Increment)
  _wire->beginTransmission(_address);
  _wire->write(REG_LED0_ON_L);
  for (uint8_t ch = 0; ch < MAX_CHANNELS; ++ch) {
    if (bitRead(_enabledMask, ch)) {
      uint16_t ticks = angleToTicks(_positions[ch]);
      _wire->write(static_cast<uint8_t>(0x00));
      _wire->write(static_cast<uint8_t>(0x00));
      _wire->write(static_cast<uint8_t>(ticks & 0xFF));
      _wire->write(static_cast<uint8_t>((ticks >> 8) & 0x0F));
    } else {
      // Full OFF bit (bit 4 of OFF_H)
      _wire->write(static_cast<uint8_t>(0x00));
      _wire->write(static_cast<uint8_t>(0x00));
      _wire->write(static_cast<uint8_t>(0x00));
      _wire->write(static_cast<uint8_t>(0x10));
    }
  }
  bool ok = (_wire->endTransmission() == 0);
  recordCommResult(ok);
  return ok;
}

bool PCA9685Driver::disableChannel(uint8_t channel) {
  if (channel >= MAX_CHANNELS) {
    return false;
  }
  bitClear(_enabledMask, channel);
  return writeChannelRaw(channel, 0, 0x1000);
}

bool PCA9685Driver::disableAll() {
  _enabledMask = 0;
  if (!_connected) {
    return false;
  }
  _wire->beginTransmission(_address);
  _wire->write(REG_ALL_LED_ON_L);
  _wire->write(static_cast<uint8_t>(0x00));
  _wire->write(static_cast<uint8_t>(0x00));
  _wire->write(static_cast<uint8_t>(0x00));
  _wire->write(static_cast<uint8_t>(0x10)); // ALL_LED_OFF_H full-off bit
  bool ok = (_wire->endTransmission() == 0);
  recordCommResult(ok);
  return ok;
}

uint8_t PCA9685Driver::getAngle(uint8_t channel) const {
  if (channel >= MAX_CHANNELS) {
    return 0;
  }
  return _positions[channel];
}

bool PCA9685Driver::isChannelEnabled(uint8_t channel) const {
  if (channel >= MAX_CHANNELS) {
    return false;
  }
  return bitRead(_enabledMask, channel);
}

bool PCA9685Driver::writeRegister8(uint8_t reg, uint8_t value) {
  _wire->beginTransmission(_address);
  _wire->write(reg);
  _wire->write(value);
  bool ok = (_wire->endTransmission() == 0);
  recordCommResult(ok);
  return ok;
}

bool PCA9685Driver::readRegister8(uint8_t reg, uint8_t &outValue) {
  _wire->beginTransmission(_address);
  _wire->write(reg);
  if (_wire->endTransmission(false) != 0) {
    recordCommResult(false);
    return false;
  }
  if (_wire->requestFrom(_address, static_cast<uint8_t>(1)) != 1) {
    recordCommResult(false);
    return false;
  }
  outValue = _wire->read();
  recordCommResult(true);
  return true;
}

bool PCA9685Driver::writeChannelRaw(uint8_t channel, uint16_t onTicks, uint16_t offTicks) {
  if (!_connected || channel >= MAX_CHANNELS) {
    return false;
  }
  uint8_t reg = static_cast<uint8_t>(REG_LED0_ON_L + 4 * channel);
  _wire->beginTransmission(_address);
  _wire->write(reg);
  _wire->write(static_cast<uint8_t>(onTicks & 0xFF));
  _wire->write(static_cast<uint8_t>((onTicks >> 8) & 0x1F));
  _wire->write(static_cast<uint8_t>(offTicks & 0xFF));
  _wire->write(static_cast<uint8_t>((offTicks >> 8) & 0x1F));
  bool ok = (_wire->endTransmission() == 0);
  recordCommResult(ok);
  return ok;
}

uint16_t PCA9685Driver::angleToTicks(uint8_t angle) const {
  if (angle > MAX_ANGLE) {
    angle = MAX_ANGLE;
  }
  float pulseUs = static_cast<float>(_minPulseUs) +
                  (static_cast<float>(angle) / static_cast<float>(MAX_ANGLE)) *
                      static_cast<float>(_maxPulseUs - _minPulseUs);
  long ticks = lroundf((pulseUs * 4096.0f * static_cast<float>(_frequency)) / 1000000.0f);
  if (ticks < 0) {
    ticks = 0;
  } else if (ticks > 4095) {
    ticks = 4095;
  }
  return static_cast<uint16_t>(ticks);
}

void PCA9685Driver::recordCommResult(bool ok) {
  if (ok) {
    _commErrors = 0;
  } else if (_commErrors < 1000) {
    _commErrors++;
  }
}
