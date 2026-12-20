#include "LU9685Driver.h"

LU9685Driver::LU9685Driver(TwoWire &wire)
    : _wire(&wire),
      _serial(nullptr),
      _transport(Transport::NONE),
      _address(0),
      _enabledMask(0),
      _commErrors(0) {
  for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
    _positions[i] = 90;
  }
}

bool LU9685Driver::pingI2C(uint8_t address, TwoWire &wire) {
  wire.beginTransmission(address);
  wire.write(CMD_QUERY);
  wire.write(CMD_QUERY);
  if (wire.endTransmission() != 0) {
    return false;
  }

  delay(2);
  wire.requestFrom(address, static_cast<uint8_t>(2));
  if (wire.available() < 2) {
    return false;
  }

  uint8_t b0 = wire.read();
  uint8_t b1 = wire.read();
  // Real LU9685 units reply 0xFF 0xFF; datasheet documents 0xFA 0xFF.
  return (b0 == 0xFF && b1 == 0xFF) || (b0 == 0xFA && b1 == 0xFF);
}

bool LU9685Driver::beginAutoI2C(int sdaPin, int sclPin, uint16_t frequency,
                                uint32_t i2cClockHz) {
  _wire->begin(sdaPin, sclPin, i2cClockHz);
  _wire->setTimeOut(50);

  // 1) Probe standard LU9685 7-bit addresses 0x00-0x1F (datasheet 8-bit 0x80-0x9F masked to 7-bit)
  for (uint8_t addr = 0x00; addr <= 0x1F; ++addr) {
    if (pingI2C(addr, *_wire)) {
      return beginI2C(addr, frequency);
    }
  }

  // 2) Probe 7-bit 0x40-0x5F (8-bit 0x80 shifted right)
  for (uint8_t addr = 0x40; addr <= 0x5F; ++addr) {
    if (pingI2C(addr, *_wire)) {
      return beginI2C(addr, frequency);
    }
  }

  // 3) Fallback: check simple I2C ACK on 7-bit 0x00 and 0x40 in case a clone skips query reply
  const uint8_t fallbackAddrs[] = {0x00, 0x40};
  for (uint8_t addr : fallbackAddrs) {
    _wire->beginTransmission(addr);
    _wire->write(CMD_FREQUENCY);
    _wire->write(static_cast<uint8_t>(frequency >> 8));
    _wire->write(static_cast<uint8_t>(frequency & 0xFF));
    if (_wire->endTransmission() == 0) {
      return beginI2C(addr, frequency);
    }
  }

  _transport = Transport::NONE;
  return false;
}

bool LU9685Driver::beginI2C(uint8_t address, uint16_t frequency) {
  _transport = Transport::I2C;
  _address = address & 0x7F; // Always normalize to valid 7-bit I2C address
  _enabledMask = 0;
  _commErrors = 0;
  reset();
  delay(20);
  bool ok = setFrequency(frequency);
  disableAll();
  return ok;
}

bool LU9685Driver::beginUART(HardwareSerial &serial, int rxPin, int txPin,
                             uint32_t baud, uint16_t frequency) {
  _serial = &serial;
  _serial->begin(baud, SERIAL_8N1, rxPin, txPin);
  _transport = Transport::UART;
  _address = 0x00;
  _enabledMask = 0;
  _commErrors = 0;
  reset();
  delay(20);
  bool ok = setFrequency(frequency);
  disableAll();
  return ok;
}

void LU9685Driver::reset() {
  writeRegister8(CMD_RESET, CMD_RESET);
}

bool LU9685Driver::setFrequency(uint16_t hz) {
  if (hz < MIN_FREQUENCY) {
    hz = MIN_FREQUENCY;
  } else if (hz > MAX_FREQUENCY) {
    hz = MAX_FREQUENCY;
  }
  return writeRegister16(CMD_FREQUENCY, hz);
}

bool LU9685Driver::setAngle(uint8_t channel, uint8_t angle) {
  return setAngle(channel, static_cast<int>(angle), true);
}

bool LU9685Driver::setAngle(uint8_t channel, int angle, bool enable) {
  if (channel >= MAX_CHANNELS) {
    return false;
  }

  if (!enable || angle < 0) {
    bitClear(_enabledMask, channel);
  } else {
    if (angle > MAX_ANGLE) {
      angle = MAX_ANGLE;
    }
    _positions[channel] = static_cast<uint8_t>(angle);
    bitSet(_enabledMask, channel);
  }

  return writeRegister8(channel, effectiveAngle(channel));
}

void LU9685Driver::setAngleBuffered(uint8_t channel, uint8_t angle) {
  if (channel >= MAX_CHANNELS) {
    return;
  }
  if (angle > MAX_ANGLE) {
    angle = MAX_ANGLE;
  }
  _positions[channel] = angle;
  bitSet(_enabledMask, channel);
}

bool LU9685Driver::flush() {
  uint8_t payload[MAX_CHANNELS];
  for (uint8_t ch = 0; ch < MAX_CHANNELS; ++ch) {
    payload[ch] = effectiveAngle(ch);
  }
  return writeAllRaw(payload);
}

bool LU9685Driver::disableChannel(uint8_t channel) {
  if (channel >= MAX_CHANNELS) {
    return false;
  }
  bitClear(_enabledMask, channel);
  return writeRegister8(channel, OUTPUT_DISABLED);
}

bool LU9685Driver::disableAll() {
  _enabledMask = 0;
  return flush();
}

uint8_t LU9685Driver::getAngle(uint8_t channel) const {
  if (channel >= MAX_CHANNELS) {
    return 0;
  }
  return _positions[channel];
}

bool LU9685Driver::isChannelEnabled(uint8_t channel) const {
  if (channel >= MAX_CHANNELS) {
    return false;
  }
  return bitRead(_enabledMask, channel);
}

bool LU9685Driver::writeRegister8(uint8_t reg, uint8_t value) {
  if (_transport == Transport::I2C) {
    _wire->beginTransmission(_address);
    _wire->write(reg);
    _wire->write(value);
    bool ok = (_wire->endTransmission() == 0);
    if (ok) {
      _commErrors = 0;
    } else if (_commErrors < 1000) {
      _commErrors++;
    }
    return ok;
  }
  if (_transport == Transport::UART) {
    const uint8_t payload[2] = {reg, value};
    return sendUARTFrame(payload, sizeof(payload));
  }
  return false;
}

bool LU9685Driver::writeRegister16(uint8_t reg, uint16_t value) {
  if (_transport == Transport::I2C) {
    _wire->beginTransmission(_address);
    _wire->write(reg);
    _wire->write(static_cast<uint8_t>(value >> 8));
    _wire->write(static_cast<uint8_t>(value & 0xFF));
    bool ok = (_wire->endTransmission() == 0);
    if (ok) {
      _commErrors = 0;
    } else if (_commErrors < 1000) {
      _commErrors++;
    }
    return ok;
  }
  if (_transport == Transport::UART) {
    const uint8_t payload[3] = {
        reg,
        static_cast<uint8_t>(value >> 8),
        static_cast<uint8_t>(value & 0xFF),
    };
    return sendUARTFrame(payload, sizeof(payload));
  }
  return false;
}

bool LU9685Driver::writeAllRaw(const uint8_t payload[MAX_CHANNELS]) {
  if (_transport == Transport::I2C) {
    _wire->beginTransmission(_address);
    _wire->write(CMD_SET_ALL);
    for (uint8_t ch = 0; ch < MAX_CHANNELS; ++ch) {
      _wire->write(payload[ch]);
    }
    bool ok = (_wire->endTransmission() == 0);
    if (ok) {
      _commErrors = 0;
    } else if (_commErrors < 1000) {
      _commErrors++;
    }
    return ok;
  }
  if (_transport == Transport::UART) {
    uint8_t framePayload[1 + MAX_CHANNELS];
    framePayload[0] = CMD_SET_ALL;
    memcpy(framePayload + 1, payload, MAX_CHANNELS);
    return sendUARTFrame(framePayload, sizeof(framePayload));
  }
  return false;
}

bool LU9685Driver::sendUARTFrame(const uint8_t *payload, size_t len) {
  if (_serial == nullptr) {
    return false;
  }
  _serial->write(0xFA);
  _serial->write(0x00);
  _serial->write(payload, len);
  _serial->write(0xFE);
  _serial->write('\r');
  _serial->write('\n');
  return true;
}

uint8_t LU9685Driver::effectiveAngle(uint8_t channel) const {
  if (channel < MAX_CHANNELS && bitRead(_enabledMask, channel)) {
    return _positions[channel];
  }
  return OUTPUT_DISABLED;
}
