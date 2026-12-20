#include "MPU6050IMU.h"
#include <math.h>

static constexpr uint8_t REG_SMPLRT_DIV = 0x19;
static constexpr uint8_t REG_CONFIG = 0x1A;
static constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
static constexpr uint8_t REG_WHO_AM_I = 0x75;

static constexpr float ACCEL_SCALE = 16384.0f; // +/- 2g
static constexpr float GYRO_SCALE = 131.0f;    // +/- 250 deg/s
static constexpr uint32_t IMU_TICK_MS = 20;    // 50 Hz

MPU6050IMU::MPU6050IMU()
    : _wire(&Wire),
      _addr(0x68),
      _connected(false),
      _lastMs(0),
      _lastSuccessMs(0),
      _readErrors(0),
      _ax(0.0f),
      _ay(0.0f),
      _az(1.0f),
      _gx(0.0f),
      _gy(0.0f),
      _gz(0.0f),
      _gxBias(0.0f),
      _gyBias(0.0f),
      _gzBias(0.0f),
      _roll(0.0f),
      _pitch(0.0f),
      _yaw(0.0f),
      _rollOffset(0.0f),
      _pitchOffset(0.0f) {}

bool MPU6050IMU::writeReg(uint8_t reg, uint8_t val) {
  _wire->beginTransmission(_addr);
  _wire->write(reg);
  _wire->write(val);
  return (_wire->endTransmission(true) == 0);
}

bool MPU6050IMU::readRaw(int16_t &ax, int16_t &ay, int16_t &az,
                         int16_t &gx, int16_t &gy, int16_t &gz) {
  _wire->beginTransmission(_addr);
  _wire->write(REG_ACCEL_XOUT_H);
  if (_wire->endTransmission(true) != 0) {
    return false;
  }
  uint8_t n = _wire->requestFrom(_addr, static_cast<uint8_t>(14), static_cast<uint8_t>(true));
  if (n != 14) {
    return false;
  }
  uint8_t buf[14];
  for (uint8_t i = 0; i < 14; ++i) {
    buf[i] = _wire->read();
  }
  ax = static_cast<int16_t>((buf[0] << 8) | buf[1]);
  ay = static_cast<int16_t>((buf[2] << 8) | buf[3]);
  az = static_cast<int16_t>((buf[4] << 8) | buf[5]);
  // buf[6..7] = temperature (unused)
  gx = static_cast<int16_t>((buf[8] << 8) | buf[9]);
  gy = static_cast<int16_t>((buf[10] << 8) | buf[11]);
  gz = static_cast<int16_t>((buf[12] << 8) | buf[13]);
  return true;
}

bool MPU6050IMU::begin(TwoWire &wire) {
  _wire = &wire;
  _connected = false;

  const uint8_t addrs[2] = {0x68, 0x69};
  for (uint8_t i = 0; i < 2; ++i) {
    _addr = addrs[i];
    _wire->beginTransmission(_addr);
    _wire->write(REG_WHO_AM_I);
    if (_wire->endTransmission(true) == 0 &&
        _wire->requestFrom(_addr, static_cast<uint8_t>(1), static_cast<uint8_t>(true)) == 1) {
      uint8_t who = _wire->read();
      // MPU6050 returns 0x68 (clones/MPU6500/MPU9250 may return 0x68, 0x70, 0x71, 0x72, 0x98)
      if (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x72 || who == 0x98) {
        _connected = true;
        break;
      }
    }
  }
  if (!_connected) {
    return false;
  }

  // Wake up & configure DLPF ~44 Hz to reject servo vibration
  if (!writeReg(REG_PWR_MGMT_1, 0x01) ||
      !writeReg(REG_CONFIG, 0x03) ||
      !writeReg(REG_SMPLRT_DIV, 0x09) ||
      !writeReg(REG_GYRO_CONFIG, 0x00) ||
      !writeReg(REG_ACCEL_CONFIG, 0x00)) {
    _connected = false;
    return false;
  }

  delay(30);
  calibrate(50);
  _lastMs = millis();
  return true;
}

bool MPU6050IMU::calibrate(uint16_t samples) {
  if (!_connected || samples == 0) {
    return false;
  }

  float sumGx = 0.0f, sumGy = 0.0f, sumGz = 0.0f;
  float sumRoll = 0.0f, sumPitch = 0.0f;
  uint16_t ok = 0;

  for (uint16_t i = 0; i < samples; ++i) {
    int16_t rax, ray, raz, rgx, rgy, rgz;
    if (readRaw(rax, ray, raz, rgx, rgy, rgz)) {
      // Mounting remap: +Y_s -> +X_robot (head), +X_s -> -Y_robot (right), +Z_s -> +Z_robot (up)
      float ax = static_cast<float>(ray) / ACCEL_SCALE;
      float ay = -static_cast<float>(rax) / ACCEL_SCALE;
      float az = static_cast<float>(raz) / ACCEL_SCALE;

      float gx = static_cast<float>(rgy) / GYRO_SCALE;
      float gy = -static_cast<float>(rgx) / GYRO_SCALE;
      float gz = static_cast<float>(rgz) / GYRO_SCALE;

      sumGx += gx;
      sumGy += gy;
      sumGz += gz;
      sumRoll += atan2f(ay, az) * RAD_TO_DEG;
      sumPitch += atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
      ok++;
    }
    delay(3);
  }

  if (ok == 0) {
    return false;
  }

  _gxBias = sumGx / static_cast<float>(ok);
  _gyBias = sumGy / static_cast<float>(ok);
  _gzBias = sumGz / static_cast<float>(ok);
  _roll = sumRoll / static_cast<float>(ok);
  _pitch = sumPitch / static_cast<float>(ok);
  _yaw = 0.0f;
  _rollOffset = _roll;
  _pitchOffset = _pitch;
  _lastMs = millis();
  _lastSuccessMs = _lastMs;
  _readErrors = 0;
  return true;
}

bool MPU6050IMU::isDataFresh(uint32_t maxAgeMs) const {
  if (!_connected || _lastSuccessMs == 0) {
    return false;
  }
  return (millis() - _lastSuccessMs) <= maxAgeMs;
}

uint32_t MPU6050IMU::getLastSampleAgeMs() const {
  if (!_connected || _lastSuccessMs == 0) {
    return 99999;
  }
  return millis() - _lastSuccessMs;
}

bool MPU6050IMU::update() {
  if (!_connected) {
    return false;
  }
  uint32_t now = millis();
  if (now - _lastMs < IMU_TICK_MS) {
    return false;
  }
  float dt = static_cast<float>(now - _lastMs) / 1000.0f;
  _lastMs = now;
  if (dt <= 0.0f || dt > 0.25f) {
    dt = static_cast<float>(IMU_TICK_MS) / 1000.0f;
  }

  int16_t rax, ray, raz, rgx, rgy, rgz;
  if (!readRaw(rax, ray, raz, rgx, rgy, rgz)) {
    if (_readErrors < 1000) {
      _readErrors++;
    }
    return false;
  }
  _lastSuccessMs = now;
  _readErrors = 0;

  // Mounting remap:
  //   +Y_sensor -> +X_robot (forward / head)
  //   +X_sensor -> -Y_robot (right)
  //   +Z_sensor -> +Z_robot (up)
  _ax = static_cast<float>(ray) / ACCEL_SCALE;
  _ay = -static_cast<float>(rax) / ACCEL_SCALE;
  _az = static_cast<float>(raz) / ACCEL_SCALE;

  _gx = (static_cast<float>(rgy) / GYRO_SCALE) - _gxBias;
  _gy = (-static_cast<float>(rgx) / GYRO_SCALE) - _gyBias;
  _gz = (static_cast<float>(rgz) / GYRO_SCALE) - _gzBias;

  float rollAcc = atan2f(_ay, _az) * RAD_TO_DEG;
  float pitchAcc = atan2f(-_ax, sqrtf(_ay * _ay + _az * _az)) * RAD_TO_DEG;

  // Complementary filter (96% gyro, 4% accel)
  _roll = 0.96f * (_roll + _gx * dt) + 0.04f * rollAcc;
  _pitch = 0.96f * (_pitch + _gy * dt) + 0.04f * pitchAcc;
  // Integrate Z-gyro for relative yaw (deadband +/- 1.2 deg/s rejects stationary drift)
  if (fabsf(_gz) > 1.2f) {
    _yaw += _gz * dt;
  }
  return true;
}
