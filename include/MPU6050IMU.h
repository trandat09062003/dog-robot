#pragma once

#include <Arduino.h>
#include <Wire.h>

// MPU6050 IMU driver over shared I2C bus (Wire).
// Fixed mounting orientation for SpotMicro:
//   +Y_sensor -> Robot HEAD (+X_robot)
//   +X_sensor -> Robot RIGHT (-Y_robot)
//   +Z_sensor -> UP (+Z_robot, chip facing up)
class MPU6050IMU {
public:
  MPU6050IMU();

  // Probes 0x68 and 0x69 on the already-initialized TwoWire bus.
  bool begin(TwoWire &wire = Wire);

  // Call frequently in loop(); internally samples at ~50Hz.
  bool update();

  // Calibrate gyro bias and set current posture as level (0 deg roll/pitch).
  // Keep robot stationary during calibration (~250 ms).
  bool calibrate(uint16_t samples = 80);

  bool isConnected() const { return _connected; }
  bool isDataFresh(uint32_t maxAgeMs = 200) const;
  uint32_t getLastSampleAgeMs() const;
  uint16_t getReadErrors() const { return _readErrors; }
  uint8_t getAddress() const { return _addr; }

  // Filtered robot angles in degrees:
  //   Roll  > 0: right side tilts down
  //   Pitch > 0: nose tilts down
  float getRoll() const { return _roll - _rollOffset; }
  float getPitch() const { return _pitch - _pitchOffset; }
  float getYaw() const { return _yaw; }
  void resetYaw() { _yaw = 0.0f; }
  float getRawRoll() const { return _roll; }
  float getRawPitch() const { return _pitch; }

  // Robot-frame accel (g) and gyro (deg/s)
  float getAx() const { return _ax; }
  float getAy() const { return _ay; }
  float getAz() const { return _az; }
  float getGx() const { return _gx; }
  float getGy() const { return _gy; }
  float getGz() const { return _gz; }

private:
  TwoWire *_wire;
  uint8_t _addr;
  bool _connected;
  uint32_t _lastMs;
  uint32_t _lastSuccessMs;
  uint16_t _readErrors;

  float _ax, _ay, _az;
  float _gx, _gy, _gz;
  float _gxBias, _gyBias, _gzBias;
  float _roll, _pitch, _yaw;
  float _rollOffset, _pitchOffset;

  bool writeReg(uint8_t reg, uint8_t val);
  bool readRaw(int16_t &ax, int16_t &ay, int16_t &az,
               int16_t &gx, int16_t &gy, int16_t &gz);
};
