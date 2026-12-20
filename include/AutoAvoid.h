#pragma once

#include <Arduino.h>
#include "DualUltrasonic.h"
#include "MPU6050IMU.h"
#include "Quadruped.h"

// Autonomous obstacle-avoidance state machine for SpotMicro:
//   Obstacle detected -> ALWAYS back up -> turn ~90 deg using MPU6050 Z-gyro toward open side -> walk forward.
class AutoAvoid {
public:
  AutoAvoid(Quadruped &dog, DualUltrasonic &uss, MPU6050IMU &imu);

  void setEnabled(bool enabled);
  bool isEnabled() const { return _enabled; }
  const char *getStateName() const;

  void update(); // Call frequently in loop()

private:
  enum class State : uint8_t {
    OFF = 0,
    WALKING,
    BACKING,
    TURNING
  };

  Quadruped &_dog;
  DualUltrasonic &_uss;
  MPU6050IMU &_imu;
  bool _enabled;
  State _state;
  RobotMode _turnDir;
  uint32_t _stateStartMs;
  uint32_t _lastCheckMs;
  uint8_t _hitCount;
  uint8_t _clearCount;
  int8_t _triggerSide; // -1 = left blocked, +1 = right blocked
  float _turnStartYaw;
  bool _useImuTurn;
};
