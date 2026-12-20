#include "AutoAvoid.h"
#include <math.h>

static constexpr float AVOID_DIST_CM = 28.0f;    // Front obstacle trigger threshold (L or R)
static constexpr float REAR_STOP_DIST_CM = 22.0f; // Rear HY-SRF05 stop-backing threshold
static constexpr float CLEAR_DIST_CM = 42.0f;    // Clearance threshold for timed fallback
static constexpr float TARGET_TURN_DEG = 85.0f;  // Stop at ~85 deg so inertia settles near 90 deg
static constexpr uint32_t CHECK_MS = 50;         // Evaluate every 50 ms for accurate yaw stop
static constexpr uint32_t PRE_STAND_MS = 950;    // Allow smooth STAND posture before walking
static constexpr uint32_t BACK_MS = 1200;        // Always back up first for 1.2 s
static constexpr uint32_t MIN_TURN_MS = 600;     // Guard against vibration spikes at turn start
static constexpr uint32_t FALLBACK_TURN_MS = 4500; // Fallback timed turn (~90 deg) if IMU unavailable
static constexpr uint32_t MAX_TURN_MS = 7500;    // Safety cap if feet slip heavily

AutoAvoid::AutoAvoid(Quadruped &dog, DualUltrasonic &uss, MPU6050IMU &imu)
    : _dog(dog),
      _uss(uss),
      _imu(imu),
      _enabled(false),
      _state(State::OFF),
      _turnDir(RobotMode::TURN_RIGHT),
      _stateStartMs(0),
      _lastCheckMs(0),
      _hitCount(0),
      _clearCount(0),
      _triggerSide(0),
      _turnStartYaw(0.0f),
      _useImuTurn(false) {}

void AutoAvoid::setEnabled(bool enabled) {
  if (_enabled == enabled) {
    return;
  }
  _enabled = enabled;
  _hitCount = 0;
  _clearCount = 0;
  _triggerSide = 0;
  _stateStartMs = millis();
  if (_enabled) {
    if (!_dog.isEnabled() || _dog.getMode() != RobotMode::POSE) {
      _dog.moveToStand(900);
      _state = State::PRE_STAND;
      Serial.println(F("[AUTO] Obstacle avoidance ENABLED -> STANDING first (950ms)..."));
    } else {
      _state = State::WALKING;
      _dog.setMode(RobotMode::WALK_FWD);
      Serial.println(F("[AUTO] Obstacle avoidance ENABLED (90 deg Gyro-Z turn) -> WALK_FWD"));
    }
  } else {
    _state = State::OFF;
    Serial.println(F("[AUTO] Obstacle avoidance DISABLED"));
  }
}

void AutoAvoid::setExternalObstacle(bool blocked, int8_t dirHint) {
  _extBlocked = blocked;
  _extDirHint = dirHint;
}

const char *AutoAvoid::getStateName() const {
  switch (_state) {
  case State::OFF:
    return "OFF";
  case State::PRE_STAND:
    return "STAND";
  case State::WALKING:
    return "WALK";
  case State::BACKING:
    return "BACK";
  case State::TURNING:
    return (_turnDir == RobotMode::TURN_LEFT) ? "TURN_L90" : "TURN_R90";
  default:
    return "OFF";
  }
}

void AutoAvoid::update() {
  if (!_enabled) {
    return;
  }
  uint32_t now = millis();
  if (now - _lastCheckMs < CHECK_MS) {
    return;
  }
  _lastCheckMs = now;

  float distL = _uss.getLeftCm();
  float distR = _uss.getRightCm();
  uint32_t elapsed = now - _stateStartMs;

  if (_state == State::PRE_STAND) {
    if (elapsed >= PRE_STAND_MS) {
      _state = State::WALKING;
      _stateStartMs = now;
      _hitCount = 0;
      _dog.setMode(RobotMode::WALK_FWD);
      Serial.println(F("[AUTO] Stand ready -> WALK_FWD"));
    }
  } else if (_state == State::WALKING) {
    bool leftBlocked = (distL < AVOID_DIST_CM) || (_extBlocked && _extDirHint < 0);
    bool rightBlocked = (distR < AVOID_DIST_CM) || (_extBlocked && _extDirHint > 0);
    bool anyBlocked = leftBlocked || rightBlocked || _extBlocked;

    if (anyBlocked) {
      _hitCount++;
      if (_hitCount >= 3) { // 3 consecutive checks (~150 ms) to reject noise
        _hitCount = 0;
        _clearCount = 0;
        if (leftBlocked && !rightBlocked) {
          _triggerSide = -1; // Left blocked
        } else if (rightBlocked && !leftBlocked) {
          _triggerSide = 1; // Right blocked
        } else if (distL < distR - 4.0f) {
          _triggerSide = -1;
        } else if (distR < distL - 4.0f) {
          _triggerSide = 1;
        } else {
          _triggerSide = (_extDirHint <= 0) ? -1 : 1;
        }
        // ALWAYS back up first in every obstacle case
        _state = State::BACKING;
        _stateStartMs = now;
        _dog.setMode(RobotMode::WALK_BACK);
        Serial.printf("[AUTO] Obstacle (L=%.0f R=%.0f Ext=%d) -> BACK first\n",
                      distL, distR, _extBlocked ? 1 : 0);
      }
    } else {
      _hitCount = 0;
      if (_dog.getMode() != RobotMode::WALK_FWD) {
        _dog.setMode(RobotMode::WALK_FWD);
      }
    }
  } else if (_state == State::BACKING) {
    bool rearBlocked = _uss.hasRearSensor() && (_uss.getRearCm() < REAR_STOP_DIST_CM);
    if (elapsed >= BACK_MS || rearBlocked) {
      if (rearBlocked) {
        Serial.printf("[AUTO] Rear obstacle (%.0f cm) -> stop backing early, turn now\n",
                      _uss.getRearCm());
      }
      // Choose ONE locked turn direction toward the obstacle-free side
      if (distL > distR + 5.0f) {
        _turnDir = RobotMode::TURN_LEFT;
      } else if (distR > distL + 5.0f) {
        _turnDir = RobotMode::TURN_RIGHT;
      } else {
        _turnDir = (_triggerSide < 0) ? RobotMode::TURN_RIGHT : RobotMode::TURN_LEFT;
      }
      _turnStartYaw = _imu.getYaw();
      _useImuTurn = _imu.isDataFresh(250);
      _clearCount = 0;
      _state = State::TURNING;
      _stateStartMs = now;
      _dog.setMode(_turnDir);
      Serial.printf("[AUTO] Back done (L=%.0f R=%.0f) -> %s 90 deg (%s)\n",
                    distL, distR,
                    (_turnDir == RobotMode::TURN_LEFT) ? "TURN_LEFT" : "TURN_RIGHT",
                    _useImuTurn ? "MPU6050 Gyro-Z" : "timed fallback");
    }
  } else if (_state == State::TURNING) {
    bool done = false;
    float turnedDeg = fabsf(_imu.getYaw() - _turnStartYaw);

    if (_useImuTurn && _imu.isDataFresh(250)) {
      // Primary mode: stop once Z-gyro integrates ~85-90 degrees (or safety cap)
      if ((elapsed >= MIN_TURN_MS && turnedDeg >= TARGET_TURN_DEG) || elapsed >= MAX_TURN_MS) {
        done = true;
      }
    } else {
      // Fallback mode if IMU disconnected/stale: timed ~90 deg turn
      if (elapsed >= FALLBACK_TURN_MS) {
        done = true;
      }
    }

    if (done) {
      _state = State::WALKING;
      _stateStartMs = now;
      _hitCount = 0;
      _clearCount = 0;
      _dog.setMode(RobotMode::WALK_FWD);
      Serial.printf("[AUTO] Turn complete (yaw=%.1f deg, %lu ms) -> WALK_FWD\n",
                    turnedDeg, static_cast<unsigned long>(elapsed));
    }
  }
}
