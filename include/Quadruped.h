#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include "PCA9685Driver.h"
#include "RobotConfig.h"

struct LegAngles {
  float shoulder; // deg: 0 = neutral, + = outward
  float hip;      // deg: 0 = straight down, + = forward
  float knee;     // deg: 0 = straight line with thigh, + = bend backward
};

struct FootTarget {
  float x; // mm: + forward, - backward
  float y; // mm: + outward, - inward
  float z; // mm: + downward from shoulder
};

enum class RobotMode : uint8_t {
  IDLE_OFF = 0, // PWM disabled
  POSE = 1,     // Static / smoothly transitioning pose
  WALK_FWD = 2,
  WALK_BACK = 3,
  TURN_LEFT = 4,
  TURN_RIGHT = 5,
  STRAFE_LEFT = 6,
  STRAFE_RIGHT = 7,
  CRAWL_FWD = 8
};

class Quadruped {
public:
  explicit Quadruped(PCA9685Driver &driver);

  void begin();
  void update(); // Call frequently in loop(); runs at 50Hz internally

  // Calibration persistence (NVS)
  void loadCalibration();
  void saveCalibration();
  void resetCalibration();

  // Direct physical servo control (0..180 deg)
  bool setRawServo(uint8_t ch, uint8_t angle);
  void setAllRawServos(uint8_t angle);
  void disableAllServos();

  // Calibration controls
  bool setServoStandAngle(uint8_t ch, uint8_t angle, bool moveNow = true);
  void captureCurrentAsStand();
  void captureCurrentAsSit();
  void captureCurrentAsLie();
  void captureCurrentAsWave();
  bool hasSitPose() const { return _hasSitPose; }
  bool hasLiePose() const { return _hasLiePose; }
  bool hasWavePose() const { return _hasWavePose; }
  bool setServoTrim(uint8_t ch, int8_t trim);
  bool setServoDirection(uint8_t ch, int8_t dir);
  bool setServoLimits(uint8_t ch, uint8_t minA, uint8_t maxA);
  const ServoConfig &getServoConfig(uint8_t ch) const;

  // Logical leg control (joint angles & 2-segment IK)
  void setLegAngles(LegIndex leg, const LegAngles &angles, bool flushNow = true);
  bool setLegFoot(LegIndex leg, const FootTarget &foot, bool flushNow = true);
  // Safe manual single-leg IK (stops gait/interpolation so tick loop won't overwrite it)
  bool setManualLegFoot(LegIndex leg, const FootTarget &foot);
  LegAngles solveLegIK(const FootTarget &foot, bool *clamped = nullptr) const;

  // Built-in postures & smooth transitions
  void moveToHome(uint16_t durationMs = 1000);  // All servos to 90 + trim
  void moveToStand(uint16_t durationMs = 1100);
  void moveToSit(uint16_t durationMs = 1200);
  void moveToLie(uint16_t durationMs = 1200);
  void waveHello(uint16_t durationMs = 1100);

  // Gait controls
  void setMode(RobotMode mode);
  RobotMode getMode() const { return _mode; }
  bool isWalkingMode() const;
  const char *getModeName() const;

  // Gait & geometry parameters
  void setLinkLengths(float l1Mm, float l2Mm);
  void setGaitParams(float standHeightMm, float strideMm, float stepHeightMm,
                     uint16_t cycleMs);
  float getL1() const { return _l1Mm; }
  float getL2() const { return _l2Mm; }
  void setCalibStandHeight(float heightMm);
  float getCalibStandHeight() const { return _calibStandHeightMm; }
  float getStandHeight() const { return _standHeightMm; }
  float getStride() const { return _strideMm; }
  float getStepHeight() const { return _stepHeightMm; }
  uint16_t getCycleMs() const { return _cycleMs; }
  void setSteerTrim(int8_t trimPct);
  int8_t getSteerTrim() const { return _steerTrim; }

  uint8_t getCurrentRawAngle(uint8_t ch) const;
  bool isEnabled() const { return _enabled; }

  // IMU self-balancing controls (Roll > 0: right down, Pitch > 0: nose down)
  void setImuAngles(float rollDeg, float pitchDeg);
  void onImuStale();
  void setBalanceEnabled(bool enabled);
  bool isBalanceEnabled() const { return _balanceEnabled; }

private:
  PCA9685Driver &_driver;
  Preferences _prefs;
  ServoConfig _cfg[NUM_SERVOS];

  // Current & interpolation target in physical angles (float for smoothness)
  float _currentRaw[NUM_SERVOS];
  float _startRaw[NUM_SERVOS];
  float _targetRaw[NUM_SERVOS];
  bool _enabled;

  // Saved custom poses (raw physical angles, persisted in NVS)
  uint8_t _sitPose[NUM_SERVOS];
  uint8_t _liePose[NUM_SERVOS];
  uint8_t _wavePose[NUM_SERVOS];
  bool _hasSitPose;
  bool _hasLiePose;
  bool _hasWavePose;

  // Smooth transition state (supports 2-stage transitions such as SIT -> STAND)
  enum class Posture : uint8_t { OTHER = 0, STAND, SIT, LIE, WAVE };
  Posture _lastPosture;
  bool _interpolating;
  uint32_t _interpStartMs;
  uint16_t _interpDurationMs;
  bool _hasNextInterp;
  float _nextTargetRaw[NUM_SERVOS];
  uint16_t _nextInterpDurationMs;

  // Gait state
  RobotMode _mode;
  uint32_t _lastTickMs;
  float _gaitPhase; // [0, 1)
  float _gaitRamp;  // Smooth 0..1 amplitude ramp on gait start
  float _l1Mm;
  float _l2Mm;
  float _calibStandHeightMm;
  float _standHeightMm;
  float _strideMm;
  float _stepHeightMm;
  uint16_t _cycleMs;
  int8_t _steerTrim; // -40..+40 (%): <0 steers LEFT, >0 steers RIGHT

  // IMU balance state + anti-oscillation guard
  bool _standingActive;
  bool _balanceEnabled;
  float _imuRollDeg;
  float _imuPitchDeg;
  float _prevBalRoll;
  float _prevBalPitch;
  uint8_t _balOscillCount;
  uint32_t _lastOscillMs;
  float _balDzFilt[NUM_LEGS];

  uint8_t logicalToPhysical(uint8_t ch, float logicalDeg) const;
  uint8_t ikToPhysical(uint8_t ch, float ikDeg, float standIkDeg) const;
  float getBalanceZOffset(LegIndex leg) const;
  void startInterpolation(const float targetAngles[NUM_SERVOS], uint16_t durationMs);
  void applyCurrentToDriver();
  void stepGait(float dtSec);
  void stepCrawl(float dtSec);
};
