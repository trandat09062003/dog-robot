#include "Quadruped.h"
#include <math.h>

static constexpr uint32_t CONTROL_TICK_MS = 20; // 50 Hz update rate
static constexpr char NVS_NAMESPACE[] = "dog_cal";

Quadruped::Quadruped(PCA9685Driver &driver)
    : _driver(driver),
      _enabled(false),
      _hasSitPose(false),
      _hasLiePose(false),
      _hasWavePose(false),
      _lastPosture(Posture::OTHER),
      _interpolating(false),
      _interpStartMs(0),
      _interpDurationMs(0),
      _hasNextInterp(false),
      _nextInterpDurationMs(0),
      _mode(RobotMode::IDLE_OFF),
      _lastTickMs(0),
      _gaitPhase(0.0f),
      _gaitRamp(0.0f),
      _l1Mm(100.0f),
      _l2Mm(130.0f),
      _calibStandHeightMm(180.0f),
      _standHeightMm(180.0f),
      _strideMm(44.0f),
      _stepHeightMm(26.0f),
      _cycleMs(500),
      _steerTrim(0),
      _standingActive(false),
      _balanceEnabled(false),
      _imuRollDeg(0.0f),
      _imuPitchDeg(0.0f),
      _prevBalRoll(0.0f),
      _prevBalPitch(0.0f),
      _balOscillCount(0),
      _lastOscillMs(0) {
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    _balDzFilt[i] = 0.0f;
  }
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    _cfg[i] = DEFAULT_SERVO_CONFIG[i];
    _currentRaw[i] = static_cast<float>(_cfg[i].zeroAngle);
    _startRaw[i] = _currentRaw[i];
    _targetRaw[i] = _currentRaw[i];
    _sitPose[i] = _cfg[i].standAngle;
    _liePose[i] = _cfg[i].standAngle;
    _wavePose[i] = _cfg[i].standAngle;
  }
}

void Quadruped::begin() {
  loadCalibration();
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    _currentRaw[i] = static_cast<float>(
        constrain(_cfg[i].standAngle, _cfg[i].minAngle, _cfg[i].maxAngle));
    _startRaw[i] = _currentRaw[i];
    _targetRaw[i] = _currentRaw[i];
  }
  _lastTickMs = millis();
  disableAllServos();
}

void Quadruped::loadCalibration() {
  if (!_prefs.begin(NVS_NAMESPACE, true)) {
    return;
  }
  if (_prefs.getUChar("valid", 0) == 0xA5) {
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
      char key[8];
      snprintf(key, sizeof(key), "n%u", i);
      _cfg[i].minAngle = _prefs.getUChar(key, DEFAULT_SERVO_CONFIG[i].minAngle);
      snprintf(key, sizeof(key), "x%u", i);
      _cfg[i].maxAngle = _prefs.getUChar(key, DEFAULT_SERVO_CONFIG[i].maxAngle);
      snprintf(key, sizeof(key), "s%u", i);
      uint8_t sa = _prefs.getUChar(key, DEFAULT_SERVO_CONFIG[i].standAngle);
      uint8_t clampedSa = constrain(sa, _cfg[i].minAngle, _cfg[i].maxAngle);
      if (clampedSa != sa) {
        Serial.printf("[WARN] CH %u standAngle %u clamped to %u (limits %u..%u)\n",
                      i, sa, clampedSa, _cfg[i].minAngle, _cfg[i].maxAngle);
      }
      _cfg[i].standAngle = clampedSa;
      snprintf(key, sizeof(key), "t%u", i);
      _cfg[i].trim = _prefs.getChar(key, DEFAULT_SERVO_CONFIG[i].trim);
      snprintf(key, sizeof(key), "d%u", i);
      int8_t d = _prefs.getChar(key, DEFAULT_SERVO_CONFIG[i].direction);
      _cfg[i].direction = (d >= 0) ? 1 : -1;
    }
    _l1Mm = _prefs.getFloat("l1", _l1Mm);
    _l2Mm = _prefs.getFloat("l2", _l2Mm);
    _calibStandHeightMm = constrain(_prefs.getFloat("calh", _calibStandHeightMm), 80.0f, (_l1Mm + _l2Mm) * 0.92f);
    _standHeightMm = _prefs.getFloat("gh", _calibStandHeightMm);
    _strideMm = _prefs.getFloat("gst", _strideMm);
    _stepHeightMm = _prefs.getFloat("gli", _stepHeightMm);
    _cycleMs = _prefs.getUShort("gms", _cycleMs);
    setGaitParams(_standHeightMm, _strideMm, _stepHeightMm, _cycleMs);
    _steerTrim = constrain(_prefs.getChar("steer", 0), static_cast<int8_t>(-40), static_cast<int8_t>(40));

    _hasSitPose = _prefs.getBool("hsit", false) &&
                  (_prefs.getBytes("p_sit", _sitPose, NUM_SERVOS) == NUM_SERVOS);
    _hasLiePose = _prefs.getBool("hlie", false) &&
                  (_prefs.getBytes("p_lie", _liePose, NUM_SERVOS) == NUM_SERVOS);
    _hasWavePose = _prefs.getBool("hwav", false) &&
                   (_prefs.getBytes("p_wav", _wavePose, NUM_SERVOS) == NUM_SERVOS);
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
      _sitPose[i] = constrain(_sitPose[i], _cfg[i].minAngle, _cfg[i].maxAngle);
      _liePose[i] = constrain(_liePose[i], _cfg[i].minAngle, _cfg[i].maxAngle);
      _wavePose[i] = constrain(_wavePose[i], _cfg[i].minAngle, _cfg[i].maxAngle);
    }
  }
  _prefs.end();
}

void Quadruped::saveCalibration() {
  if (!_prefs.begin(NVS_NAMESPACE, false)) {
    return;
  }
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "s%u", i);
    _prefs.putUChar(key, _cfg[i].standAngle);
    snprintf(key, sizeof(key), "t%u", i);
    _prefs.putChar(key, _cfg[i].trim);
    snprintf(key, sizeof(key), "d%u", i);
    _prefs.putChar(key, _cfg[i].direction);
    snprintf(key, sizeof(key), "n%u", i);
    _prefs.putUChar(key, _cfg[i].minAngle);
    snprintf(key, sizeof(key), "x%u", i);
    _prefs.putUChar(key, _cfg[i].maxAngle);
  }
  _prefs.putFloat("l1", _l1Mm);
  _prefs.putFloat("l2", _l2Mm);
  _prefs.putFloat("calh", _calibStandHeightMm);
  _prefs.putFloat("gh", _standHeightMm);
  _prefs.putFloat("gst", _strideMm);
  _prefs.putFloat("gli", _stepHeightMm);
  _prefs.putUShort("gms", _cycleMs);
  _prefs.putChar("steer", _steerTrim);
  _prefs.putBool("hsit", _hasSitPose);
  _prefs.putBool("hlie", _hasLiePose);
  _prefs.putBool("hwav", _hasWavePose);
  if (_hasSitPose) {
    _prefs.putBytes("p_sit", _sitPose, NUM_SERVOS);
  }
  if (_hasLiePose) {
    _prefs.putBytes("p_lie", _liePose, NUM_SERVOS);
  }
  if (_hasWavePose) {
    _prefs.putBytes("p_wav", _wavePose, NUM_SERVOS);
  }
  _prefs.putUChar("valid", 0xA5);
  _prefs.end();
}

void Quadruped::resetCalibration() {
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    _cfg[i] = DEFAULT_SERVO_CONFIG[i];
    _sitPose[i] = _cfg[i].standAngle;
    _liePose[i] = _cfg[i].standAngle;
    _wavePose[i] = _cfg[i].standAngle;
  }
  _hasSitPose = false;
  _hasLiePose = false;
  _hasWavePose = false;
  _l1Mm = 100.0f;
  _l2Mm = 130.0f;
  _calibStandHeightMm = 180.0f;
  _standHeightMm = 180.0f;
  _strideMm = 44.0f;
  _stepHeightMm = 26.0f;
  _cycleMs = 500;
  _steerTrim = 0;
  saveCalibration();
}

bool Quadruped::setRawServo(uint8_t ch, uint8_t angle) {
  if (ch >= NUM_SERVOS) {
    return false;
  }
  _mode = RobotMode::POSE;
  _standingActive = false;
  _lastPosture = Posture::OTHER;
  _interpolating = false;
  _hasNextInterp = false;
  _enabled = true;
  uint8_t clamped = constrain(angle, _cfg[ch].minAngle, _cfg[ch].maxAngle);
  _currentRaw[ch] = static_cast<float>(clamped);
  _targetRaw[ch] = _currentRaw[ch];
  return _driver.setAngle(ch, clamped);
}

void Quadruped::setAllRawServos(uint8_t angle) {
  _mode = RobotMode::POSE;
  _standingActive = false;
  _lastPosture = Posture::OTHER;
  _interpolating = false;
  _hasNextInterp = false;
  _enabled = true;
  for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
    uint8_t clamped = constrain(angle, _cfg[ch].minAngle, _cfg[ch].maxAngle);
    _currentRaw[ch] = static_cast<float>(clamped);
    _targetRaw[ch] = _currentRaw[ch];
    _driver.setAngleBuffered(ch, clamped);
  }
  _driver.flush();
}

void Quadruped::disableAllServos() {
  _mode = RobotMode::IDLE_OFF;
  _standingActive = false;
  _lastPosture = Posture::OTHER;
  _interpolating = false;
  _hasNextInterp = false;
  _enabled = false;
  _driver.disableAll();
}

bool Quadruped::setServoStandAngle(uint8_t ch, uint8_t angle, bool moveNow) {
  if (ch >= NUM_SERVOS) {
    return false;
  }
  uint8_t clamped = constrain(angle, _cfg[ch].minAngle, _cfg[ch].maxAngle);
  _cfg[ch].standAngle = clamped;
  if (moveNow) {
    return setRawServo(ch, clamped);
  }
  return true;
}

void Quadruped::captureCurrentAsStand() {
  for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
    int cur = static_cast<int>(lroundf(_currentRaw[ch]));
    _cfg[ch].standAngle = static_cast<uint8_t>(
        constrain(cur, static_cast<int>(_cfg[ch].minAngle),
                  static_cast<int>(_cfg[ch].maxAngle)));
  }
}

void Quadruped::captureCurrentAsSit() {
  for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
    int cur = static_cast<int>(lroundf(_currentRaw[ch]));
    _sitPose[ch] = static_cast<uint8_t>(
        constrain(cur, static_cast<int>(_cfg[ch].minAngle),
                  static_cast<int>(_cfg[ch].maxAngle)));
  }
  _hasSitPose = true;
}

void Quadruped::captureCurrentAsLie() {
  for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
    int cur = static_cast<int>(lroundf(_currentRaw[ch]));
    _liePose[ch] = static_cast<uint8_t>(
        constrain(cur, static_cast<int>(_cfg[ch].minAngle),
                  static_cast<int>(_cfg[ch].maxAngle)));
  }
  _hasLiePose = true;
}

void Quadruped::captureCurrentAsWave() {
  for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
    int cur = static_cast<int>(lroundf(_currentRaw[ch]));
    _wavePose[ch] = static_cast<uint8_t>(
        constrain(cur, static_cast<int>(_cfg[ch].minAngle),
                  static_cast<int>(_cfg[ch].maxAngle)));
  }
  _hasWavePose = true;
}

bool Quadruped::setServoTrim(uint8_t ch, int8_t trim) {
  if (ch >= NUM_SERVOS) {
    return false;
  }
  _cfg[ch].trim = constrain(trim, static_cast<int8_t>(-45), static_cast<int8_t>(45));
  return true;
}

bool Quadruped::setServoDirection(uint8_t ch, int8_t dir) {
  if (ch >= NUM_SERVOS) {
    return false;
  }
  _cfg[ch].direction = (dir >= 0) ? 1 : -1;
  return true;
}

bool Quadruped::setServoLimits(uint8_t ch, uint8_t minA, uint8_t maxA) {
  if (ch >= NUM_SERVOS || minA >= maxA || maxA > 180) {
    return false;
  }
  _cfg[ch].minAngle = minA;
  _cfg[ch].maxAngle = maxA;
  _cfg[ch].standAngle = constrain(_cfg[ch].standAngle, minA, maxA);
  return true;
}

const ServoConfig &Quadruped::getServoConfig(uint8_t ch) const {
  return _cfg[ch < NUM_SERVOS ? ch : 0];
}

uint8_t Quadruped::logicalToPhysical(uint8_t ch, float logicalDeg) const {
  const ServoConfig &c = _cfg[ch];
  float raw = static_cast<float>(c.zeroAngle) +
              static_cast<float>(c.direction) * logicalDeg +
              static_cast<float>(c.trim);
  int rounded = static_cast<int>(lroundf(raw));
  return static_cast<uint8_t>(constrain(rounded, static_cast<int>(c.minAngle),
                                        static_cast<int>(c.maxAngle)));
}

// Note: Trim is intentionally NOT added here because standAngle is already
// physically calibrated on the robot. Trim only applies to logical/HOME 90 deg.
uint8_t Quadruped::ikToPhysical(uint8_t ch, float ikDeg, float standIkDeg) const {
  const ServoConfig &c = _cfg[ch];
  float raw = static_cast<float>(c.standAngle) +
              static_cast<float>(c.direction) * (ikDeg - standIkDeg);
  int rounded = static_cast<int>(lroundf(raw));
  return static_cast<uint8_t>(constrain(rounded, static_cast<int>(c.minAngle),
                                        static_cast<int>(c.maxAngle)));
}

LegAngles Quadruped::solveLegIK(const FootTarget &foot, bool *clamped) const {
  LegAngles out{0.0f, 35.0f, 70.0f};
  bool wasClamped = false;

  // 3D Shoulder IK with measured SpotMicro lateral shoulder offset (50 mm)
  static constexpr float SHOULDER_OFFSET_MM = 50.0f;
  float yTotal = SHOULDER_OFFSET_MM + foot.y;
  float zSafe = (foot.z < 10.0f) ? 10.0f : foot.z;
  float zEff2 = yTotal * yTotal + zSafe * zSafe - SHOULDER_OFFSET_MM * SHOULDER_OFFSET_MM;
  if (zEff2 < 100.0f) {
    zEff2 = 100.0f;
    wasClamped = true;
  }
  float zEff = sqrtf(zEff2);
  out.shoulder = (atan2f(zEff, SHOULDER_OFFSET_MM) + atan2f(yTotal, zSafe) - (PI * 0.5f)) * RAD_TO_DEG;

  // Planar 2-link IK in X-Z_eff plane
  float r = sqrtf(foot.x * foot.x + zEff * zEff);
  float minR = fabsf(_l1Mm - _l2Mm) + 5.0f;
  float maxR = (_l1Mm + _l2Mm) - 5.0f;
  if (r < minR) {
    r = minR;
    wasClamped = true;
  }
  if (r > maxR) {
    r = maxR;
    wasClamped = true;
  }

  float cosGamma = (_l1Mm * _l1Mm + _l2Mm * _l2Mm - r * r) / (2.0f * _l1Mm * _l2Mm);
  cosGamma = constrain(cosGamma, -1.0f, 1.0f);
  float gamma = acosf(cosGamma);
  out.knee = (PI - gamma) * RAD_TO_DEG;

  float phi = atan2f(foot.x, zEff);
  float cosDelta = (_l1Mm * _l1Mm + r * r - _l2Mm * _l2Mm) / (2.0f * _l1Mm * r);
  cosDelta = constrain(cosDelta, -1.0f, 1.0f);
  float delta = acosf(cosDelta);
  // SpotMicro knee-backward (<) leg geometry: thigh sits behind hip-to-foot line
  out.hip = (phi - delta) * RAD_TO_DEG;

  if (clamped != nullptr) {
    *clamped = wasClamped;
  }
  return out;
}

void Quadruped::setLegAngles(LegIndex leg, const LegAngles &angles, bool flushNow) {
  _enabled = true;
  uint8_t ch0 = LEG_CHANNELS[leg][JOINT_SHOULDER];
  uint8_t ch1 = LEG_CHANNELS[leg][JOINT_HIP];
  uint8_t ch2 = LEG_CHANNELS[leg][JOINT_KNEE];

  uint8_t a0 = logicalToPhysical(ch0, angles.shoulder);
  uint8_t a1 = logicalToPhysical(ch1, angles.hip);
  uint8_t a2 = logicalToPhysical(ch2, angles.knee);

  _currentRaw[ch0] = static_cast<float>(a0);
  _currentRaw[ch1] = static_cast<float>(a1);
  _currentRaw[ch2] = static_cast<float>(a2);
  _targetRaw[ch0] = _currentRaw[ch0];
  _targetRaw[ch1] = _currentRaw[ch1];
  _targetRaw[ch2] = _currentRaw[ch2];

  _driver.setAngleBuffered(ch0, a0);
  _driver.setAngleBuffered(ch1, a1);
  _driver.setAngleBuffered(ch2, a2);
  if (flushNow) {
    _driver.flush();
  }
}

bool Quadruped::setLegFoot(LegIndex leg, const FootTarget &foot, bool flushNow) {
  _enabled = true;
  // Use calibrated standing height so changing _standHeightMm actually raises/lowers the body
  LegAngles standIK = solveLegIK(FootTarget{0.0f, 0.0f, _calibStandHeightMm});
  bool clamped = false;
  LegAngles ang = solveLegIK(foot, &clamped);

  uint8_t ch0 = LEG_CHANNELS[leg][JOINT_SHOULDER];
  uint8_t ch1 = LEG_CHANNELS[leg][JOINT_HIP];
  uint8_t ch2 = LEG_CHANNELS[leg][JOINT_KNEE];

  uint8_t a0 = ikToPhysical(ch0, ang.shoulder, standIK.shoulder);
  uint8_t a1 = ikToPhysical(ch1, ang.hip, standIK.hip);
  uint8_t a2 = ikToPhysical(ch2, ang.knee, standIK.knee);

  _currentRaw[ch0] = static_cast<float>(a0);
  _currentRaw[ch1] = static_cast<float>(a1);
  _currentRaw[ch2] = static_cast<float>(a2);
  _targetRaw[ch0] = _currentRaw[ch0];
  _targetRaw[ch1] = _currentRaw[ch1];
  _targetRaw[ch2] = _currentRaw[ch2];

  _driver.setAngleBuffered(ch0, a0);
  _driver.setAngleBuffered(ch1, a1);
  _driver.setAngleBuffered(ch2, a2);
  bool ok = true;
  if (flushNow) {
    ok = _driver.flush();
  }
  return ok && !clamped;
}

bool Quadruped::setManualLegFoot(LegIndex leg, const FootTarget &foot) {
  _mode = RobotMode::POSE;
  _standingActive = false;
  _lastPosture = Posture::OTHER;
  _interpolating = false;
  _hasNextInterp = false;
  return setLegFoot(leg, foot, true);
}

void Quadruped::startInterpolation(const float targetAngles[NUM_SERVOS],
                                   uint16_t durationMs) {
  _enabled = true;
  _hasNextInterp = false;
  if (durationMs < CONTROL_TICK_MS) {
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
      _currentRaw[i] = targetAngles[i];
      _targetRaw[i] = targetAngles[i];
    }
    _interpolating = false;
    applyCurrentToDriver();
    return;
  }

  float maxDelta = 0.0f;
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    _startRaw[i] = _currentRaw[i];
    _targetRaw[i] = targetAngles[i];
    float d = fabsf(_targetRaw[i] - _startRaw[i]);
    if (d > maxDelta) {
      maxDelta = d;
    }
  }
  // Adaptive duration: smooth (~70 deg/s) while keeping enough torque to lift
  uint16_t adaptiveMs = static_cast<uint16_t>(lroundf(maxDelta * 14.0f));
  uint16_t finalMs = (adaptiveMs > durationMs) ? adaptiveMs : durationMs;
  if (finalMs > 1800) {
    finalMs = 1800;
  }
  _interpStartMs = millis();
  _interpDurationMs = finalMs;
  _interpolating = true;
}

void Quadruped::applyCurrentToDriver() {
  if (!_enabled) {
    return;
  }
  for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
    uint8_t angle = static_cast<uint8_t>(
        constrain(static_cast<int>(lroundf(_currentRaw[ch])),
                  static_cast<int>(_cfg[ch].minAngle),
                  static_cast<int>(_cfg[ch].maxAngle)));
    _driver.setAngleBuffered(ch, angle);
  }
  _driver.flush();
}

void Quadruped::moveToHome(uint16_t durationMs) {
  _mode = RobotMode::POSE;
  _standingActive = false;
  _lastPosture = Posture::OTHER;
  float target[NUM_SERVOS];
  for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
    target[ch] = static_cast<float>(logicalToPhysical(ch, 0.0f));
  }
  startInterpolation(target, durationMs);
}

void Quadruped::moveToStand(uint16_t durationMs) {
  bool fromSit = (_lastPosture == Posture::SIT || _lastPosture == Posture::WAVE);
  _mode = RobotMode::POSE;
  _standingActive = true;
  _lastPosture = Posture::STAND;

  float standTarget[NUM_SERVOS];
  for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
    standTarget[ch] = static_cast<float>(
        constrain(_cfg[ch].standAngle, _cfg[ch].minAngle, _cfg[ch].maxAngle));
  }

  if (fromSit && durationMs >= 300) {
    // 2-stage stand-up from SIT/WAVE:
    // Stage 1: lower front legs slightly (-25 mm) to shift weight forward,
    //          while rear legs pre-lift 25% out of dead-center.
    // Stage 2: smoothly lift all 4 legs to full STAND posture.
    float stage1[NUM_SERVOS];
    LegAngles standIK = solveLegIK(FootTarget{0.0f, 0.0f, _standHeightMm});
    float frontZ = constrain(_standHeightMm - 25.0f, 70.0f, _standHeightMm);
    LegAngles frontLean = solveLegIK(FootTarget{-10.0f, 0.0f, frontZ});

    for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
      uint8_t ch0 = LEG_CHANNELS[leg][JOINT_SHOULDER];
      uint8_t ch1 = LEG_CHANNELS[leg][JOINT_HIP];
      uint8_t ch2 = LEG_CHANNELS[leg][JOINT_KNEE];
      if (leg == LEG_FL || leg == LEG_FR) {
        stage1[ch0] = standTarget[ch0];
        stage1[ch1] = static_cast<float>(ikToPhysical(ch1, frontLean.hip, standIK.hip));
        stage1[ch2] = static_cast<float>(ikToPhysical(ch2, frontLean.knee, standIK.knee));
      } else {
        stage1[ch0] = standTarget[ch0];
        stage1[ch1] = _currentRaw[ch1] + 0.25f * (standTarget[ch1] - _currentRaw[ch1]);
        stage1[ch2] = _currentRaw[ch2] + 0.25f * (standTarget[ch2] - _currentRaw[ch2]);
      }
    }

    startInterpolation(stage1, 450);
    for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
      _nextTargetRaw[ch] = standTarget[ch];
    }
    _nextInterpDurationMs = 750;
    _hasNextInterp = true;
    return;
  }

  startInterpolation(standTarget, durationMs);
}

void Quadruped::moveToSit(uint16_t durationMs) {
  _mode = RobotMode::POSE;
  _standingActive = false;
  _lastPosture = Posture::SIT;
  float target[NUM_SERVOS];
  if (_hasSitPose) {
    for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
      target[ch] = static_cast<float>(
          constrain(_sitPose[ch], _cfg[ch].minAngle, _cfg[ch].maxAngle));
    }
    startInterpolation(target, durationMs);
    return;
  }
  LegAngles standIK = solveLegIK(FootTarget{0.0f, 0.0f, _standHeightMm});
  LegAngles front = solveLegIK(FootTarget{15.0f, 0.0f, _standHeightMm * 1.05f});
  LegAngles rear = solveLegIK(FootTarget{-20.0f, 0.0f, _standHeightMm * 0.55f});

  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    const LegAngles &a = (leg == LEG_FL || leg == LEG_FR) ? front : rear;
    uint8_t ch0 = LEG_CHANNELS[leg][JOINT_SHOULDER];
    uint8_t ch1 = LEG_CHANNELS[leg][JOINT_HIP];
    uint8_t ch2 = LEG_CHANNELS[leg][JOINT_KNEE];
    target[ch0] = static_cast<float>(ikToPhysical(ch0, a.shoulder, standIK.shoulder));
    target[ch1] = static_cast<float>(ikToPhysical(ch1, a.hip, standIK.hip));
    target[ch2] = static_cast<float>(ikToPhysical(ch2, a.knee, standIK.knee));
  }
  startInterpolation(target, durationMs);
}

void Quadruped::moveToLie(uint16_t durationMs) {
  _mode = RobotMode::POSE;
  _standingActive = false;
  _lastPosture = Posture::LIE;
  float target[NUM_SERVOS];
  if (_hasLiePose) {
    for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
      target[ch] = static_cast<float>(
          constrain(_liePose[ch], _cfg[ch].minAngle, _cfg[ch].maxAngle));
    }
    startInterpolation(target, durationMs);
    return;
  }
  LegAngles standIK = solveLegIK(FootTarget{0.0f, 0.0f, _standHeightMm});
  LegAngles lie = solveLegIK(FootTarget{0.0f, 0.0f, (_l1Mm + _l2Mm) * 0.35f});
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    uint8_t ch0 = LEG_CHANNELS[leg][JOINT_SHOULDER];
    uint8_t ch1 = LEG_CHANNELS[leg][JOINT_HIP];
    uint8_t ch2 = LEG_CHANNELS[leg][JOINT_KNEE];
    target[ch0] = static_cast<float>(ikToPhysical(ch0, lie.shoulder, standIK.shoulder));
    target[ch1] = static_cast<float>(ikToPhysical(ch1, lie.hip, standIK.hip));
    target[ch2] = static_cast<float>(ikToPhysical(ch2, lie.knee, standIK.knee));
  }
  startInterpolation(target, durationMs);
}

void Quadruped::waveHello(uint16_t durationMs) {
  _mode = RobotMode::POSE;
  _standingActive = false;
  _lastPosture = Posture::WAVE;
  float target[NUM_SERVOS];
  if (_hasWavePose) {
    for (uint8_t ch = 0; ch < NUM_SERVOS; ++ch) {
      target[ch] = static_cast<float>(
          constrain(_wavePose[ch], _cfg[ch].minAngle, _cfg[ch].maxAngle));
    }
    startInterpolation(target, durationMs);
    return;
  }
  // Fallback pose: sit on rear legs and extend FL forward (no waving)
  LegAngles standIK = solveLegIK(FootTarget{0.0f, 0.0f, _standHeightMm});
  LegAngles flForward = solveLegIK(FootTarget{_l1Mm * 0.85f, 0.0f, _standHeightMm * 0.45f});
  LegAngles frSupport = solveLegIK(FootTarget{15.0f, 0.0f, _standHeightMm * 1.05f});
  LegAngles rearSit = solveLegIK(FootTarget{-20.0f, 0.0f, _standHeightMm * 0.55f});

  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    const LegAngles &a = (leg == LEG_FL) ? flForward : ((leg == LEG_FR) ? frSupport : rearSit);
    uint8_t ch0 = LEG_CHANNELS[leg][JOINT_SHOULDER];
    uint8_t ch1 = LEG_CHANNELS[leg][JOINT_HIP];
    uint8_t ch2 = LEG_CHANNELS[leg][JOINT_KNEE];
    target[ch0] = static_cast<float>(ikToPhysical(ch0, a.shoulder, standIK.shoulder));
    target[ch1] = static_cast<float>(ikToPhysical(ch1, a.hip, standIK.hip));
    target[ch2] = static_cast<float>(ikToPhysical(ch2, a.knee, standIK.knee));
  }
  startInterpolation(target, durationMs);
}

bool Quadruped::isWalkingMode() const {
  return (_mode == RobotMode::WALK_FWD || _mode == RobotMode::WALK_BACK ||
          _mode == RobotMode::TURN_LEFT || _mode == RobotMode::TURN_RIGHT ||
          _mode == RobotMode::STRAFE_LEFT || _mode == RobotMode::STRAFE_RIGHT ||
          _mode == RobotMode::CRAWL_FWD);
}

void Quadruped::setMode(RobotMode mode) {
  if (mode == RobotMode::IDLE_OFF) {
    disableAllServos();
    return;
  }
  if (mode == RobotMode::POSE) {
    moveToStand(900);
    return;
  }
  bool wasWalking = isWalkingMode();
  bool modeChanged = (_mode != mode);
  _interpolating = false;
  _hasNextInterp = false;
  _lastPosture = Posture::OTHER;
  _enabled = true;
  if (!wasWalking) {
    _gaitPhase = 0.0f;
    _gaitRamp = 0.0f;
  } else if (modeChanged) {
    // Smoothly ramp amplitude down/up when changing walking direction
    _gaitRamp = 0.25f;
  }
  _mode = mode;
}

const char *Quadruped::getModeName() const {
  switch (_mode) {
  case RobotMode::IDLE_OFF:
    return "OFF";
  case RobotMode::POSE:
    return "POSE";
  case RobotMode::WALK_FWD:
    return "WALK_FWD";
  case RobotMode::WALK_BACK:
    return "WALK_BACK";
  case RobotMode::TURN_LEFT:
    return "TURN_LEFT";
  case RobotMode::TURN_RIGHT:
    return "TURN_RIGHT";
  case RobotMode::STRAFE_LEFT:
    return "STRAFE_LEFT";
  case RobotMode::STRAFE_RIGHT:
    return "STRAFE_RIGHT";
  case RobotMode::CRAWL_FWD:
    return "CRAWL_FWD";
  default:
    return "UNKNOWN";
  }
}

void Quadruped::setLinkLengths(float l1Mm, float l2Mm) {
  _l1Mm = constrain(l1Mm, 30.0f, 300.0f);
  _l2Mm = constrain(l2Mm, 30.0f, 300.0f);
}

void Quadruped::setCalibStandHeight(float heightMm) {
  float maxH = (_l1Mm + _l2Mm) * 0.92f;
  _calibStandHeightMm = constrain(heightMm, 80.0f, maxH);
  _standHeightMm = _calibStandHeightMm;
}

void Quadruped::setGaitParams(float standHeightMm, float strideMm,
                              float stepHeightMm, uint16_t cycleMs) {
  float maxH = (_l1Mm + _l2Mm) * 0.92f;
  _standHeightMm = constrain(standHeightMm, 50.0f, maxH);
  _strideMm = constrain(strideMm, 10.0f, 120.0f);
  _stepHeightMm = constrain(stepHeightMm, 5.0f, 60.0f);
  _cycleMs = constrain(cycleMs, static_cast<uint16_t>(300), static_cast<uint16_t>(3000));
}

void Quadruped::setSteerTrim(int8_t trimPct) {
  _steerTrim = constrain(trimPct, static_cast<int8_t>(-40), static_cast<int8_t>(40));
}

uint8_t Quadruped::getCurrentRawAngle(uint8_t ch) const {
  if (ch >= NUM_SERVOS) {
    return 0;
  }
  return static_cast<uint8_t>(lroundf(_currentRaw[ch]));
}

void Quadruped::setImuAngles(float rollDeg, float pitchDeg) {
  if (_balanceEnabled) {
    uint32_t now = millis();
    // Anti-oscillation guard (inspired by Nova-SM2): detect rapid sign flips or violent jerks
    float dRoll = fabsf(rollDeg - _prevBalRoll);
    float dPitch = fabsf(pitchDeg - _prevBalPitch);
    bool rollFlip = (_prevBalRoll * rollDeg < 0.0f) && (fabsf(rollDeg) > 4.0f) && (fabsf(_prevBalRoll) > 4.0f);
    bool pitchFlip = (_prevBalPitch * pitchDeg < 0.0f) && (fabsf(pitchDeg) > 4.0f) && (fabsf(_prevBalPitch) > 4.0f);

    if (dRoll > 6.5f || dPitch > 6.5f || rollFlip || pitchFlip) {
      if (now - _lastOscillMs > 1200) {
        _balOscillCount = 0;
      }
      _lastOscillMs = now;
      _balOscillCount++;
      if (_balOscillCount >= 4) {
        _balanceEnabled = false;
        _balOscillCount = 0;
        for (uint8_t i = 0; i < NUM_LEGS; ++i) {
          _balDzFilt[i] = 0.0f;
        }
        Serial.println(F("[SAFETY] IMU Balance auto-disabled due to oscillation!"));
      }
    } else if (now - _lastOscillMs > 1500) {
      _balOscillCount = 0;
    }

    // Update smoothed balance Z offsets per leg (EMA alpha = 0.25)
    // Scaled for W=200mm (half=100mm -> ~1.75mm/deg) and L=300mm (half=150mm -> ~2.6mm/deg)
    float r = (fabsf(rollDeg) < 1.5f) ? 0.0f : rollDeg;
    float p = (fabsf(pitchDeg) < 1.5f) ? 0.0f : pitchDeg;
    float dzRoll = constrain(r * 1.3f, -20.0f, 20.0f);
    float dzPitch = constrain(p * 1.9f, -20.0f, 20.0f);
    for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
      bool isFront = (leg == LEG_FL || leg == LEG_FR);
      bool isLeft = (leg == LEG_FL || leg == LEG_RL);
      float targetDz = constrain((isFront ? dzPitch : -dzPitch) + (isLeft ? -dzRoll : dzRoll),
                                 -22.0f, 22.0f);
      _balDzFilt[leg] += 0.25f * (targetDz - _balDzFilt[leg]);
    }
  } else {
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      _balDzFilt[i] = 0.0f;
    }
  }
  _prevBalRoll = rollDeg;
  _prevBalPitch = pitchDeg;
  _imuRollDeg = rollDeg;
  _imuPitchDeg = pitchDeg;
}

void Quadruped::onImuStale() {
  if (_balanceEnabled) {
    _balanceEnabled = false;
    _balOscillCount = 0;
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      _balDzFilt[i] = 0.0f;
    }
    Serial.println(F("[SAFETY] IMU data stale (>200ms) -> Balance auto-disabled!"));
  }
}

void Quadruped::setBalanceEnabled(bool enabled) {
  _balanceEnabled = enabled;
  _balOscillCount = 0;
  _lastOscillMs = millis();
  if (!enabled) {
    for (uint8_t i = 0; i < NUM_LEGS; ++i) {
      _balDzFilt[i] = 0.0f;
    }
  }
}

float Quadruped::getBalanceZOffset(LegIndex leg) const {
  if (!_balanceEnabled || leg >= NUM_LEGS) {
    return 0.0f;
  }
  return _balDzFilt[leg];
}

void Quadruped::stepGait(float dtSec) {
  // Smooth Cycloid trot trajectory (zero velocity at liftoff & touchdown)
  // with 6% 4-leg overlap and forward CoM shift (-12 mm foot offset) to unload rear legs.
  if (_gaitRamp < 1.0f) {
    _gaitRamp += dtSec / 0.7f;
    if (_gaitRamp > 1.0f) {
      _gaitRamp = 1.0f;
    }
  }
  float liftRamp = constrain(_gaitRamp / 0.35f, 0.0f, 1.0f);
  float strideRamp = constrain((_gaitRamp - 0.30f) / 0.70f, 0.0f, 1.0f);

  float effStride = _strideMm * strideRamp;
  float effLift = _stepHeightMm * liftRamp;

  float dPhase = dtSec / (static_cast<float>(_cycleMs) / 1000.0f);
  _gaitPhase += dPhase;
  if (_gaitPhase >= 1.0f) {
    _gaitPhase -= floorf(_gaitPhase);
  }

  // 44% Cycloid swing / 56% stance -> 6% 4-leg ground overlap before each pair lifts
  static constexpr float SWING_FRAC = 0.44f;
  // Shift feet slightly backward (-12 mm) => shifts body CoM forward (+12 mm) to unload heavy rear legs
  float comFwdFootOffset = -12.0f * liftRamp;

  // Diagonal trot pairs: FL+RR at phase, FR+RL at phase+0.5
  const float legPhaseOffset[NUM_LEGS] = {0.0f, 0.5f, 0.5f, 0.0f};

  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    float p = _gaitPhase + legPhaseOffset[leg];
    if (p >= 1.0f) {
      p -= 1.0f;
    }

    float stridePos = 0.0f;
    float z = _standHeightMm;
    if (p < SWING_FRAC) {
      // Cycloid swing: zero horizontal & vertical velocity at both liftoff (u=0) and touchdown (u=1)
      float u = p / SWING_FRAC; // 0..1
      float twoPiU = 2.0f * PI * u;
      float sCyc = u - sinf(twoPiU) / (2.0f * PI);
      float hCyc = 0.5f * (1.0f - cosf(twoPiU));
      stridePos = -0.5f + sCyc;
      z = _standHeightMm - effLift * hCyc;
    } else {
      // Stance phase: steady linear ground push
      float u = (p - SWING_FRAC) / (1.0f - SWING_FRAC); // 0..1
      stridePos = 0.5f - u;
      z = _standHeightMm;
    }

    bool isFront = (leg == LEG_FL || leg == LEG_FR);
    bool isLeft = (leg == LEG_FL || leg == LEG_RL);

    float x = comFwdFootOffset;
    float dyBody = 0.0f; // + = toward robot's LEFT side

    if (_mode == RobotMode::WALK_FWD || _mode == RobotMode::WALK_BACK) {
      float dirSign = (_mode == RobotMode::WALK_FWD) ? 1.0f : -1.0f;
      // Steer trim: <0 shortens left / lengthens right (pulls LEFT); >0 pulls RIGHT
      float trimFactor = static_cast<float>(_steerTrim) / 100.0f;
      float sideScale = isLeft ? (1.0f + trimFactor) : (1.0f - trimFactor);
      x += dirSign * effStride * sideScale * stridePos;
      dyBody = 0.0f;
    } else if (_mode == RobotMode::TURN_LEFT || _mode == RobotMode::TURN_RIGHT) {
      // Circular-arc yaw turn for L=300mm (half=150), W=200mm (half=100), R=180.3mm
      float yawSign = (_mode == RobotMode::TURN_LEFT) ? 1.0f : -1.0f;
      float yawArc = 34.0f * strideRamp;
      float xSign = isLeft ? -yawSign : yawSign;
      float ySign = isFront ? yawSign : -yawSign;
      x += xSign * (0.55f * yawArc) * stridePos;
      dyBody = ySign * (0.83f * yawArc) * stridePos;
    } else if (_mode == RobotMode::STRAFE_LEFT || _mode == RobotMode::STRAFE_RIGHT) {
      // Lateral crab-walk using shoulder joints (+/- 14 mm)
      float strafeSign = (_mode == RobotMode::STRAFE_LEFT) ? 1.0f : -1.0f;
      float latStride = 28.0f * strideRamp;
      dyBody = strafeSign * latStride * stridePos;
    }

    // Convert body-left displacement (dyBody) to per-leg outward foot.y
    float y = isLeft ? dyBody : -dyBody;
    z += getBalanceZOffset(static_cast<LegIndex>(leg));
    setLegFoot(static_cast<LegIndex>(leg), FootTarget{x, y, z}, false);
  }
  _driver.flush();
}

void Quadruped::stepCrawl(float dtSec) {
  // Static-stable 3-leg-on-ground Cycloid crawl gait with PRE-LIFT CoM weight shift.
  // Each leg slot (25% of cycle) = 6% 4-leg pre-shift + 19% Cycloid swing.
  // Leg swing order: RL (0.06..0.25) -> FL (0.31..0.50) -> RR (0.56..0.75) -> FR (0.81..1.00)
  if (_gaitRamp < 1.0f) {
    _gaitRamp += dtSec / 0.8f;
    if (_gaitRamp > 1.0f) {
      _gaitRamp = 1.0f;
    }
  }
  // Scale crawl cycle from user _cycleMs (4x trot cycle, clamped 1.4s..6.0s)
  float crawlCycleSec = constrain((static_cast<float>(_cycleMs) * 4.0f) / 1000.0f, 1.4f, 6.0f);
  static constexpr float PRE_SHIFT_FRAC = 0.06f; // All 4 legs on ground while shifting CoM
  static constexpr float SWING_FRAC = 0.19f;     // Cycloid swing duration (total slot = 0.25)

  _gaitPhase += dtSec / crawlCycleSec;
  if (_gaitPhase >= 1.0f) {
    _gaitPhase -= floorf(_gaitPhase);
  }

  float effStride = (_strideMm * 0.85f) * _gaitRamp;
  float effLift = _stepHeightMm * _gaitRamp;

  // Phase-advanced (+0.04) lateral & longitudinal weight shift BEFORE each leg lifts:
  //   - Before RL/FL lifts (0.00..0.50): dyBody > 0 (feet left => body shifts RIGHT)
  //   - Before RR/FR lifts (0.50..1.00): dyBody < 0 (feet right => body shifts LEFT)
  //   - Before RL/RR lifts: extra backward foot shift (-18 mm) => body shifts FORWARD off rear legs
  float dyBody = 18.0f * _gaitRamp * sinf(2.0f * PI * (_gaitPhase + 0.04f));
  float dxBody = (-12.0f - 6.0f * sinf(4.0f * PI * (_gaitPhase + 0.04f))) * _gaitRamp;

  // Swing start phase for each leg (after its 6% pre-shift): FL=0.31, FR=0.81, RL=0.06, RR=0.56
  const float legSwingStart[NUM_LEGS] = {
      0.25f + PRE_SHIFT_FRAC,
      0.75f + PRE_SHIFT_FRAC,
      0.00f + PRE_SHIFT_FRAC,
      0.50f + PRE_SHIFT_FRAC
  };

  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    float p = _gaitPhase - legSwingStart[leg];
    if (p < 0.0f) {
      p += 1.0f;
    }

    float stridePos = 0.0f;
    float z = _standHeightMm;
    if (p < SWING_FRAC) {
      // Cycloid swing: zero velocity at liftoff & touchdown
      float u = p / SWING_FRAC; // 0..1
      float twoPiU = 2.0f * PI * u;
      float sCyc = u - sinf(twoPiU) / (2.0f * PI);
      float hCyc = 0.5f * (1.0f - cosf(twoPiU));
      stridePos = -0.5f + sCyc;
      z = _standHeightMm - effLift * hCyc;
    } else {
      float u = (p - SWING_FRAC) / (1.0f - SWING_FRAC); // 0..1
      stridePos = 0.5f - u; // steady ground push across 3-4 supporting legs
      z = _standHeightMm;
    }

    bool isLeft = (leg == LEG_FL || leg == LEG_RL);
    float trimFactor = static_cast<float>(_steerTrim) / 100.0f;
    float sideScale = isLeft ? (1.0f + trimFactor) : (1.0f - trimFactor);
    float x = dxBody + effStride * sideScale * stridePos;
    float y = isLeft ? dyBody : -dyBody;
    z += getBalanceZOffset(static_cast<LegIndex>(leg));
    setLegFoot(static_cast<LegIndex>(leg), FootTarget{x, y, z}, false);
  }
  _driver.flush();
}

void Quadruped::update() {
  uint32_t now = millis();
  if (now - _lastTickMs < CONTROL_TICK_MS) {
    return;
  }
  float dtSec = static_cast<float>(now - _lastTickMs) / 1000.0f;
  _lastTickMs = now;

  if (_interpolating) {
    uint32_t elapsed = now - _interpStartMs;
    float t = static_cast<float>(elapsed) / static_cast<float>(_interpDurationMs);
    if (t >= 1.0f) {
      t = 1.0f;
      _interpolating = false;
    }
    // 5th-order minimum-jerk S-curve: zero velocity & zero acceleration at start/end
    float t3 = t * t * t;
    float s = t3 * (t * (6.0f * t - 15.0f) + 10.0f);
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
      _currentRaw[i] = _startRaw[i] + (_targetRaw[i] - _startRaw[i]) * s;
    }
    applyCurrentToDriver();
    if (!_interpolating && _hasNextInterp) {
      float nextCopy[NUM_SERVOS];
      for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
        nextCopy[i] = _nextTargetRaw[i];
      }
      uint16_t nextDur = _nextInterpDurationMs;
      startInterpolation(nextCopy, nextDur);
    }
    return;
  }

  if (_mode == RobotMode::CRAWL_FWD) {
    stepCrawl(dtSec);
  } else if (_mode == RobotMode::WALK_FWD || _mode == RobotMode::WALK_BACK ||
      _mode == RobotMode::TURN_LEFT || _mode == RobotMode::TURN_RIGHT ||
      _mode == RobotMode::STRAFE_LEFT || _mode == RobotMode::STRAFE_RIGHT) {
    stepGait(dtSec);
  } else if (_mode == RobotMode::POSE && _standingActive && _balanceEnabled && _enabled) {
    for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
      float z = _standHeightMm + getBalanceZOffset(static_cast<LegIndex>(leg));
      setLegFoot(static_cast<LegIndex>(leg), FootTarget{0.0f, 0.0f, z}, false);
    }
    _driver.flush();
  }
}
