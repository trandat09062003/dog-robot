#pragma once

#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include "AutoAvoid.h"
#include "DualUltrasonic.h"
#include "EmailAlert.h"
#include "EspNowProtocol.h"
#include "PCA9685Driver.h"
#include "MPU6050IMU.h"
#include "Quadruped.h"
#include "SafetySystem.h"
#include "VisionBridge.h"

struct RobotTelemetry {
  bool gpsRx = false;
  bool gpsFix = false;
  double gpsLat = 0.0;
  double gpsLon = 0.0;
  uint8_t gpsSats = 0;
  uint32_t gpsSentences = 0;

  bool micOk = false;
  float micRms = 0.0f;
  float micPeak = 0.0f;
  bool micVoice = false;

  bool camConnected = false;
  uint8_t visHazard = 0;
  String visDir = "NONE";
  String visAction = "GO";
  String visLabel = "none";
  String camIp = "0.0.0.0";

  bool pcfOk = false;
  bool dropAlert = false;
  bool pirAlert = false;
  bool radarHuman = false;
  bool radarUartOk = false;
  uint8_t radarState = 0;
  uint16_t radarDistCm = 0;
  uint8_t batPct = 100;
  float batVolts = 8.4f;

  bool espNowPaired = false;
  bool espNowAlive = false;
  bool failsafe = false;
  uint8_t handleBatPct = 0;
  uint8_t opMode = OP_GUIDE_AUTO;
  int8_t handleJoyX = 0;
  int8_t handleJoyY = 0;
  uint8_t handleSpeed = 100;
  uint8_t handleFlags = 0;
  uint8_t handleMicRms = 0;
  uint32_t handleAgeMs = 999999;
  uint32_t handleAiSeq = 0;
  String handleIp = "0.0.0.0";

  bool dfpOk = false;
  uint8_t dfpFiles = 0;

  uint32_t moneySeq = 0;
  String moneyDenom = "none";
};

class WebController {
public:
  WebController(Quadruped &dog, PCA9685Driver &driver, MPU6050IMU &imu,
                DualUltrasonic &uss, AutoAvoid &autoAvoid);

  void begin(const char *apSsid = "RobotDog-ESP32",
             const char *apPass = "12345678",
             const char *staSsid = nullptr,
             const char *staPass = nullptr);
  void handleClient();
  void setTelemetry(const RobotTelemetry *telem) { _telem = telem; }
  void setVisionBridge(VisionBridge *vision) { _vision = vision; }
  void setSafetySystem(SafetySystem *safety) { _safety = safety; }
  void setEmailAlert(EmailAlert *email) { _email = email; }
  bool executeCommand(const String &c, String *errMsg = nullptr);

private:
  Quadruped &_dog;
  PCA9685Driver &_driver;
  MPU6050IMU &_imu;
  DualUltrasonic &_uss;
  AutoAvoid &_autoAvoid;
  const RobotTelemetry *_telem;
  VisionBridge *_vision;
  SafetySystem *_safety = nullptr;
  EmailAlert *_email = nullptr;
  WebServer _server;
  uint32_t _lastWebActivityMs;
  bool _watchdogArmed;
  String _lastCmd = "off";

  uint8_t _sortMissingAngle = 0;
  uint8_t _sortMisplacedAngle = 0;
  uint8_t _sortIdleAngle = 0;
  uint8_t _sortPushAngle = 90;
  uint32_t _sortReturnAt[2] = {0, 0};
  uint32_t _sortMissingCnt = 0;
  uint32_t _sortMisplacedCnt = 0;
  uint8_t _sortActiveMask = 0;

  void triggerSortServo(uint8_t idx, uint16_t holdMs = 800);
  void updateSortServos();
  void handleSort();

  void touchActivity();
  void handleRoot();
  void handleStatus();
  void handleCmd();
  void handleServo();
  void handleCal();
  void handleGait();
  void handleIk();
};
