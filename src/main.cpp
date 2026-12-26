#include <Arduino.h>
#include <Wire.h>
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#include "AutoAvoid.h"
#include "DualUltrasonic.h"
#include "EmailAlert.h"
#include "EspNowLink.h"
#include "EspNowProtocol.h"
#include "GpsModule.h"
#include "PCA9685Driver.h"
#include "MPU6050IMU.h"
#include "MicModule.h"
#include "Quadruped.h"
#include "RobotConfig.h"
#include "SafetySystem.h"
#include "VisionBridge.h"
#include "WebController.h"

PCA9685Driver pca9685(Wire);
MPU6050IMU imu;
DualUltrasonic uss;
Quadruped dog(pca9685);
AutoAvoid autoAvoid(dog, uss, imu);
WebController web(dog, pca9685, imu, uss, autoAvoid);

GpsModule gps;
MicModule mic;
VisionBridge vision;
SafetySystem safety;
EspNowLink espNow;
EmailAlert emailAlert;
RobotTelemetry telemetry;

static String serialLine;
static uint32_t g_txSeq = 0;
static uint8_t g_opMode = OP_GUIDE_AUTO;
static bool g_joystickDriving = false;
static uint32_t g_lastTelemMs = 0;

static int parseLegName(const String &name) {
  String s = name;
  s.toLowerCase();
  if (s == "fl" || s == "0") return LEG_FL;
  if (s == "fr" || s == "1") return LEG_FR;
  if (s == "rl" || s == "2") return LEG_RL;
  if (s == "rr" || s == "3") return LEG_RR;
  return -1;
}

static void printHelp() {
  Serial.println(F("\n=== ROBOT DOG ESP32 + PCA9685 COMMANDS ==="));
  Serial.println(F("  home                 : Dua 12 servo ve goc giua 90 + trim"));
  Serial.println(F("  stand                : Tu the dung"));
  Serial.println(F("  sit                  : Tu the ngoi"));
  Serial.println(F("  lie                  : Tu the nam"));
  Serial.println(F("  wave                 : Dua chan trai truoc ra truoc (tu the wave)"));
  Serial.println(F("  walk | back          : Di toi / Di lui (trot gait)"));
  Serial.println(F("  crawl                : Di cham 3 chan bam san (crawl gait)"));
  Serial.println(F("  left | right         : Re trai / Re phai (xoay cung tron)"));
  Serial.println(F("  sleft | sright       : Di ngang trai / phai (strafe)"));
  Serial.println(F("  stop                 : Dung lai va dung yen"));
  Serial.println(F("  off                  : Ngat PWM tat ca 12 servo"));
  Serial.println(F("  s <ch> <deg>         : Dieu khien truc tiep 1 servo (0..11, 0..180)"));
  Serial.println(F("  leg <fl|fr|rl|rr> <vai> <ngang> <goi> : Goc logic cua 1 chan"));
  Serial.println(F("  ik  <fl|fr|rl|rr> <x> <y> <z>         : Toa do ban chan (mm)"));
  Serial.println(F("  trim <ch> <offset>   : Chinh bu goc (-45..45)"));
  Serial.println(F("  standcal <ch> <deg>  : Dat goc ban dau dung 4 chan (0..180)"));
  Serial.println(F("  capture              : Lay cac goc hien tai lam goc ban dau"));
  Serial.println(F("  capsit|caplie|capwave: Luu goc hien tai lam tu the ngoi/nam/wave"));
  Serial.println(F("  dir  <ch> <1|-1>     : Dao chieu servo"));
  Serial.println(F("  link <L1> <L2>       : Chieu dai 2 doan chan (mm)"));
  Serial.println(F("  gait <h> <stride> <lift> <ms> : Chinh dang di"));
  Serial.println(F("  steer <-40..40>      : Bu lech thang (<0 keo trai, >0 keo phai)"));
  Serial.println(F("  save | resetcal      : Luu / Xoa hieu chuan vao Flash"));
  Serial.println(F("  scan                 : Quet bus I2C"));
  Serial.println(F("  imu | imucal         : Xem goc MPU6050 / Hieu chuan 0 do"));
  Serial.println(F("  balance <on|off>     : Bat / Tat tu can bang theo MPU6050"));
  Serial.println(F("  uss                  : Xem khoang cach 2 cam bien sieu am (cm)"));
  Serial.println(F("  auto <on|off>        : Bat / Tat che do tu tranh vat can (AUTO)"));
  Serial.println(F("  gps | mic | vis      : Xem du lieu GPS / Micro INMP441 / ESP32-CAM"));
  Serial.println(F("  safety | espnow      : Xem chong roi, pin, PIR / trang thai Tay cam"));
  Serial.println(F("  dfp <track>          : Thu phat file am thanh DFPlayer"));
  Serial.println(F("  mailtest             : Gui thu canh bao ve Gmail"));
  Serial.println(F("  info                 : Xem trang thai he thong"));
}

static void scanI2CBus() {
  Serial.println(F("[I2C] Scanning 7-bit addresses (0x01..0x7F)..."));
  int count = 0;
  for (uint8_t addr = 1; addr < 127; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  -> I2C ACK at 0x%02X\n", addr);
      count++;
    }
  }
  Serial.println(F("[I2C] Probing PCA9685 (7-bit 0x40..0x6F)..."));
  for (uint8_t addr = 0x40; addr <= 0x6F; ++addr) {
    if (addr == 0x68 || addr == 0x69) {
      continue;
    }
    if (PCA9685Driver::pingI2C(addr, Wire)) {
      Serial.printf("  -> PCA9685 ping OK at 0x%02X\n", addr);
      count++;
    }
  }
  if (count == 0) {
    Serial.printf("  (No I2C devices found on Wire - check SDA=%d, SCL=%d, GND, VCC)\n",
                  PIN_I2C_SDA, PIN_I2C_SCL);
  }
  Serial.printf("[I2C-IMU] Scanning Wire1 (SDA=%d, SCL=%d)...\n", PIN_IMU_SDA, PIN_IMU_SCL);
  int imuCount = 0;
  for (uint8_t addr = 1; addr < 127; ++addr) {
    Wire1.beginTransmission(addr);
    if (Wire1.endTransmission() == 0) {
      Serial.printf("  -> Wire1 I2C ACK at 0x%02X\n", addr);
      imuCount++;
    }
  }
  if (imuCount == 0) {
    Serial.printf("  (No I2C devices found on Wire1 - check SDA=%d, SCL=%d)\n",
                  PIN_IMU_SDA, PIN_IMU_SCL);
  }
}

static void printInfo() {
  Serial.println(F("\n--- SYSTEM INFO ---"));
  if (pca9685.isConnected()) {
    Serial.printf("PCA9685: Connected via I2C (addr 0x%02X, %u Hz)\n",
                  pca9685.getAddress(), pca9685.getFrequency());
  } else if (pca9685.hasCommError()) {
    Serial.printf("PCA9685: I2C COMM ERROR (addr 0x%02X, errs=%u)\n",
                  pca9685.getAddress(), pca9685.getCommErrors());
  } else {
    Serial.println(F("PCA9685: NOT DETECTED on I2C (run 'scan')"));
  }
  Serial.printf("Mode: %s | PWM: %s | Balance: %s | OpMode: %s | L1=%.1fmm L2=%.1fmm\n",
                dog.getModeName(), dog.isEnabled() ? "ON" : "OFF",
                dog.isBalanceEnabled() ? "ON" : "OFF",
                (g_opMode == OP_GUARD_STAY) ? "GUARD_STAY" : "GUIDE_AUTO",
                dog.getL1(), dog.getL2());
  if (imu.isConnected()) {
    Serial.printf("MPU6050: Connected on Wire1 at 0x%02X | Roll=%+.1f deg | Pitch=%+.1f deg\n",
                  imu.getAddress(), imu.getRoll(), imu.getPitch());
  } else {
    Serial.printf("MPU6050: NOT DETECTED on Wire1 (SDA=%d, SCL=%d)\n", PIN_IMU_SDA, PIN_IMU_SCL);
  }
  Serial.printf("USS (L:%d/%d R:%d/%d Rear:%d/%d): L=%.1f cm | R=%.1f cm | Rear=%.1f cm | AUTO=%s\n",
                PIN_USS_L_TRIG, PIN_USS_L_ECHO, PIN_USS_R_TRIG, PIN_USS_R_ECHO,
                PIN_USS_REAR_TRIG, PIN_USS_REAR_ECHO,
                uss.getLeftCm(), uss.getRightCm(), uss.getRearCm(), autoAvoid.getStateName());
  Serial.printf("GPS (RX=%d, TX=%d): rx=%s | fix=%s | sats=%u | lat=%.6f lon=%.6f | NMEA=%lu\n",
                PIN_GPS_RX, PIN_GPS_TX,
                gps.isReceiving() ? "YES" : "NO",
                gps.hasFix() ? "YES" : "NO",
                gps.getSatellites(), gps.getLat(), gps.getLon(),
                static_cast<unsigned long>(gps.getSentencesOk()));
#if ENABLE_MAIN_MIC
  Serial.printf("MIC INMP441 (SCK=%d, WS=%d, SD=%d): %s | RMS=%.1f | Voice=%s\n",
                PIN_MIC_SCK, PIN_MIC_WS, PIN_MIC_SD,
                mic.isInitialized() ? "OK" : "ERR",
                mic.getRmsLevel(), mic.isVoiceActive() ? "YES" : "NO");
#else
  Serial.println(F("MIC INMP441: NONE on Main (moved to Smart Handle ESP32)"));
#endif
  Serial.printf("CAM UART1 (RX=%d, TX=%d): %s | Hazard=%u Dir=%s Label=%s IP=%s\n",
                PIN_CAM_RX, PIN_CAM_TX,
                vision.isConnected() ? "ONLINE" : "OFFLINE",
                vision.getHazardLevel(), vision.getDirection().c_str(),
                vision.getLabel().c_str(), vision.getCamIp().c_str());
  Serial.printf("Safety: PCF8574=%s | Drop=%s | Radar(UART=%s,OUT=%d):%s(%ucm,st=%u) | VBAT=%.2fV (%u%%)\n",
                safety.isPcfDetected() ? "OK" : "NONE",
                safety.isDropDetected() ? "ALERT" : "SAFE",
                safety.isRadarUartOk() ? "OK" : "WAIT",
                digitalRead(PIN_RADAR_OUT),
                safety.isRadarHumanDetected() ? "HUMAN" : "IDLE",
                safety.getRadarDistCm(), safety.getRadarState(),
                safety.getBatteryVolts(), safety.getBatteryPct());
  Serial.printf("ESP-NOW Handle: Paired=%s | Alive=%s | Failsafe=%s\n",
                espNow.hasEverConnected() ? "YES" : "NO",
                espNow.isLinkAlive() ? "YES" : "NO",
                espNow.isFailsafeTriggered() ? "TRIGGERED" : "OK");
  Serial.printf("WiFi AP : RobotDog-ESP32 (pass: 12345678) -> http://192.168.4.1\n");
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("WiFi STA: %s -> http://%s (or http://robotdog.local)\n",
                  WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
  } else {
    Serial.println(F("WiFi STA: Not connected"));
  }
}

static void handleSerialCommand(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }

  String tokens[8];
  int nTok = 0;
  int start = 0;
  while (start < static_cast<int>(line.length()) && nTok < 8) {
    int sp = line.indexOf(' ', start);
    if (sp < 0) {
      tokens[nTok++] = line.substring(start);
      break;
    }
    if (sp > start) {
      tokens[nTok++] = line.substring(start, sp);
    }
    start = sp + 1;
  }
  if (nTok == 0) {
    return;
  }

  String cmd = tokens[0];
  cmd.toLowerCase();

  if (cmd == "help" || cmd == "?") {
    printHelp();
  } else if (cmd == "info") {
    printInfo();
  } else if (cmd == "scan") {
    scanI2CBus();
  } else if (cmd == "gps") {
    Serial.printf("[GPS] rx=%s | fix=%s | sats=%u | lat=%.6f | lon=%.6f | sentences=%lu\n",
                  gps.isReceiving() ? "YES" : "NO",
                  gps.hasFix() ? "YES" : "NO",
                  gps.getSatellites(), gps.getLat(), gps.getLon(),
                  static_cast<unsigned long>(gps.getSentencesOk()));
  } else if (cmd == "mic") {
#if ENABLE_MAIN_MIC
    Serial.printf("[MIC] init=%s | RMS=%.1f | Peak=%.1f | Voice=%s\n",
                  mic.isInitialized() ? "OK" : "ERR",
                  mic.getRmsLevel(), mic.getPeakLevel(),
                  mic.isVoiceActive() ? "YES" : "NO");
#else
    Serial.println(F("[MIC] Disabled on Main ESP32 (INMP441 is wired to Smart Handle)"));
#endif
  } else if (cmd == "vis") {
    Serial.printf("[CAM] connected=%s | hazard=%u | dir=%s | action=%s | label=%s | ip=%s\n",
                  vision.isConnected() ? "YES" : "NO",
                  vision.getHazardLevel(), vision.getDirection().c_str(),
                  vision.getAction().c_str(), vision.getLabel().c_str(),
                  vision.getCamIp().c_str());
  } else if (cmd == "viscmd" && nTok >= 2) {
    String arg = line.substring(7);
    arg.trim();
    vision.sendCommand(arg.c_str());
    Serial.printf("[CAM] Sent UART1 cmd: %s\n", arg.c_str());
  } else if (cmd == "safety") {
    Serial.printf("[SAFETY] PCF8574=%s | drop=%s | radar(23)=%s | pir(39)=%s | VBAT=%.2fV (%u%%)\n",
                  safety.isPcfDetected() ? "YES" : "NO",
                  safety.isDropDetected() ? "ALERT" : "SAFE",
                  safety.isRadarHumanDetected() ? "HUMAN" : "IDLE",
                  safety.isPirTriggered() ? "TRIG" : "IDLE",
                  safety.getBatteryVolts(), safety.getBatteryPct());
  } else if (cmd == "radar") {
    Serial.printf("[RADAR] UART18=%s | State=%u | Dist=%u cm | OUT(23)=%d | Human=%s\n",
                  safety.isRadarUartOk() ? "OK" : "WAIT",
                  safety.getRadarState(), safety.getRadarDistCm(),
                  digitalRead(PIN_RADAR_OUT),
                  safety.isRadarHumanDetected() ? "YES" : "NO");
  } else if (cmd == "espnow") {
    Serial.printf("[ESPNOW] paired=%s | alive=%s | failsafe=%s | age=%lums | HBat=%u%%\n",
                  espNow.hasEverConnected() ? "YES" : "NO",
                  espNow.isLinkAlive() ? "YES" : "NO",
                  espNow.isFailsafeTriggered() ? "YES" : "NO",
                  static_cast<unsigned long>(espNow.getLastRxAgeMs()),
                  espNow.getLastCommand().handleBatPct);
  } else if (cmd == "dfp" && nTok >= 2) {
    uint16_t tr = static_cast<uint16_t>(tokens[1].toInt());
    uint8_t dfpCmd = (nTok >= 3 && tokens[2].toInt() == 3) ? 0x03 : 0x12;
    safety.playVoiceTrack(tr, 0, dfpCmd);
    Serial.printf("[DFP] Play single track %u (cmd=0x%02X, auto-stop armed)\n", tr, dfpCmd);
  } else if (cmd == "dfpprobe") {
    uint8_t rx[20] = {0};
    int n1 = safety.queryDfp(0x42, 0, 0, rx, sizeof(rx), 0x00, 250);
    Serial.printf("[DFP-PROBE 0x42 Status] RX(%d):", n1);
    for (int i = 0; i < n1; ++i) Serial.printf(" %02X", rx[i]);
    Serial.println();
    int n2 = safety.queryDfp(0x48, 0, 0, rx, sizeof(rx), 0x00, 250);
    Serial.printf("[DFP-PROBE 0x48 TF Files] RX(%d):", n2);
    for (int i = 0; i < n2; ++i) Serial.printf(" %02X", rx[i]);
    Serial.println();
  } else if (cmd == "home") {
    dog.moveToHome();
    Serial.println(F("-> HOME (90 deg + trim)"));
  } else if (cmd == "stand") {
    dog.moveToStand();
    Serial.println(F("-> STAND"));
  } else if (cmd == "sit") {
    dog.moveToSit();
    Serial.println(F("-> SIT"));
  } else if (cmd == "lie") {
    dog.moveToLie();
    Serial.println(F("-> LIE"));
  } else if (cmd == "wave") {
    Serial.println(F("-> WAVE"));
    dog.waveHello();
  } else if (cmd == "walk" || cmd == "fwd") {
    dog.setMode(RobotMode::WALK_FWD);
    Serial.println(F("-> WALK_FWD"));
  } else if (cmd == "crawl") {
    dog.setMode(RobotMode::CRAWL_FWD);
    Serial.println(F("-> CRAWL_FWD (3-leg static stable)"));
  } else if (cmd == "back") {
    dog.setMode(RobotMode::WALK_BACK);
    Serial.println(F("-> WALK_BACK"));
  } else if (cmd == "left") {
    dog.setMode(RobotMode::TURN_LEFT);
    Serial.println(F("-> TURN_LEFT"));
  } else if (cmd == "right") {
    dog.setMode(RobotMode::TURN_RIGHT);
    Serial.println(F("-> TURN_RIGHT"));
  } else if (cmd == "sleft") {
    dog.setMode(RobotMode::STRAFE_LEFT);
    Serial.println(F("-> STRAFE_LEFT"));
  } else if (cmd == "sright") {
    dog.setMode(RobotMode::STRAFE_RIGHT);
    Serial.println(F("-> STRAFE_RIGHT"));
  } else if (cmd == "stop") {
    autoAvoid.setEnabled(false);
    dog.setMode(RobotMode::POSE);
    Serial.println(F("-> STOP (STAND)"));
  } else if (cmd == "off") {
    autoAvoid.setEnabled(false);
    dog.disableAllServos();
    Serial.println(F("-> PWM OFF"));
  } else if (cmd == "s" && nTok >= 3) {
    int ch = tokens[1].toInt();
    int ang = tokens[2].toInt();
    if (ch < 0 || ch >= NUM_SERVOS || ang < 0 || ang > 180) {
      Serial.println(F("Invalid channel (0..11) or angle (0..180)"));
    } else if (dog.setRawServo(static_cast<uint8_t>(ch), static_cast<uint8_t>(ang))) {
      Serial.printf("-> CH %d = %d deg\n", ch, ang);
    } else {
      Serial.println(F("PCA9685 write failed"));
    }
  } else if (cmd == "leg" && nTok >= 5) {
    int leg = parseLegName(tokens[1]);
    if (leg < 0) {
      Serial.println(F("Invalid leg (use fl, fr, rl, rr)"));
    } else {
      LegAngles a{tokens[2].toFloat(), tokens[3].toFloat(), tokens[4].toFloat()};
      dog.setLegAngles(static_cast<LegIndex>(leg), a);
    }
  } else if (cmd == "ik" && nTok >= 5) {
    int leg = parseLegName(tokens[1]);
    if (leg < 0) {
      Serial.println(F("Invalid leg (use fl, fr, rl, rr)"));
    } else {
      FootTarget f{tokens[2].toFloat(), tokens[3].toFloat(), tokens[4].toFloat()};
      dog.setManualLegFoot(static_cast<LegIndex>(leg), f);
    }
  } else if (cmd == "trim" && nTok >= 3) {
    int ch = tokens[1].toInt();
    int t = tokens[2].toInt();
    if (ch >= 0 && ch < NUM_SERVOS) {
      dog.setServoTrim(static_cast<uint8_t>(ch), static_cast<int8_t>(constrain(t, -45, 45)));
    }
  } else if (cmd == "standcal" && nTok >= 3) {
    int ch = tokens[1].toInt();
    int deg = constrain(tokens[2].toInt(), 0, 180);
    if (ch >= 0 && ch < NUM_SERVOS) {
      dog.setServoStandAngle(static_cast<uint8_t>(ch), static_cast<uint8_t>(deg), true);
    }
  } else if (cmd == "capture") {
    dog.captureCurrentAsStand();
  } else if (cmd == "capsit") {
    dog.captureCurrentAsSit();
    dog.saveCalibration();
  } else if (cmd == "caplie") {
    dog.captureCurrentAsLie();
    dog.saveCalibration();
  } else if (cmd == "capwave") {
    dog.captureCurrentAsWave();
    dog.saveCalibration();
  } else if (cmd == "dir" && nTok >= 3) {
    int ch = tokens[1].toInt();
    int d = tokens[2].toInt();
    if (ch >= 0 && ch < NUM_SERVOS) {
      dog.setServoDirection(static_cast<uint8_t>(ch), static_cast<int8_t>(d));
    }
  } else if (cmd == "link" && nTok >= 3) {
    dog.setLinkLengths(tokens[1].toFloat(), tokens[2].toFloat());
  } else if (cmd == "gait" && nTok >= 5) {
    dog.setGaitParams(tokens[1].toFloat(), tokens[2].toFloat(),
                      tokens[3].toFloat(), static_cast<uint16_t>(tokens[4].toInt()));
  } else if (cmd == "steer" && nTok >= 2) {
    dog.setSteerTrim(static_cast<int8_t>(tokens[1].toInt()));
    dog.saveCalibration();
  } else if (cmd == "imu") {
    if (imu.isConnected()) {
      Serial.printf("MPU6050 (0x%02X): Roll=%+.2f deg | Pitch=%+.2f deg\n",
                    imu.getAddress(), imu.getRoll(), imu.getPitch());
    } else {
      Serial.println(F("MPU6050 not detected"));
    }
  } else if (cmd == "imucal") {
    Serial.println(imu.calibrate(80) ? F("-> IMU calibrated") : F("-> IMU cal failed"));
  } else if (cmd == "balance") {
    bool en = (nTok >= 2) ? (tokens[1] == "on" || tokens[1] == "1") : !dog.isBalanceEnabled();
    dog.setBalanceEnabled(en);
    Serial.printf("-> Self-balance = %s\n", en ? "ON" : "OFF");
  } else if (cmd == "uss") {
    Serial.printf("USS: Left=%.1f cm | Right=%.1f cm | Rear=%.1f cm | AUTO=%s\n",
                  uss.getLeftCm(), uss.getRightCm(), uss.getRearCm(), autoAvoid.getStateName());
  } else if (cmd == "auto") {
    bool en = (nTok >= 2) ? (tokens[1] == "on" || tokens[1] == "1") : !autoAvoid.isEnabled();
    if (en) {
      g_opMode = OP_GUIDE_AUTO;
      g_joystickDriving = false;
    }
    autoAvoid.setEnabled(en);
    if (!en) dog.setMode(RobotMode::POSE);
    Serial.printf("-> Mode = %s\n", en ? "AUTO (Tu dong)" : "MANUAL (Thu cong)");
  } else if (cmd == "mode" && nTok >= 2) {
    if (tokens[1] == "auto") {
      g_opMode = OP_GUIDE_AUTO;
      g_joystickDriving = false;
      autoAvoid.setEnabled(true);
      Serial.println(F("-> Mode = AUTO (Tu dong dan duong)"));
    } else if (tokens[1] == "manual") {
      g_opMode = OP_GUIDE_AUTO;
      g_joystickDriving = false;
      autoAvoid.setEnabled(false);
      dog.setMode(RobotMode::POSE);
      Serial.println(F("-> Mode = MANUAL (Thu cong)"));
    } else if (tokens[1] == "guard") {
      g_opMode = OP_GUARD_STAY;
      g_joystickDriving = false;
      autoAvoid.setEnabled(false);
      dog.setMode(RobotMode::POSE);
      Serial.println(F("-> Mode = GUARD_STAY (Dung gac)"));
    }
  } else if (cmd == "save") {
    dog.saveCalibration();
    Serial.println(F("-> Calibration saved to Flash (NVS)"));
  } else if (cmd == "mailtest") {
    emailAlert.triggerStatusEmail("TEST", "Kiem tra ket noi Gmail Robot Dog",
                                  uss.getLeftCm(), uss.getRightCm(), safety.getRadarDistCm(),
                                  safety.getBatteryPct(), safety.getBatteryVolts(),
                                  gps.hasFix(), gps.getLat(), gps.getLon(), gps.getSatellites(), gps.getSentencesOk(),
                                  espNow.isLinkAlive(), vision.getCamIp(), 0);
    Serial.printf("[EMAIL] Queued test email -> %s\n", emailAlert.getRecipients());
  } else if (cmd == "resetcal") {
    dog.resetCalibration();
    Serial.println(F("-> Calibration reset to defaults"));
  } else {
    Serial.println(F("Unknown command. Type 'help'."));
  }
}

static void handleSmartHandleCommand(const HandleToRobotPacket &cmd) {
  if (cmd.handleIp[0] != 0) {
    telemetry.handleIp = String(cmd.handleIp[0]) + "." + String(cmd.handleIp[1]) + "." +
                         String(cmd.handleIp[2]) + "." + String(cmd.handleIp[3]);
  }
  static uint8_t prevHandleOpMode = OP_GUIDE_AUTO;
  if (cmd.opMode != prevHandleOpMode) {
    g_opMode = cmd.opMode;
    prevHandleOpMode = cmd.opMode;
    if (g_opMode == OP_GUARD_STAY) {
      // Stop walking once when entering GUARD_STAY, without locking out future manual/auto commands
      autoAvoid.setEnabled(false);
      g_joystickDriving = false;
      if (dog.isWalkingMode()) {
        dog.setMode(RobotMode::POSE);
      }
      Serial.println(F("[HANDLE] Entered GUARD_STAY (Radar watch) — move joystick or Web to resume"));
    } else {
      Serial.println(F("[HANDLE] Switched to GUIDE_AUTO"));
    }
  }

  // Emergency SOS from Handle trigger
  static bool prevSos = false;
  bool curSos = (cmd.flags & HFLAG_SOS) != 0;
  if (curSos) {
    autoAvoid.setEnabled(false);
    g_joystickDriving = false;
    dog.setMode(RobotMode::POSE);
    safety.playVoiceTrack(4); // SOS alert track
    if (!prevSos) {
      emailAlert.triggerStatusEmail("SOS", "BAO DONG KHAN CAP SOS TU TAY CAM!",
                                    uss.getLeftCm(), uss.getRightCm(), safety.getRadarDistCm(),
                                    safety.getBatteryPct(), safety.getBatteryVolts(),
                                    gps.hasFix(), gps.getLat(), gps.getLon(), gps.getSatellites(), gps.getSentencesOk(),
                                    espNow.isLinkAlive(), vision.getCamIp(), 15000);
    }
    prevSos = true;
    return;
  }
  prevSos = false;

  // If user starts walking/AUTO from Web or moves Joystick, automatically leave GUARD_STAY
  if (g_opMode == OP_GUARD_STAY) {
    bool joyMoved = (abs(cmd.joyY) > 30 || abs(cmd.joyX) > 35);
    bool confirmClick = (cmd.flags & HFLAG_CONFIRM) != 0;
    if (joyMoved || confirmClick || autoAvoid.isEnabled() || dog.isWalkingMode()) {
      g_opMode = OP_GUIDE_AUTO;
      Serial.println(F("[OP] Manual/Auto override -> exited GUARD_STAY"));
    } else {
      return;
    }
  }

  // Speed scale from Joystick / Potentiometer (40%..150%) -> cycleMs (450..1400ms)
  uint8_t sp = constrain(cmd.speedScale, 40, 150);
  uint16_t targetCycle = static_cast<uint16_t>(constrain((80000UL / sp), 450UL, 1400UL));
  dog.setGaitParams(dog.getStandHeight(), dog.getStride(), dog.getStepHeight(), targetCycle);

  // Confirm click (Joystick SW) toggles AUTO vs MANUAL cleanly
  static bool prevConfirm = false;
  bool curConfirm = (cmd.flags & HFLAG_CONFIRM) != 0;
  if (curConfirm && !prevConfirm) {
    bool nextAuto = !autoAvoid.isEnabled();
    autoAvoid.setEnabled(nextAuto);
    if (!nextAuto) {
      dog.setMode(RobotMode::POSE);
    }
    Serial.printf("[HANDLE SW] Mode -> %s\n", nextAuto ? "AUTO" : "MANUAL");
  }
  prevConfirm = curConfirm;

  // Smart Handle Btn A (D13) -> Spoken confirmation (Track 6) + Serial ACK
  static bool prevAiAsk = false;
  static uint32_t lastAiEdgeMs = 0;
  bool curAiAsk = (cmd.flags & HFLAG_AI_ASK) != 0;
  if (curAiAsk && !prevAiAsk && (millis() - lastAiEdgeMs > 150)) {
    lastAiEdgeMs = millis();
    telemetry.handleAiSeq++;
    safety.playVoiceTrack(6, 1500);
    Serial.printf("[HANDLE BTN A (D13)] Pressed -> aiSeq=%lu Track 6\n",
                  static_cast<unsigned long>(telemetry.handleAiSeq));
  }
  prevAiAsk = curAiAsk;

  // Smart Handle Btn C (Trắng 16) -> Trigger on-chip Money / OCR scan on ESP32-CAM over UART1 + Wi-Fi UDP
  static bool prevOcr = false;
  static uint32_t lastOcrMs = 0;
  bool curOcr = (cmd.flags & HFLAG_OCR_REQ) != 0;
  if (curOcr && !prevOcr && (millis() - lastOcrMs > 250)) {
    lastOcrMs = millis();
    if (!vision.isConnected()) {
      telemetry.moneySeq++;
      telemetry.moneyDenom = "none";
      safety.playVoiceTrack(20, 1200);
      Serial.println(F("[HANDLE BTN C] CAM offline -> Track 20 (Chua xac dinh menh gia)"));
    } else {
      vision.sendCommand("MONEY:SCAN");
      Serial.println(F("[HANDLE BTN C] Sent MONEY:SCAN to ESP32-CAM"));
    }
  }
  prevOcr = curOcr;

  // Smart Handle Btn D (Xanh lá 17) -> Enable 12 servos & Stand ready + status ACK
  static bool prevStatReq = false;
  static uint32_t lastStatMs = 0;
  bool curStatReq = (cmd.flags & HFLAG_STAT_REQ) != 0;
  if (curStatReq && !prevStatReq && (millis() - lastStatMs > 250)) {
    lastStatMs = millis();
    autoAvoid.setEnabled(false);
    g_joystickDriving = false;
    dog.moveToStand();
    Serial.println(F("[HANDLE BTN D] Stand + Enable 12 Servos"));
  }
  prevStatReq = curStatReq;

  // Smart Handle Online Voice AI Command over ESP-NOW
  static uint8_t prevVoiceSeq = 0;
  static bool voiceSeqInit = false;
  if (!voiceSeqInit) {
    voiceSeqInit = true;
    prevVoiceSeq = cmd.voiceSeq;
  } else if (cmd.voiceSeq != prevVoiceSeq) {
    prevVoiceSeq = cmd.voiceSeq;
    static const char *const kVoiceCmdMap[] = {
        nullptr,       "walk",      "crawl",     "back",      "left",
        "right",       "sleft",     "sright",    "stand",     "sit",
        "lie",         "wave",      "stop",      "off",       "home",
        "mode_auto",   "mode_manual", "sort_missing", "sort_misplaced", "sort_reset", "money"};
    if (cmd.voiceCmd == VCMD_MONEY) {
      if (vision.isConnected()) vision.sendCommand("MONEY:SCAN");
      Serial.println(F("[HANDLE VOICE] -> MONEY:SCAN"));
    } else if (cmd.voiceCmd > VCMD_NONE &&
               cmd.voiceCmd < (sizeof(kVoiceCmdMap) / sizeof(kVoiceCmdMap[0])) &&
               kVoiceCmdMap[cmd.voiceCmd]) {
      g_joystickDriving = false;
      web.executeCommand(kVoiceCmdMap[cmd.voiceCmd]);
      Serial.printf("[HANDLE VOICE] Executed '%s' (seq=%u)\n",
                    kVoiceCmdMap[cmd.voiceCmd], static_cast<unsigned>(cmd.voiceSeq));
    }
  }

  // Analog Joystick override -> automatically wake 12 servos (PCA9685 PWM ON + Stand) before walking
  auto ensureServosActive = [&]() {
    if (!dog.isEnabled()) {
      dog.moveToStand();
    }
  };
  if (cmd.joyY > 30) {
    autoAvoid.setEnabled(false);
    ensureServosActive();
    g_joystickDriving = true;
    dog.setMode(RobotMode::WALK_FWD);
  } else if (cmd.joyY < -30) {
    autoAvoid.setEnabled(false);
    ensureServosActive();
    g_joystickDriving = true;
    dog.setMode(RobotMode::WALK_BACK);
  } else if (cmd.joyX < -35) {
    autoAvoid.setEnabled(false);
    ensureServosActive();
    g_joystickDriving = true;
    dog.setMode(RobotMode::TURN_LEFT);
  } else if (cmd.joyX > 35) {
    autoAvoid.setEnabled(false);
    ensureServosActive();
    g_joystickDriving = true;
    dog.setMode(RobotMode::TURN_RIGHT);
  } else if (g_joystickDriving) {
    g_joystickDriving = false;
    dog.setMode(RobotMode::POSE);
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Prevent false USB-only brownout when radar+WiFi active
  Serial.begin(115200);

  bool pcaOk = pca9685.beginAutoI2C(PIN_I2C_SDA, PIN_I2C_SCL, 50);
  dog.begin();

  delay(200);
  Serial.println(F("\nBooting Robot Dog ESP32 + PCA9685..."));
  if (pcaOk) {
    Serial.printf("[OK] PCA9685 I2C at 0x%02X (SDA=%d, SCL=%d)\n",
                  pca9685.getAddress(), PIN_I2C_SDA, PIN_I2C_SCL);
  } else {
    Serial.printf("[WARN] PCA9685 not detected on I2C (SDA=%d, SCL=%d)\n",
                  PIN_I2C_SDA, PIN_I2C_SCL);
  }

  Wire1.begin(PIN_IMU_SDA, PIN_IMU_SCL, 100000);
  Wire1.setTimeOut(50);
  if (imu.begin(Wire1)) {
    Serial.printf("[OK] MPU6050 on Wire1 0x%02X (SDA=%d, SCL=%d)\n",
                  imu.getAddress(), PIN_IMU_SDA, PIN_IMU_SCL);
  } else {
    Serial.println(F("[WARN] MPU6050 not detected"));
  }

  uss.begin(PIN_USS_L_TRIG, PIN_USS_L_ECHO, PIN_USS_R_TRIG, PIN_USS_R_ECHO,
            PIN_USS_REAR_TRIG, PIN_USS_REAR_ECHO);
  gps.begin(Serial2, PIN_GPS_RX, PIN_GPS_TX, GPS_BAUD);
  Serial.printf("[OK] GPS NEO-6M UART2 initialized (RX=%d, TX=%d, %lu bps)\n",
                PIN_GPS_RX, PIN_GPS_TX, static_cast<unsigned long>(GPS_BAUD));

#if ENABLE_MAIN_MIC
  if (mic.begin(PIN_MIC_SCK, PIN_MIC_WS, PIN_MIC_SD, 16000)) {
    Serial.printf("[OK] INMP441 I2S0 Mic initialized (SCK=%d, WS=%d, SD=%d)\n",
                  PIN_MIC_SCK, PIN_MIC_WS, PIN_MIC_SD);
  } else {
    Serial.println(F("[WARN] INMP441 Mic init failed"));
  }
#else
  Serial.println(F("[INFO] INMP441 Mic disabled on Main (placed on Smart Handle)"));
#endif

  pinMode(PIN_RADAR_TX, INPUT);
  pinMode(PIN_RADAR_RX, INPUT);
  vision.begin(Serial1, PIN_CAM_RX, PIN_CAM_TX, CAM_UART_BAUD);
  safety.begin(Wire, PCF8574_ADDR, PIN_PIR_REAR, PIN_VBAT_ADC, PIN_DFPLAYER_TX, PIN_DFPLAYER_RX, PIN_RADAR_OUT);

  web.setTelemetry(&telemetry);
  web.setVisionBridge(&vision);
  web.setSafetySystem(&safety);
  emailAlert.begin();
  web.setEmailAlert(&emailAlert);
  web.begin("RobotDog-ESP32", "12345678", STA_WIFI_SSID, STA_WIFI_PASS);
  vision.beginUdp(4211, 4212);

  if (espNow.begin()) {
    Serial.printf("[OK] ESP-NOW initialized (WiFi ch=%d)\n", static_cast<int>(WiFi.channel()));
  } else {
    Serial.println(F("[WARN] ESP-NOW init failed"));
  }

  // Always start in MANUAL mode (stand, IMU self-balance OFF, AutoAvoid OFF)
  autoAvoid.setEnabled(false);
  g_opMode = OP_GUIDE_AUTO;
  if (pcaOk) {
    dog.moveToStand();
    dog.setBalanceEnabled(false);
    Serial.println(F("[MANUAL] Robot Dog ready in MANUAL mode (Balance OFF)"));
  }

  printInfo();
  printHelp();
}

void loop() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        handleSerialCommand(serialLine);
        serialLine = "";
      }
    } else if (serialLine.length() < 120) {
      serialLine += c;
    }
  }

  if (imu.update()) {
    dog.setImuAngles(imu.getRoll(), imu.getPitch());
  } else if (dog.isBalanceEnabled() && !imu.isDataFresh(200)) {
    dog.onImuStale();
  }

  uss.update();

  // Non-blocking Serial2 time-mux: 520ms GPS (16/17 @ 9600) <-> 150ms Radar 24GHz (18/19 @ 256000)
  static bool s_radarMux = false;
  static uint32_t s_muxSwitchMs = 0;
  uint32_t muxNow = millis();
  if (!s_radarMux && (muxNow - s_muxSwitchMs >= 520)) {
    s_radarMux = true;
    s_muxSwitchMs = muxNow;
    Serial2.end();
    Serial2.begin(256000, SERIAL_8N1, PIN_RADAR_TX, PIN_RADAR_RX);
  } else if (s_radarMux && (muxNow - s_muxSwitchMs >= 150)) {
    s_radarMux = false;
    s_muxSwitchMs = muxNow;
    Serial2.end();
    gps.begin(Serial2, PIN_GPS_RX, PIN_GPS_TX, GPS_BAUD);
  }
  if (s_radarMux) {
    safety.pollRadarUart(Serial2);
  } else {
    gps.update();
  }
#if ENABLE_MAIN_MIC
  mic.update();
#endif
  vision.update();
  safety.update();

  String moneyDenom;
  if (vision.consumeMoneyDenom(moneyDenom)) {
    telemetry.moneySeq++;
    telemetry.moneyDenom = moneyDenom;
    uint16_t mTrack = 0;
    if (moneyDenom == "1000") mTrack = 11;
    else if (moneyDenom == "2000") mTrack = 12;
    else if (moneyDenom == "5000") mTrack = 13;
    else if (moneyDenom == "10000") mTrack = 14;
    else if (moneyDenom == "20000") mTrack = 15;
    else if (moneyDenom == "50000") mTrack = 16;
    else if (moneyDenom == "100000") mTrack = 17;
    else if (moneyDenom == "200000") mTrack = 18;
    else if (moneyDenom == "500000") mTrack = 19;
    else if (moneyDenom == "none") mTrack = 20;
    if (mTrack > 0) {
      safety.playVoiceTrack(mTrack, 1200);
      Serial.printf("[MONEY->DFP] Denom=%s -> Track %u\n", moneyDenom.c_str(), mTrack);
    }
  }

  // Guard mode: 24GHz Radar human detection triggers voice alert with off-debounce & 12s cooldown
  static bool radarLatched = false;
  static uint32_t radarLastSeenMs = 0;
  bool radarNow = safety.isRadarHumanDetected();
  if (radarNow) radarLastSeenMs = millis();
  else if (millis() - radarLastSeenMs > 2500) radarLatched = false;

  if (g_opMode == OP_GUARD_STAY && radarNow && !radarLatched) {
    radarLatched = true;
    safety.playVoiceTrack(1, 12000); // 0001.mp3: Canh bao phat hien vat can/nguoi phia truoc
    Serial.println(F("[RADAR] Human detected in GUARD_STAY -> voice alert (Track 1)"));
  }

  // Highest priority: Drop-off emergency stop (IR / U-slot)
  if (safety.isDropDetected() && dog.isWalkingMode()) {
    autoAvoid.setEnabled(false);
    g_joystickDriving = false;
    dog.setMode(RobotMode::POSE);
    safety.playVoiceTrack(2, 6000);
    emailAlert.triggerStatusEmail("DROP", "CANH BAO HUT CHAN / MEP BAC!",
                                  uss.getLeftCm(), uss.getRightCm(), safety.getRadarDistCm(),
                                  safety.getBatteryPct(), safety.getBatteryVolts(),
                                  gps.hasFix(), gps.getLat(), gps.getLon(), gps.getSatellites(), gps.getSentencesOk(),
                                  espNow.isLinkAlive(), vision.getCamIp(), 60000);
    Serial.println(F("[SAFETY] DROP DETECTED -> EMERGENCY STOP!"));
  }

  // Fuse Camera + 24GHz Radar + Front/Rear Ultrasonic into non-spamming obstacle audio when moving
  float minUssCm = min(uss.getLeftCm(), uss.getRightCm());
  bool ussWarn = (minUssCm < 35.0f);
  bool rearUssWarn = (dog.getMode() == RobotMode::WALK_BACK) && (uss.getRearCm() < 25.0f);
  bool camWarn = vision.isConnected() && (vision.getHazardLevel() >= 2);
  int8_t camDirHint = 0;
  if (vision.getDirCode() == 1) camDirHint = -1;
  else if (vision.getDirCode() == 3) camDirHint = 1;
  bool radarBlock = radarNow && safety.isRadarUartOk() &&
                    (safety.getRadarDistCm() > 0 && safety.getRadarDistCm() <= 55);
  autoAvoid.setExternalObstacle(camWarn || radarBlock, camDirHint);

  static bool obsLatched = false;
  static uint32_t obsClearSinceMs = 0;
  static uint32_t lastObsAudioMs = 0;
  bool anyObstacle = dog.isWalkingMode() && (radarBlock || ussWarn || rearUssWarn || camWarn);
  if (anyObstacle) {
    obsClearSinceMs = 0;
    if (!obsLatched || (millis() - lastObsAudioMs >= 10000)) {
      obsLatched = true;
      lastObsAudioMs = millis();
      uint16_t tr = 1; // 0001.mp3: Canh bao vat can phia truoc (KHONG dung Track 3 'ban dang di xa robot')
      safety.playVoiceTrack(tr, 10000);
      Serial.printf("[ALERT] Vat can/Nguoi phia truoc (L=%.1f R=%.1f Radar=%ucm CAM=H%u) -> Track %u\n",
                    uss.getLeftCm(), uss.getRightCm(), safety.getRadarDistCm(), vision.getHazardLevel(), tr);
    }
  } else {
    if (obsClearSinceMs == 0) obsClearSinceMs = millis();
    if (millis() - obsClearSinceMs > 1500) {
      obsLatched = false;
    }
  }

  // Process incoming Handle commands
  if (espNow.hasNewCommand()) {
    handleSmartHandleCommand(espNow.consumeCommand());
  }

  // Failsafe > 2.5s after Handle paired
  if (espNow.isFailsafeTriggered() && dog.isWalkingMode()) {
    autoAvoid.setEnabled(false);
    g_joystickDriving = false;
    dog.setMode(RobotMode::POSE);
    safety.playVoiceTrack(5, 8000);
    emailAlert.triggerStatusEmail("FAILSAFE", "MAT KET NOI TAY CAM > 2.5s!",
                                  uss.getLeftCm(), uss.getRightCm(), safety.getRadarDistCm(),
                                  safety.getBatteryPct(), safety.getBatteryVolts(),
                                  gps.hasFix(), gps.getLat(), gps.getLon(), gps.getSatellites(), gps.getSentencesOk(),
                                  false, vision.getCamIp(), 60000);
    Serial.println(F("[FAILSAFE] Handle link lost >2.5s -> LOCK LEGS!"));
  }

  autoAvoid.update();
  dog.update();
  web.handleClient();

  // Build ESP-NOW Telemetry packet & Web snapshot
  RobotToHandlePacket tx{};
  tx.magic = ESPNOW_MAGIC;
  tx.seq = ++g_txSeq;
  tx.ussCm[0] = static_cast<uint16_t>(constrain(uss.getLeftCm(), 0.0f, 999.0f));
  tx.ussCm[1] = static_cast<uint16_t>(constrain(uss.getRightCm(), 0.0f, 999.0f));
  tx.ussCm[2] = static_cast<uint16_t>(constrain(uss.getRearCm(), 0.0f, 999.0f));
  tx.ussCm[3] = 999;
  tx.rollX10 = static_cast<int16_t>(imu.getRoll() * 10.0f);
  tx.pitchX10 = static_cast<int16_t>(imu.getPitch() * 10.0f);
  tx.gpsLatE7 = static_cast<int32_t>(gps.getLat() * 1e7);
  tx.gpsLonE7 = static_cast<int32_t>(gps.getLon() * 1e7);
  tx.gpsSats = gps.getSatellites();
  tx.robotBatPct = safety.getBatteryPct();
  tx.opMode = g_opMode;
  tx.visHazard = vision.isConnected() ? vision.getHazardLevel() : 0;
  tx.visDir = vision.isConnected() ? vision.getDirCode() : 0;

  uint8_t rFlags = RFLAG_NONE;
  if (safety.isDropDetected()) rFlags |= RFLAG_DROP;
  if (g_opMode == OP_GUARD_STAY && (safety.isRadarHumanDetected() || safety.isPirTriggered())) rFlags |= RFLAG_PIR;
  if (gps.hasFix()) rFlags |= RFLAG_GPS_FIX;
  if (vision.isConnected()) rFlags |= RFLAG_CAM_OK;
  if (espNow.isFailsafeTriggered()) rFlags |= RFLAG_FAILSAFE;
  if (dog.isWalkingMode()) rFlags |= RFLAG_WALKING;
  tx.flags = rFlags;

  espNow.update(tx);

  if (millis() - g_lastTelemMs >= 200) {
    g_lastTelemMs = millis();
    telemetry.gpsRx = gps.isReceiving();
    telemetry.gpsFix = gps.hasFix();
    telemetry.gpsLat = gps.getLat();
    telemetry.gpsLon = gps.getLon();
    telemetry.gpsSats = gps.getSatellites();
    telemetry.gpsSentences = gps.getSentencesOk();
#if ENABLE_MAIN_MIC
    telemetry.micOk = mic.isInitialized();
    telemetry.micRms = mic.getRmsLevel();
    telemetry.micPeak = mic.getPeakLevel();
    telemetry.micVoice = mic.isVoiceActive();
#else
    telemetry.micOk = false;
    telemetry.micRms = 0.0f;
    telemetry.micPeak = 0.0f;
    telemetry.micVoice = false;
#endif
    telemetry.camConnected = vision.isConnected();
    telemetry.visHazard = vision.getHazardLevel();
    telemetry.visDir = vision.getDirection();
    telemetry.visAction = vision.getAction();
    telemetry.visLabel = vision.getLabel();
    telemetry.camIp = vision.getCamIp();
    telemetry.pcfOk = safety.isPcfDetected();
    telemetry.dropAlert = safety.isDropDetected();
    telemetry.pirAlert = safety.isPirTriggered();
    telemetry.radarHuman = safety.isRadarHumanDetected();
    telemetry.radarUartOk = safety.isRadarUartOk();
    telemetry.radarState = safety.getRadarState();
    telemetry.radarDistCm = safety.getRadarDistCm();
    telemetry.batPct = safety.getBatteryPct();
    telemetry.batVolts = safety.getBatteryVolts();
    telemetry.espNowPaired = espNow.hasEverConnected();
    telemetry.espNowAlive = espNow.isLinkAlive();
    telemetry.failsafe = espNow.isFailsafeTriggered();
    const HandleToRobotPacket &hCmd = espNow.getLastCommand();
    telemetry.handleBatPct = hCmd.handleBatPct;
    telemetry.handleJoyX = hCmd.joyX;
    telemetry.handleJoyY = hCmd.joyY;
    telemetry.handleSpeed = hCmd.speedScale;
    telemetry.handleFlags = hCmd.flags;
    telemetry.handleMicRms = hCmd.micRms;
    telemetry.handleAgeMs = espNow.getLastRxAgeMs();
    telemetry.dfpOk = safety.isDfpOk();
    telemetry.dfpFiles = safety.getDfpFileCount();
    telemetry.opMode = g_opMode;
  }
}
