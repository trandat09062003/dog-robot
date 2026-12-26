#pragma once

#include <Arduino.h>

// Default I2C bus on ESP32 for PCA9685 (Wire) + optional PCF8574 (0x20)
static constexpr int PIN_I2C_SDA = 25;
static constexpr int PIN_I2C_SCL = 26;
static constexpr uint8_t PCF8574_ADDR = 0x20;
static constexpr uint8_t PCA9685_DEFAULT_ADDR = 0x40;

// Hardware UART2: GPS NEO-6M V2 (GPS TX -> GPIO 16, GPS RX <- GPIO 17)
static constexpr int PIN_GPS_RX = 16;
static constexpr int PIN_GPS_TX = 17;
static constexpr uint32_t GPS_BAUD = 9600;

// I2S0 Microphone INMP441 moved to Smart Handle (Main ESP32 has NO Mic)
#define ENABLE_MAIN_MIC 0
static constexpr int PIN_MIC_SCK = 18;
static constexpr int PIN_MIC_WS  = 19;
static constexpr int PIN_MIC_SD  = 23;

// Hardware UART1: ESP32-CAM OV3660 (CAM IO14 TX -> GPIO 27, CAM IO13 RX <- GPIO 14)
static constexpr int PIN_CAM_RX = 27;
static constexpr int PIN_CAM_TX = 14;
static constexpr uint32_t CAM_UART_BAUD = 115200;

// DFPlayer Mini + 3W Speaker (GPIO 15 -> DFPlayer RX, GPIO 4 <- DFPlayer TX)
static constexpr int PIN_DFPLAYER_TX = 15;
static constexpr int PIN_DFPLAYER_RX = 4;

// Separate 2nd I2C bus (Wire1) on ESP32 for MPU6050 IMU (original I2C pins 21/22)
static constexpr int PIN_IMU_SDA = 21;
static constexpr int PIN_IMU_SCL = 22;

// Dual angled front HC-SR04 ultrasonic sensors (use 5V->3.3V divider on ECHO)
static constexpr int PIN_USS_L_TRIG = 32;
static constexpr int PIN_USS_L_ECHO = 35;
static constexpr int PIN_USS_R_TRIG = 33;
static constexpr int PIN_USS_R_ECHO = 34;

// Rear HY-SRF05 ultrasonic sensor (use 5V->3.3V divider on ECHO; leave OUT pin unconnected)
static constexpr int PIN_USS_REAR_TRIG = 13;
static constexpr int PIN_USS_REAR_ECHO = 5;

// Optional extra HC-SR04 Echo pins (-1 because GPIO 4 is now DFPlayer TX->ESP RX)
static constexpr int PIN_USS_SIDE_TRIG = -1;
static constexpr int PIN_USS_SIDE_ECHO = -1;

// Default Station Wi-Fi (auto-picks strongest visible between primary & alt, keeps RobotDog-ESP32 AP as fallback)
static constexpr const char *STA_WIFI_SSID = "VIETSET_TECH";
static constexpr const char *STA_WIFI_PASS = "vs68686868";
static constexpr const char *ALT_WIFI_SSID = "Nha Tro 5";
static constexpr const char *ALT_WIFI_PASS = "1234567890";

// Rear blind-spot PIR sensor (3.3V output) & Robot VBAT ADC1 (100k/33k divider)
static constexpr int PIN_PIR_REAR = 39; // VN (input-only)
static constexpr int PIN_VBAT_ADC = 36; // VP (ADC1, WiFi/ESP-NOW safe)

// 24GHz Human Presence mmWave Radar (VIN=5V, GND=GND, OUT->GPIO 23)
static constexpr int PIN_RADAR_OUT = 23;
static constexpr int PIN_RADAR_TX  = 18; // Optional Radar TXD
static constexpr int PIN_RADAR_RX  = 19; // Optional Radar RXD

static constexpr uint8_t NUM_LEGS = 4;
static constexpr uint8_t JOINTS_PER_LEG = 3;
static constexpr uint8_t NUM_SERVOS = NUM_LEGS * JOINTS_PER_LEG; // 12 servos

enum LegIndex : uint8_t {
  LEG_FL = 0, // Chân trái trước: 0, 1, 2
  LEG_FR = 1, // Chân phải trước: 3, 4, 5
  LEG_RL = 2, // Chân trái sau:   6, 7, 8
  LEG_RR = 3  // Chân phải sau:   9, 10, 11
};

enum JointIndex : uint8_t {
  JOINT_SHOULDER = 0, // Vai (abduction / roll)
  JOINT_HIP = 1,      // Ngang vai / Đùi (hip pitch)
  JOINT_KNEE = 2      // Nối giữa / Đầu gối (knee pitch)
};

// Physical PCA9685 channel map [leg][joint]
static constexpr uint8_t LEG_CHANNELS[NUM_LEGS][JOINTS_PER_LEG] = {
    {0, 1, 2},  // FL: 0=vai, 1=ngang vai, 2=dau goi
    {3, 4, 5},  // FR: 3=vai, 4=ngang vai, 5=dau goi
    {6, 7, 8},  // RL: 6=vai, 7=ngang vai, 8=dau goi
    {9, 10, 11} // RR: 9=vai, 10=ngang vai, 11=dau goi
};

struct ServoConfig {
  uint8_t zeroAngle;  // Mechanical center (typically 90)
  uint8_t standAngle; // Initial 4-leg standing angle (0..180)
  int8_t direction;   // +1 or -1 to match logical sign
  int8_t trim;        // Fine calibration offset (-45..+45 deg)
  uint8_t minAngle;   // Hard safety minimum (0..180)
  uint8_t maxAngle;   // Hard safety maximum (0..180)
};

// Default direction assumes mirrored left/right servo mounting.
// Adjust per channel via Serial or Web UI and save with "save" / SAVE CAL.
static constexpr ServoConfig DEFAULT_SERVO_CONFIG[NUM_SERVOS] = {
    // FL (0, 1, 2)
    {90, 90, +1, 0, 60, 120},  // 0: FL vai
    {90, 125, +1, 0, 10, 170}, // 1: FL ngang vai
    {90, 35, -1, 0, 30, 150},  // 2: FL dau goi (within 30..150)
    // FR (3, 4, 5)
    {90, 90, -1, 0, 60, 120},  // 3: FR vai
    {90, 55, -1, 0, 10, 170},  // 4: FR ngang vai
    {90, 145, +1, 0, 30, 150}, // 5: FR dau goi (within 30..150)
    // RL (6, 7, 8)
    {90, 90, -1, 0, 60, 120},  // 6: RL vai
    {90, 125, +1, 0, 10, 170}, // 7: RL ngang vai
    {90, 35, -1, 0, 30, 150},  // 8: RL dau goi (within 30..150)
    // RR (9, 10, 11)
    {90, 90, +1, 0, 60, 120},  // 9: RR vai
    {90, 55, -1, 0, 10, 170},  // 10: RR ngang vai
    {90, 145, +1, 0, 30, 150}  // 11: RR dau goi (within 30..150)
};
