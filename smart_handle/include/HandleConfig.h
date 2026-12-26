#pragma once

#include <Arduino.h>

// ============================================================================
// Smart Handle (ESP32 #2) Pin Map — Matches So_Do_Noi_Chan_Full.html
// ============================================================================

// Group 1: Index Finger Trigger SOS (Active LOW, hold >= 3000ms)
static constexpr int PIN_BTN_SOS = 33;

// Group 2: Thumbstick Joystick (ADC1 WiFi-safe + SW click)
static constexpr int PIN_JOY_VRX = 34; // Input-only ADC1
static constexpr int PIN_JOY_VRY = 35; // Input-only ADC1
static constexpr int PIN_JOY_SW  = 32; // INPUT_PULLUP

// Group 3: 4 Diamond Action Buttons (Active LOW, INPUT_PULLUP)
static constexpr int PIN_BTN_A = 13; // Blue (Up): Hold to ask Xiaozhi AI
static constexpr int PIN_BTN_B = 14; // Red (Right): Toggle Guide Auto / Guard PIR
static constexpr int PIN_BTN_C = 16; // Green (Down): OCR / Money reading
static constexpr int PIN_BTN_D = 17; // Yellow (Left): Battery & ESP-NOW status

// 1 Vibration Motor (via MOSFET/NPN/Module) & 1 Active Buzzer on Smart Handle
static constexpr int PIN_VIB   = 4;  // GPIO 4  (D4) -> Động cơ rung
static constexpr int PIN_BUZ   = 15; // GPIO 15 (D15) -> Còi chip
static constexpr int PIN_VIB_L = PIN_VIB;
static constexpr int PIN_VIB_R = -1;
static constexpr int PIN_BUZ_L = PIN_BUZ;
static constexpr int PIN_BUZ_R = -1;

// I2C LCD 1602 (auto-detect 0x27 or 0x3F)
static constexpr int PIN_LCD_SDA = 21;
static constexpr int PIN_LCD_SCL = 22;

// INMP441 I2S0 Mic (VDD=3V3, L/R=GND)
static constexpr int PIN_MIC_SCK = 18;
static constexpr int PIN_MIC_WS  = 19;
static constexpr int PIN_MIC_SD  = 23;

// MAX98357A I2S1 Speaker Amp
static constexpr int PIN_AMP_BCLK = 26;
static constexpr int PIN_AMP_LRC  = 25;
static constexpr int PIN_AMP_DIN  = 27;

// Handle VBAT ADC1 (100k/100k divider for 1S Li-Ion)
static constexpr int PIN_HANDLE_VBAT = 36; // VP (ADC1)

// Station Wi-Fi for matching router ESP-NOW channel & optional AI/OCR hooks
static constexpr const char *HANDLE_WIFI_SSID = "VIETSET_TECH";
static constexpr const char *HANDLE_WIFI_PASS = "vs68686868";
static constexpr const char *VISION_BASE_URL  = "http://192.168.1.100:8000";

