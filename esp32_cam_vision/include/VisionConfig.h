#pragma once

#include <Arduino.h>

// ============================================================================
// AI-Thinker ESP32-CAM (OV3660) Pin Map — KHONG SUA neu dung bo AI-Thinker
// ============================================================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define FLASH_LED_GPIO     4

// ============================================================================
// UART1 Link sang ESP32 Chinh (GPIO 16 RX2 / GPIO 17 TX2)
// Luu y: Khong cam the nho MicroSD vao khe SD cua ESP32-CAM
// ============================================================================
static constexpr int CAM_UART_RX_PIN = 13; // Noi voi ESP32 Chinh GPIO 17 (TX2)
static constexpr int CAM_UART_TX_PIN = 14; // Noi voi ESP32 Chinh GPIO 16 (RX2)
static constexpr uint32_t CAM_UART_BAUD = 115200;
static constexpr uint16_t CAM_UDP_TELEM_PORT = 4211; // CAM -> ESP32 Chinh qua Wi-Fi UDP
static constexpr uint16_t CAM_UDP_CMD_PORT   = 4212; // ESP32 Chinh -> CAM qua Wi-Fi UDP

// ============================================================================
// WiFi & May chu Xiaozhi AI / Vision Server
// ============================================================================
// Che do 1: Ket noi router/hotspot co Internet de gui anh ve Xiaozhi AI Server
// Che do 2: Neu khong thay router, tu dong thu ket noi AP "RobotDog-ESP32"
static constexpr const char *WIFI_STA_SSID = "VIETSET_TECH";
static constexpr const char *WIFI_STA_PASS = "vs68686868";
static constexpr const char *WIFI_ALT_SSID = "Nha Tro 5";
static constexpr const char *WIFI_ALT_PASS = "1234567890";

static constexpr const char *ROBOT_AP_SSID = "RobotDog-ESP32";
static constexpr const char *ROBOT_AP_PASS = "12345678";

// Dia chi Vision Server (vision_server.py hoac Xiaozhi AI gateway)
static constexpr const char *VISION_SERVER_URL = "http://192.168.1.100:8000/api/vision/analyze";

// Chu ky day anh len server AI (ms) va chu ky phan tich edge offline (ms)
static constexpr uint32_t AI_UPLOAD_INTERVAL_MS = 600;
static constexpr uint32_t EDGE_FALLBACK_INTERVAL_MS = 700;
static constexpr uint32_t UART_HEARTBEAT_MS = 1000;

