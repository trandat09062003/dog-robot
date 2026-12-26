#include <Arduino.h>
#include <ArduinoJson.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#include "VisionConfig.h"
#include <gay_nguoi_mu_vnd_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"

// Route Edge Impulse TFLite tensor arena (400 KB) into PSRAM so internal DRAM does not overflow
void *ei_malloc(size_t size) {
  if (psramFound() && size >= 1024) {
    void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) return p;
  }
  return malloc(size);
}

void *ei_calloc(size_t nitems, size_t size) {
  size_t total = nitems * size;
  if (psramFound() && total >= 1024) {
    void *p = heap_caps_calloc(nitems, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) return p;
  }
  return calloc(nitems, size);
}

void ei_free(void *ptr) {
  free(ptr);
}

HardwareSerial RobotUart(1);
WebServer webServer(80);
DNSServer dnsServer;
Preferences camPrefs;
WiFiUDP camUdp;
static bool g_apFallbackActive = false;
static uint32_t g_staLostSinceMs = 0;
static String g_savedSsid = "";
static String g_savedPass = "";

// Buffer giai ma BGR888 (320x240 = 230,400 bytes) tren PSRAM - dung chung cho HSV & Edge Impulse
static uint8_t *g_rgbBuf = nullptr;
static size_t g_rgbBufSize = 0;
static uint8_t *g_lastJpgBuf = nullptr;
static uint8_t *g_workJpgBuf = nullptr;
static size_t g_lastJpgLen = 0;
static portMUX_TYPE g_jpgMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t g_lastStreamFrameMs = 0;
static uint32_t g_lastSnapHttpMs = 0;
static bool g_moneyMode = false;
static uint32_t g_lastMoneyAutoMs = 0;
static uint32_t g_lastMoneyHttpMs = 0;

struct MoneyResult {
  bool ok;
  String denom;     // "1000".."500000" hoac "none"
  float confidence; // 0.0 .. 1.0
  String source;    // "edge_impulse", "ei+hsv", "onchip_hsv", "none"
  String eiLabel;
  float eiConf;
  uint16_t boxX;
  uint16_t boxY;
  uint16_t boxW;
  uint16_t boxH;
  String hsvHint;
  float hsvScore;
  String tts;
  String ttsVi;
  uint32_t inferMs;
};

static MoneyResult g_lastMoney{false, "none", 0.0f, "none", "", 0.0f, 0, 0, 0, 0, "", 0.0f, "Chua quet tien", "Chưa quét tiền", 0};

struct VisionResult {
  uint8_t hazardLevel; // 0: An toan, 1: Chu y, 2: Nguy hiem, 3: Dung khan cap
  String direction;    // NONE, LEFT, CENTER, RIGHT
  String action;       // GO, SLOW, LEFT, RIGHT, STOP
  String label;        // Nhan giao thong / vat can / tien mat
  String tts;          // Cau doc tieng Viet cho loa / app
  uint32_t updatedMs;
  bool fromServer;
};

static VisionResult g_lastVision{0, "NONE", "GO", "clear", "Duong thong", 0, false};
static bool g_flashOn = false;
static bool g_cameraOk = false;
static uint32_t g_lastAiPostMs = 0;
static uint32_t g_lastEdgeMs = 0;
static uint32_t g_lastHeartbeatMs = 0;
static String g_uartRxLine;

// ============================================================================
// Camera Init (OV3660 + PSRAM)
// ============================================================================
static bool initCameraOV3660() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 10000000; // 10MHz giup OV3660 khong bi loi hong JPEG PCLK
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_QVGA; // 320x240: nhanh, it tre cho robot di chuyen
    config.jpeg_quality = 14;
    config.fb_count = 3;
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size = FRAMESIZE_QQVGA;
    config.jpeg_quality = 14;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  // Power-cycle camera sensor via PWDN (GPIO 32) before probing
  pinMode(PWDN_GPIO_NUM, OUTPUT);
  digitalWrite(PWDN_GPIO_NUM, HIGH);
  delay(80);
  digitalWrite(PWDN_GPIO_NUM, LOW);
  delay(80);

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[CAM] Init 20MHz failed: 0x%x, retrying 10MHz...\n", err);
    esp_camera_deinit();
    digitalWrite(PWDN_GPIO_NUM, HIGH);
    delay(60);
    digitalWrite(PWDN_GPIO_NUM, LOW);
    delay(60);
    config.xclk_freq_hz = 10000000;
    err = esp_camera_init(&config);
  }
  if (err != ESP_OK) {
    Serial.printf("[CAM] Init failed: 0x%x -> probing SCCB (SDA=26, SCL=27)...\n", err);
    Wire.begin(SIOD_GPIO_NUM, SIOC_GPIO_NUM, 100000);
    int found = 0;
    for (uint8_t a = 1; a < 127; ++a) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) {
        Serial.printf("[CAM-SCCB] ACK at 0x%02X\n", a);
        found++;
      }
    }
    if (found == 0) {
      Serial.println(F("[CAM-SCCB] NO ACK! Kiem tra lai cap det camera (chieu mat dong huong xuong PCB & khoa chat)."));
    }
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr) {
    Serial.printf("[CAM] Sensor PID: 0x%04X\n", s->id.PID);
    if (s->id.PID == OV3660_PID) {
      s->set_vflip(s, 1);       // Lat anh dung chieu cho OV3660
      s->set_brightness(s, 1);  // Tang nhe do sang
      s->set_saturation(s, -1); // Giam bet mau qua gat cua OV3660
    } else {
      // OV2640 (e.g. 8225N V2.0)
      s->set_vflip(s, 1);
      s->set_hmirror(s, 1);
    }
  }

  if (psramFound()) {
    // Du phong cho QVGA (320 * 240 * 3 = 230,400 bytes), du lon cho crop_and_interpolate_rgb888
    g_rgbBufSize = 320 * 240 * 3;
    g_rgbBuf = static_cast<uint8_t *>(ps_malloc(g_rgbBufSize));
    g_lastJpgBuf = static_cast<uint8_t *>(ps_malloc(40960));
    g_workJpgBuf = static_cast<uint8_t *>(ps_malloc(40960));
    Serial.printf("[MEM] Free PSRAM: %u bytes, g_rgbBuf=%p\n",
                  ESP.getFreePsram(), g_rgbBuf);
  }
  return true;
}

static void cacheLatestJpeg(const uint8_t *buf, size_t len) {
  if (!g_lastJpgBuf || !buf || len < 4 || len > 40960) return;
  portENTER_CRITICAL(&g_jpgMux);
  memcpy(g_lastJpgBuf, buf, len);
  g_lastJpgLen = len;
  portEXIT_CRITICAL(&g_jpgMux);
}

static void sendUdpLine(const String &msg) {
  if (WiFi.status() == WL_CONNECTED) {
    IPAddress bcast(static_cast<uint32_t>(WiFi.localIP()) | ~static_cast<uint32_t>(WiFi.subnetMask()));
    camUdp.beginPacket(bcast, CAM_UDP_TELEM_PORT);
    camUdp.write(reinterpret_cast<const uint8_t *>(msg.c_str()), msg.length());
    camUdp.endPacket();
  } else if (g_apFallbackActive) {
    camUdp.beginPacket(IPAddress(192, 168, 4, 255), CAM_UDP_TELEM_PORT);
    camUdp.write(reinterpret_cast<const uint8_t *>(msg.c_str()), msg.length());
    camUdp.endPacket();
  }
}

// ============================================================================
// Gui goi tin thi giac qua UART1 + Wi-Fi UDP ve ESP32 Chinh
// Dinh dang: $VIS,<hazard>,<dir>,<action>,<label>\n
// ============================================================================
static void sendVisionToRobot(const VisionResult &res) {
  char line[128];
  snprintf(line, sizeof(line), "$VIS,%u,%s,%s,%s\n",
           res.hazardLevel,
           res.direction.c_str(),
           res.action.c_str(),
           res.label.c_str());
  RobotUart.print(line);
  sendUdpLine(String(line));
}

// ============================================================================
// Phan tich anh tai cho (Edge Fallback khi mat ket noi Xiaozhi Server)
// Chia nua duoi khung hinh thanh 3 vung (LEFT / CENTER / RIGHT) de do mat do
// canh + do tuong phan bat thuong (vat can gan / bac them toi)
// ============================================================================
static void analyzeJpegEdgeOffline(const uint8_t *jpgBuf, size_t jpgLen, int w, int h) {
  if (!jpgBuf || !g_rgbBuf || w > 320 || h > 240 || jpgLen < 4 ||
      jpgBuf[0] != 0xFF || jpgBuf[1] != 0xD8) {
    return;
  }
  if (!fmt2rgb888(jpgBuf, jpgLen, PIXFORMAT_JPEG, g_rgbBuf)) {
    return;
  }

  const int yStart = h / 2; // Tap trung vao mat dat phia truoc robot

  uint32_t edgeSum[3] = {0, 0, 0};
  uint32_t lumaSum[3] = {0, 0, 0};
  uint32_t count[3] = {0, 0, 0};

  for (int y = yStart; y < h - 1; y += 2) {
    for (int x = 0; x < w - 2; x += 2) {
      int idx = (y * w + x) * 3;
      int idxRight = (y * w + (x + 2)) * 3;
      int idxDown = ((y + 1) * w + x) * 3;

      int lum = (g_rgbBuf[idx] * 30 + g_rgbBuf[idx + 1] * 59 + g_rgbBuf[idx + 2] * 11) / 100;
      int lumR = (g_rgbBuf[idxRight] * 30 + g_rgbBuf[idxRight + 1] * 59 + g_rgbBuf[idxRight + 2] * 11) / 100;
      int lumD = (g_rgbBuf[idxDown] * 30 + g_rgbBuf[idxDown + 1] * 59 + g_rgbBuf[idxDown + 2] * 11) / 100;

      int grad = abs(lum - lumR) + abs(lum - lumD);
      int zone = (x * 3) / w;
      if (zone > 2) zone = 2;

      edgeSum[zone] += static_cast<uint32_t>(grad);
      lumaSum[zone] += static_cast<uint32_t>(lum);
      count[zone]++;
    }
  }

  float edgeAvg[3] = {0, 0, 0};
  float lumaAvg[3] = {0, 0, 0};
  for (int z = 0; z < 3; ++z) {
    if (count[z] > 0) {
      edgeAvg[z] = static_cast<float>(edgeSum[z]) / static_cast<float>(count[z]);
      lumaAvg[z] = static_cast<float>(lumaSum[z]) / static_cast<float>(count[z]);
    }
  }

  // Phat hien bong toi / ho sau hoac mat do chi tiet cao bat thuong (xe may, vat can)
  VisionResult res;
  res.updatedMs = millis();
  res.fromServer = false;
  res.hazardLevel = 0;
  res.direction = "NONE";
  res.action = "GO";
  res.label = "offline_clear";
  res.tts = "Duong thong";

  // Tu dong bat den Flash neu qua toi (trung binh do sang < 35)
  float totalLuma = (lumaAvg[0] + lumaAvg[1] + lumaAvg[2]) / 3.0f;
  if (totalLuma < 28.0f && !g_flashOn) {
    res.hazardLevel = 1;
    res.label = "low_light";
    res.tts = "Anh sang yeu";
  }

  // Nguong canh trung binh cao bat thuong o vung giua (vat can phuc tap phia truoc)
  if (edgeAvg[1] > 42.0f) {
    res.hazardLevel = 2;
    res.direction = "CENTER";
    res.action = (edgeAvg[0] < edgeAvg[2]) ? "LEFT" : "RIGHT";
    res.label = "edge_obstacle_center";
    res.tts = "Co vat can phia truoc";
  } else if (edgeAvg[0] > 46.0f && edgeAvg[0] > edgeAvg[2] * 1.25f) {
    res.hazardLevel = 1;
    res.direction = "LEFT";
    res.action = "RIGHT";
    res.label = "edge_obstacle_left";
    res.tts = "Vat can ben trai";
  } else if (edgeAvg[2] > 46.0f && edgeAvg[2] > edgeAvg[0] * 1.25f) {
    res.hazardLevel = 1;
    res.direction = "RIGHT";
    res.action = "LEFT";
    res.label = "edge_obstacle_right";
    res.tts = "Vat can ben phai";
  }

  g_lastVision = res;
  sendVisionToRobot(res);
}

// ============================================================================
// Nhan dien menh gia tien Viet Nam TRUC TIEP TREN ESP32-CAM (On-Chip AI)
// Ket hop Edge Impulse FOMO (Gay_Nguoi_Mu: 1k..100k) + HSV (bo sung 200k/500k)
// ============================================================================
static int eiCameraGetData(size_t offset, size_t length, float *out_ptr) {
  if (!g_rgbBuf) {
    return -1;
  }
  size_t pixelIx = offset * 3;
  size_t pixelsLeft = length;
  size_t outIx = 0;
  while (pixelsLeft--) {
    // fmt2rgb888 tra ve BGR888 -> Edge Impulse can 0x00RRGGBB
    out_ptr[outIx] = static_cast<float>(
        (static_cast<uint32_t>(g_rgbBuf[pixelIx + 2]) << 16) |
        (static_cast<uint32_t>(g_rgbBuf[pixelIx + 1]) << 8) |
        static_cast<uint32_t>(g_rgbBuf[pixelIx]));
    outIx++;
    pixelIx += 3;
  }
  return 0;
}

static void formatMoneyText(const String &rawDenom, String &denomOut, String &ttsAscii, String &ttsVi) {
  if (rawDenom == "001000" || rawDenom == "1000") {
    denomOut = "1000"; ttsAscii = "1 nghin dong"; ttsVi = "1 nghìn đồng";
  } else if (rawDenom == "002000" || rawDenom == "2000") {
    denomOut = "2000"; ttsAscii = "2 nghin dong"; ttsVi = "2 nghìn đồng";
  } else if (rawDenom == "005000" || rawDenom == "5000") {
    denomOut = "5000"; ttsAscii = "5 nghin dong"; ttsVi = "5 nghìn đồng";
  } else if (rawDenom == "010000" || rawDenom == "10000") {
    denomOut = "10000"; ttsAscii = "10 nghin dong"; ttsVi = "10 nghìn đồng";
  } else if (rawDenom == "020000" || rawDenom == "20000") {
    denomOut = "20000"; ttsAscii = "20 nghin dong"; ttsVi = "20 nghìn đồng";
  } else if (rawDenom == "050000" || rawDenom == "50000") {
    denomOut = "50000"; ttsAscii = "50 nghin dong"; ttsVi = "50 nghìn đồng";
  } else if (rawDenom == "100000") {
    denomOut = "100000"; ttsAscii = "100 nghin dong"; ttsVi = "100 nghìn đồng";
  } else if (rawDenom == "200000") {
    denomOut = "200000"; ttsAscii = "200 nghin dong"; ttsVi = "200 nghìn đồng";
  } else if (rawDenom == "500000") {
    denomOut = "500000"; ttsAscii = "500 nghin dong"; ttsVi = "500 nghìn đồng";
  } else {
    denomOut = "none"; ttsAscii = "Chua xac dinh menh gia"; ttsVi = "Chưa xác định mệnh giá";
  }
}

static String normalizeDenomStr(const String &rawDenom) {
  if (rawDenom == "001000" || rawDenom == "1000") return "1000";
  if (rawDenom == "002000" || rawDenom == "2000") return "2000";
  if (rawDenom == "005000" || rawDenom == "5000") return "5000";
  if (rawDenom == "010000" || rawDenom == "10000") return "10000";
  if (rawDenom == "020000" || rawDenom == "20000") return "20000";
  if (rawDenom == "050000" || rawDenom == "50000") return "50000";
  if (rawDenom == "100000") return "100000";
  if (rawDenom == "200000") return "200000";
  if (rawDenom == "500000") return "500000";
  return "none";
}

static void analyzeMoneyHsvOnChip(int w, int h, String &hsvDenom, float &hsvScore,
                                    float &skinRatio, float &edgeAvg, float &colorRatio) {
  hsvDenom = "none";
  hsvScore = 0.0f;
  skinRatio = 0.0f;
  edgeAvg = 0.0f;
  colorRatio = 0.0f;
  if (!g_rgbBuf || w <= 0 || h <= 0) {
    return;
  }

  const int x0 = (w * 18) / 100;
  const int x1 = (w * 82) / 100;
  const int y0 = (h * 14) / 100;
  const int y1 = (h * 86) / 100;

  uint32_t total = 0;
  uint32_t skinCnt = 0;
  uint32_t colorCnt = 0;
  uint64_t edgeSum = 0;
  // Buckets: 0:10k, 1:20k, 2:50k, 3:100k, 4:200k, 5:500k
  uint32_t bins[6] = {0, 0, 0, 0, 0, 0};
  const char *binLabels[6] = {"10000", "20000", "50000", "100000", "200000", "500000"};

  for (int y = y0; y < y1 - 2; y += 2) {
    for (int x = x0; x < x1 - 2; x += 2) {
      int idx = (y * w + x) * 3;
      int b = g_rgbBuf[idx];
      int g = g_rgbBuf[idx + 1];
      int r = g_rgbBuf[idx + 2];
      int idx2 = (y * w + x + 2) * 3;
      edgeSum += abs(r - g_rgbBuf[idx2 + 2]) + abs(g - g_rgbBuf[idx2 + 1]) + abs(b - g_rgbBuf[idx2]);

      int maxC = max(r, max(g, b));
      int minC = min(r, min(g, b));
      int delta = maxC - minC;
      int v = maxC;
      int s = (maxC == 0) ? 0 : (delta * 255) / maxC;
      total++;

      if (v < 40 || (v > 248 && s < 25)) {
        continue;
      }

      float hue = 0.0f;
      if (delta > 0) {
        if (maxC == r) {
          hue = 60.0f * (static_cast<float>(g - b) / static_cast<float>(delta));
        } else if (maxC == g) {
          hue = 60.0f * (2.0f + static_cast<float>(b - r) / static_cast<float>(delta));
        } else {
          hue = 60.0f * (4.0f + static_cast<float>(r - g) / static_cast<float>(delta));
        }
        if (hue < 0.0f) hue += 360.0f;
      }

      bool isSkin = (hue <= 22.0f || hue >= 346.0f) && s >= 28 && s <= 155 && v >= 75 && v <= 238 &&
                    r > g && g > b && (r - g) >= 8 && (r - g) < 34;
      if (isSkin) {
        skinCnt++;
      }
      if (s >= 38 && v >= 45 && v <= 245 && !isSkin) {
        colorCnt++;
      }

      if ((hue >= 338.0f || hue <= 18.0f) && s >= 62 && v >= 55 && (r - g) >= 20 && (r - b) >= 28) {
        bins[4]++; // 200k (Do / Nau do)
      } else if (hue >= 168.0f && hue <= 204.0f && s >= 42 && v >= 50 && b > r + 10 && g > r + 6) {
        bins[5]++; // 500k (Xanh lo / Cyan)
      } else if (hue >= 198.0f && hue <= 248.0f && s >= 48 && v >= 48 && b > r + 14 && b >= g) {
        bins[1]++; // 20k (Xanh duong dam)
      } else if (hue >= 65.0f && hue <= 155.0f && s >= 38 && v >= 48 && g > r + 4) {
        bins[3]++; // 100k (Xanh la reu)
      } else if (hue >= 286.0f && hue <= 340.0f && s >= 38 && v >= 52 && r > g + 8) {
        bins[2]++; // 50k (Hong / Tim)
      } else if (hue >= 22.0f && hue <= 56.0f && s >= 48 && v >= 65 && r > b + 18 && g > b + 8) {
        bins[0]++; // 10k (Vang nau)
      }
    }
  }

  if (total == 0) {
    return;
  }
  skinRatio = static_cast<float>(skinCnt) / static_cast<float>(total);
  edgeAvg = static_cast<float>(edgeSum) / static_cast<float>(total * 3);
  colorRatio = static_cast<float>(colorCnt) / static_cast<float>(total);

  int bestIdx = -1;
  uint32_t bestCnt = 0;
  for (int i = 0; i < 6; ++i) {
    if (bins[i] > bestCnt) {
      bestCnt = bins[i];
      bestIdx = i;
    }
  }
  if (bestIdx >= 0) {
    hsvDenom = binLabels[bestIdx];
    hsvScore = static_cast<float>(bestCnt) / static_cast<float>(total);
  }
}

static camera_fb_t *grabFreshFrame() {
  camera_fb_t *stale = esp_camera_fb_get();
  if (stale) {
    esp_camera_fb_return(stale);
  }
  return esp_camera_fb_get();
}

static MoneyResult detectMoneyOnChip(bool pushUart) {
  MoneyResult out{false, "none", 0.0f, "none", "", 0.0f, 0, 0, 0, 0, "none", 0.0f,
                  "Chua nhan dien duoc", "Chưa nhận diện được tờ tiền", 0};
  if (!g_cameraOk || !g_rgbBuf) {
    out.tts = "Camera hoac PSRAM chua san sang";
    out.ttsVi = "Camera hoặc PSRAM chưa sẵn sàng";
    g_lastMoney = out;
    return out;
  }

  uint32_t t0 = millis();
  camera_fb_t *fb = grabFreshFrame();
  if (!fb) {
    out.tts = "Khong chup duoc anh";
    out.ttsVi = "Không chụp được ảnh";
    g_lastMoney = out;
    return out;
  }

  const int w = static_cast<int>(fb->width);
  const int h = static_cast<int>(fb->height);
  bool validJpg = (fb->len >= 4 && fb->buf[0] == 0xFF && fb->buf[1] == 0xD8);
  if (validJpg) {
    cacheLatestJpeg(fb->buf, fb->len);
  }
  bool decOk = (validJpg && w <= 320 && h <= 240) ? fmt2rgb888(fb->buf, fb->len, fb->format, g_rgbBuf) : false;
  esp_camera_fb_return(fb); // Tra DMA framebuffer ngay de capture khong bi nghen

  if (!decOk) {
    out.tts = "Loi giai ma anh";
    out.ttsVi = "Lỗi giải mã ảnh";
    g_lastMoney = out;
    return out;
  }

  // 1) Phan tich mau HSV + do net on-chip TRUOC tren anh 320x240 goc
  String hsvDenom;
  float hsvScore = 0.0f;
  float skinRatio = 0.0f;
  float edgeAvg = 0.0f;
  float colorRatio = 0.0f;
  analyzeMoneyHsvOnChip(w, h, hsvDenom, hsvScore, skinRatio, edgeAvg, colorRatio);

  // 2) Thu nho in-place 320x240 -> 96x96 ngay trong g_rgbBuf (du 230,400B cho buoc crop trung gian)
  ei::image::processing::crop_and_interpolate_rgb888(
      g_rgbBuf, w, h, g_rgbBuf,
      EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT);

  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &eiCameraGetData;

  ei_impulse_result_t result = {0};
  EI_IMPULSE_ERROR eiErr = run_classifier(&signal, &result, false);

  String eiBestLabel = "";
  float eiBestConf = 0.0f;
  String eiHsvMatchLabel = "";
  float eiHsvMatchConf = 0.0f;
  uint16_t bx = 0, by = 0, bw = 0, bh = 0;
  if (eiErr == EI_IMPULSE_OK) {
    for (uint32_t i = 0; i < result.bounding_boxes_count; ++i) {
      ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
      if (!bb.label) continue;
      if (bb.value > eiBestConf) {
        eiBestConf = bb.value;
        eiBestLabel = String(bb.label);
        bx = static_cast<uint16_t>(bb.x);
        by = static_cast<uint16_t>(bb.y);
        bw = static_cast<uint16_t>(bb.width);
        bh = static_cast<uint16_t>(bb.height);
      }
      if (hsvDenom != "none" && normalizeDenomStr(String(bb.label)) == hsvDenom && bb.value > eiHsvMatchConf) {
        eiHsvMatchConf = bb.value;
        eiHsvMatchLabel = String(bb.label);
      }
    }
  } else {
    Serial.printf("[EI] run_classifier err: %d\n", eiErr);
  }

  out.eiLabel = eiBestLabel;
  out.eiConf = eiBestConf;
  out.boxX = bx;
  out.boxY = by;
  out.boxW = bw;
  out.boxH = bh;
  out.hsvHint = hsvDenom;
  out.hsvScore = hsvScore;

  String finalRaw = "none";
  String eiNorm = normalizeDenomStr(eiBestLabel);
  if (edgeAvg < 6.5f && eiBestConf < 0.72f) {
    // Khung hinh qua phang / mo (tuong trong, mat ban tron) -> tranh nhan nham
    finalRaw = "none";
  } else if (eiHsvMatchConf >= 0.36f && hsvScore >= 0.14f) {
    // CA Edge Impulse va Mau Polymer cung khop mot menh gia -> do tin cay cao nhat
    finalRaw = hsvDenom;
    out.confidence = min(0.96f, max(eiHsvMatchConf + 0.18f, hsvScore + 0.45f));
    out.source = "ei+hsv";
  } else if (eiBestConf >= 0.44f) {
    bool polymerOverride =
        (skinRatio < 0.50f && hsvScore >= 0.18f && eiBestConf < 0.78f &&
         ((hsvDenom == "200000" || hsvDenom == "500000") ||
          (hsvDenom == "20000" && (eiNorm == "2000" || eiNorm == "500000" || eiNorm == "100000")) ||
          (hsvDenom == "50000" && (eiNorm == "5000" || eiNorm == "200000")) ||
          (hsvDenom == "100000" && (eiNorm == "10000" || eiNorm == "20000")) ||
          (hsvDenom == "10000" && eiNorm == "1000")));
    if (polymerOverride) {
      finalRaw = hsvDenom;
      out.confidence = max(eiBestConf, min(0.90f, hsvScore + 0.46f));
      out.source = "ei+hsv";
    } else if ((eiBestConf >= 0.78f && (colorRatio >= 0.10f || eiNorm == "1000" || eiNorm == "2000" || eiNorm == "5000")) ||
               (eiBestConf >= 0.56f && hsvScore >= 0.11f && eiNorm == hsvDenom)) {
      finalRaw = eiBestLabel;
      out.confidence = eiBestConf;
      out.source = "edge_impulse";
    } else if (skinRatio < 0.48f && hsvScore >= 0.19f && edgeAvg >= 8.0f) {
      finalRaw = hsvDenom;
      out.confidence = min(0.88f, hsvScore + 0.40f);
      out.source = "onchip_hsv";
    }
  } else if (skinRatio < 0.48f && edgeAvg >= 8.0f &&
             (((hsvDenom == "200000" || hsvDenom == "500000" || hsvDenom == "20000") && hsvScore >= 0.17f) ||
              hsvScore >= 0.24f)) {
    finalRaw = hsvDenom;
    out.confidence = min(0.89f, hsvScore + 0.38f);
    out.source = "onchip_hsv";
  }

  formatMoneyText(finalRaw, out.denom, out.tts, out.ttsVi);
  out.ok = (out.denom != "none");
  out.inferMs = millis() - t0;

  g_lastMoney = out;

  if (pushUart) {
    if (out.ok) {
      VisionResult vres;
      vres.hazardLevel = 0;
      vres.direction = "NONE";
      vres.action = "GO";
      vres.label = "vnd_" + out.denom;
      vres.tts = out.tts;
      vres.updatedMs = millis();
      vres.fromServer = false;
      g_lastVision = vres;
      sendVisionToRobot(vres);
    }
    String mLine = String("$MONEY,") + out.denom + "\n";
    RobotUart.print(mLine);
    sendUdpLine(mLine);
  }

  Serial.printf("[MONEY] ok=%d denom=%s conf=%.2f src=%s (EI:%s@%.2f HSV:%s@%.2f skin=%.2f) %ums\n",
                out.ok ? 1 : 0, out.denom.c_str(), out.confidence, out.source.c_str(),
                out.eiLabel.c_str(), out.eiConf, out.hsvHint.c_str(), out.hsvScore,
                skinRatio, out.inferMs);
  return out;
}

// ============================================================================
// Gui frame JPEG len May chu Xiaozhi AI / Vision Server
// ============================================================================
static bool pushFrameToVisionServer(const camera_fb_t *fb) {
  if (!fb || WiFi.status() != WL_CONNECTED) {
    return false;
  }
  // Skip default placeholder PC server URL so loop() never blocks 1.5s on TCP timeout
  if (String(VISION_SERVER_URL).indexOf("192.168.1.100") >= 0) {
    return false;
  }

  static uint32_t s_serverBackoffUntilMs = 0;
  if (millis() < s_serverBackoffUntilMs) {
    return false;
  }

  HTTPClient http;
  http.setConnectTimeout(250);
  http.setTimeout(500);
  if (!http.begin(VISION_SERVER_URL)) {
    return false;
  }
  http.addHeader("Content-Type", "image/jpeg");

  int code = http.POST(fb->buf, fb->len);
  if (code != 200) {
    http.end();
    s_serverBackoffUntilMs = millis() + 15000;
    return false;
  }

  String body = http.getString();
  http.end();

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, body);
  if (err) {
    return false;
  }

  VisionResult res;
  res.hazardLevel = doc["hazard"] | 0;
  res.direction = doc["dir"] | "NONE";
  res.action = doc["action"] | "GO";
  res.label = doc["label"] | "clear";
  res.tts = doc["tts"] | "";
  res.updatedMs = millis();
  res.fromServer = true;

  g_lastVision = res;
  sendVisionToRobot(res);
  return true;
}

// ============================================================================
// Web Server (Port 80: /, /capture, /last.jpg, /money, /status, /flash)
// Snapshot-only mode (khong chay stream :81 de giam nong & xu ly anh on dinh)
// ============================================================================
static void handleRoot() {
  String modeTxt = g_apFallbackActive
      ? String(F("AP: RobotDog-VisionCam (192.168.4.1)"))
      : (String(F("WiFi: ")) + WiFi.SSID() + F(" · ") + WiFi.localIP().toString());
  String html = F("<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                  "<title>ESP32-CAM Money AI — dogrobot.local</title>"
                  "<style>*{box-sizing:border-box}body{background:#0b1120;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;margin:0;padding:12px}"
                  ".wrap{max-width:680px;margin:auto}.hdr{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:10px}"
                  ".badge{background:#1e293b;border:1px solid #334155;border-radius:999px;padding:4px 10px;font-size:.8rem;color:#38bdf8}"
                  ".stage{position:relative;width:100%;max-width:560px;margin:0 auto 10px;background:#020617;border:2px solid #38bdf8;border-radius:12px;overflow:hidden}"
                  ".stage img{display:block;width:100%;height:auto;min-height:210px;object-fit:contain}"
                  ".stage canvas{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}"
                  ".ctrls{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px;margin-bottom:10px}"
                  "button{padding:11px 12px;border-radius:10px;border:none;background:#38bdf8;color:#0f172a;font-weight:700;font-size:.92rem;cursor:pointer}"
                  "button.ok{background:#22c55e}button.sec{background:#334155;color:#f1f5f9}button.warn{background:#f59e0b;color:#0f172a}button.on{outline:2px solid #fff}"
                  ".res{background:#111827;border:2px solid #334155;border-radius:12px;padding:14px;margin-bottom:10px;text-align:center}"
                  ".val{font-size:2rem;font-weight:900;color:#34d399;line-height:1.15}.sub{font-size:.88rem;color:#94a3b8;margin-top:6px}"
                  ".bar-bg{height:8px;background:#1e293b;border-radius:99px;overflow:hidden;margin:10px 0 4px}.bar-fg{height:100%;width:0%;background:#22c55e;transition:width .2s}"
                  ".grid2{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:10px;text-align:left}"
                  ".kpi{background:#0f172a;border:1px solid #1e293b;border-radius:8px;padding:8px 10px;font-size:.82rem}"
                  ".kpi b{display:block;color:#e2e8f0;font-size:.95rem;margin-top:2px}"
                  ".card{background:#1e293b;border-radius:10px;padding:12px;margin-bottom:10px}"
                  "ul{margin:6px 0 0;padding-left:18px;font-size:.84rem;color:#cbd5e1}li{margin:3px 0}"
                  "input,select{width:100%;padding:9px;margin:5px 0 9px;border-radius:6px;border:1px solid #475569;background:#0f172a;color:#f1f5f9}"
                  "summary{cursor:pointer;font-weight:700;color:#38bdf8}</style></head><body><div class='wrap'>"
                  "<div class='hdr'><h3 style='margin:0'>Nhận Diện Tiền Việt Nam (Chụp &amp; Xử Lý)</h3><span class='badge'>");
  html += modeTxt + F("</span></div>"
                  "<div class='stage'><img id='camImg' alt='Bam Chup Anh de lay khung hinh...'/><canvas id='ov'></canvas></div>"
                  "<div class='ctrls'>"
                  "<button class='ok' onclick='scanMoney()'>Chụp &amp; Nhận Diện Tiền</button>"
                  "<button onclick='snapOnce()'>Chụp 1 Ảnh Mới</button>"
                  "<button id='btnAuto' class='sec' onclick='toggleAuto()'>Tự chụp &amp; quét: TẮT</button>"
                  "<button class='sec' onclick='toggleFlash()'>Bật / Tắt Flash</button>"
                  "</div>"
                  "<div id='resBox' class='res'>"
                  "<div id='mVal' class='val'>Sẵn sàng chụp &amp; xử lý</div>"
                  "<div id='mSub' class='sub'>Đặt tờ tiền vào khung vuông giữa màn hình (15–25cm), bấm Chụp &amp; Nhận Diện Tiền</div>"
                  "<div class='bar-bg'><div id='mBar' class='bar-fg'></div></div>"
                  "<div class='grid2'>"
                  "<div class='kpi'>Edge Impulse FOMO (1k–100k)<b id='kEi'>--</b></div>"
                  "<div class='kpi'>Màu HSV On-Chip (200k/500k)<b id='kHsv'>--</b></div>"
                  "</div></div>"
                  "<div class='card'><b>Lịch sử quét gần nhất</b><ul id='hist'><li>Chưa có lượt quét nào</li></ul></div>"
                  "<details class='card'><summary>Cài đặt Wi-Fi (dogrobot.local) &amp; Thông số kỹ thuật</summary>"
                  "<div style='margin-top:10px'><button class='sec' type='button' onclick='scanWifi()'>Quét Wi-Fi xung quanh</button>"
                  "<select id='wfList' onchange=\"if(this.value)document.getElementById('ssid').value=this.value\"><option value=''>-- Chọn Wi-Fi --</option></select>"
                  "<label>Tên Wi-Fi (SSID):</label><input id='ssid' placeholder='Nhập tên Wi-Fi' value='");
  html += g_savedSsid + F("'>"
                  "<label>Mật khẩu Wi-Fi:</label><input id='pass' type='password' placeholder='Bỏ trống nếu không có mật khẩu'>"
                  "<button class='ok' type='button' onclick='saveWifi()'>Lưu &amp; Kết nối Wi-Fi</button> "
                  "<button class='warn' type='button' onclick='clearWifi()'>Xóa Wi-Fi / Phát AP</button>"
                  "<div id='wfMsg' style='font-size:.86rem;color:#38bdf8;margin:6px 0'></div>"
                  "<pre id='st' style='background:#0f172a;padding:10px;border-radius:8px;overflow:auto;font-size:.78rem'></pre></div></details>"
                  "</div><script>"
                  "let autoOn=false,voiceOn=true,flashOn=false,busy=false,timer=null,lastSpoken='',lastSpokenAt=0;"
                  "const histArr=[];"
                  "function snapOnce(){document.getElementById('camImg').src='/capture?t='+Date.now();}"
                  "snapOnce();"
                  "function drawOverlay(j){const img=document.getElementById('camImg'),cvs=document.getElementById('ov');"
                  "const w=img.clientWidth||320,h=img.clientHeight||240;if(!w||!h)return;"
                  "if(cvs.width!==w||cvs.height!==h){cvs.width=w;cvs.height=h;}"
                  "const ctx=cvs.getContext('2d');ctx.clearRect(0,0,w,h);"
                  "const cw=(240/320)*w,cx=(40/320)*w;"
                  "ctx.setLineDash([6,4]);ctx.strokeStyle='rgba(56,189,248,0.55)';ctx.lineWidth=1.5;ctx.strokeRect(cx,2,cw,h-4);ctx.setLineDash([]);"
                  "if(j&&j.ok&&j.box_w>0&&j.box_h>0){"
                  "const rx=cx+(j.box_x/96)*cw,ry=(j.box_y/96)*h,rw=(j.box_w/96)*cw,rh=(j.box_h/96)*h;"
                  "ctx.strokeStyle='#22c55e';ctx.lineWidth=3;ctx.strokeRect(rx,ry,rw,rh);"
                  "ctx.fillStyle='#22c55e';ctx.font='bold 14px sans-serif';"
                  "ctx.fillText(Number(j.denom).toLocaleString('vi-VN')+'d ('+Math.round(j.confidence*100)+'%)',rx,Math.max(16,ry-4));}}"
                  "function speakVi(t){}"
                  "async function scanMoney(){if(busy)return;busy=true;const val=document.getElementById('mVal'),sub=document.getElementById('mSub'),bar=document.getElementById('mBar'),box=document.getElementById('resBox');"
                  "try{const r=await fetch('/money');const j=await r.json();"
                  "const img=document.getElementById('camImg');img.onload=()=>drawOverlay(j);img.src='/last.jpg?t='+Date.now();"
                  "document.getElementById('kEi').innerText=(j.ei_label||'--')+' ('+Math.round((j.ei_conf||0)*100)+'%)';"
                  "document.getElementById('kHsv').innerText=(j.hsv_hint||'--')+' ('+Math.round((j.hsv_score||0)*100)+'%)';"
                  "const pct=Math.round((j.confidence||0)*100);bar.style.width=pct+'%';"
                  "drawOverlay(j);"
                  "if(j.ok){box.style.borderColor='#22c55e';val.style.color='#34d399';bar.style.background='#22c55e';"
                  "val.innerText=Number(j.denom).toLocaleString('vi-VN')+' VNĐ';"
                  "sub.innerText='Tờ '+j.tts_vi+' · '+pct+'% · Nguồn: '+j.source+' · '+j.infer_ms+' ms';"
                  "speakVi('Tờ '+j.tts_vi);"
                  "histArr.unshift(new Date().toLocaleTimeString()+' — '+Number(j.denom).toLocaleString('vi-VN')+'đ ('+pct+'%, '+j.source+', '+j.infer_ms+'ms)');"
                  "if(histArr.length>5)histArr.pop();"
                  "document.getElementById('hist').innerHTML=histArr.map(x=>'<li>'+x+'</li>').join('');"
                  "}else{box.style.borderColor='#f59e0b';val.style.color='#fbbf24';bar.style.background='#f59e0b';"
                  "val.innerText='Chưa nhận ra tờ tiền';sub.innerText=(j.tts_vi||'')+' · '+j.infer_ms+' ms';}}"
                  "catch(e){val.innerText='Lỗi kết nối';sub.innerText=e.message;}finally{busy=false;}}"
                  "function toggleAuto(){autoOn=!autoOn;const b=document.getElementById('btnAuto');clearInterval(timer);"
                  "if(autoOn){b.innerText='Tự chụp & quét: BẬT';b.className='ok on';scanMoney();timer=setInterval(scanMoney,1400);}"
                  "else{b.innerText='Tự chụp & quét: TẮT';b.className='sec';}}"
                  "function toggleVoice(){}"
                  "async function toggleFlash(){flashOn=!flashOn;await fetch('/flash?on='+(flashOn?1:0));}"
                  "async function scanWifi(){const m=document.getElementById('wfMsg');m.innerText='Đang quét Wi-Fi...';"
                  "try{const r=await fetch('/wifi/scan');const arr=await r.json();const sel=document.getElementById('wfList');"
                  "sel.innerHTML='<option value=\"\">-- Chọn Wi-Fi ('+arr.length+' mạng) --</option>';"
                  "arr.forEach(w=>{const o=document.createElement('option');o.value=w.ssid;o.text=w.ssid+' ('+w.rssi+' dBm)';sel.appendChild(o);});"
                  "m.innerText='Đã quét xong! Chọn mạng rồi nhập mật khẩu.';}catch(e){m.innerText='Lỗi quét: '+e.message;}}"
                  "async function saveWifi(){const s=document.getElementById('ssid').value.trim(),p=document.getElementById('pass').value,m=document.getElementById('wfMsg');"
                  "if(!s){m.innerText='Vui lòng nhập tên Wi-Fi!';return;}"
                  "m.innerText='Đang lưu và kết nối '+s+'... Sau 8 giây mở http://dogrobot.local/';"
                  "await fetch('/wifi/save?ssid='+encodeURIComponent(s)+'&pass='+encodeURIComponent(p));}"
                  "async function clearWifi(){document.getElementById('wfMsg').innerText='Đang xóa Wi-Fi, chuyển về AP RobotDog-VisionCam...';await fetch('/wifi/clear');}"
                  "setInterval(()=>{if(!autoOn)fetch('/status').then(r=>r.text()).then(t=>document.getElementById('st').innerText=t).catch(()=>{});},2500);"
                  "</script></body></html>");
  webServer.send(200, "text/html", html);
}

static void handleCapture() {
  if (!g_cameraOk) {
    webServer.send(503, "text/plain", "Camera not ready");
    return;
  }
  g_lastSnapHttpMs = millis();
  camera_fb_t *fb = grabFreshFrame();
  if (!fb) {
    webServer.send(500, "text/plain", "Capture failed");
    return;
  }
  cacheLatestJpeg(fb->buf, fb->len);
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  webServer.send_P(200, "image/jpeg", reinterpret_cast<const char *>(fb->buf), fb->len);
  esp_camera_fb_return(fb);
}

static void handleLastJpeg() {
  if (g_workJpgBuf && g_lastJpgLen > 0) {
    size_t len = 0;
    portENTER_CRITICAL(&g_jpgMux);
    len = g_lastJpgLen;
    if (len > 0 && len <= 40960) memcpy(g_workJpgBuf, g_lastJpgBuf, len);
    portEXIT_CRITICAL(&g_jpgMux);
    if (len > 0) {
      webServer.sendHeader("Access-Control-Allow-Origin", "*");
      webServer.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
      webServer.send_P(200, "image/jpeg", reinterpret_cast<const char *>(g_workJpgBuf), len);
      return;
    }
  }
  handleCapture();
}

static void handleStatus() {
  JsonDocument doc;
  doc["camera_ok"] = g_cameraOk;
  doc["sensor"] = "OV3660";
  doc["mdns"] = "http://dogrobot.local/";
  doc["wifi_mode"] = g_apFallbackActive ? "AP" : "STA";
  doc["ssid"] = g_apFallbackActive ? "RobotDog-VisionCam" : WiFi.SSID();
  doc["ip"] = g_apFallbackActive ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  doc["rssi"] = WiFi.RSSI();
  doc["flash"] = g_flashOn;
  doc["money_mode"] = g_moneyMode;
  doc["free_psram"] = ESP.getFreePsram();
  doc["hazard"] = g_lastVision.hazardLevel;
  doc["dir"] = g_lastVision.direction;
  doc["action"] = g_lastVision.action;
  doc["label"] = g_lastVision.label;
  doc["tts"] = g_lastVision.tts;
  doc["from_server"] = g_lastVision.fromServer;
  doc["money_denom"] = g_lastMoney.denom;
  doc["money_conf"] = g_lastMoney.confidence;
  doc["money_src"] = g_lastMoney.source;
  String out;
  serializeJsonPretty(doc, out);
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.send(200, "application/json", out);
}

static void handleMoney() {
  g_lastMoneyHttpMs = millis();
  MoneyResult r = detectMoneyOnChip(true);
  JsonDocument doc;
  doc["ok"] = r.ok;
  doc["denom"] = r.denom;
  doc["confidence"] = r.confidence;
  doc["source"] = r.source;
  doc["ei_label"] = r.eiLabel;
  doc["ei_conf"] = r.eiConf;
  doc["box_x"] = r.boxX;
  doc["box_y"] = r.boxY;
  doc["box_w"] = r.boxW;
  doc["box_h"] = r.boxH;
  doc["hsv_hint"] = r.hsvHint;
  doc["hsv_score"] = r.hsvScore;
  doc["tts"] = r.tts;
  doc["tts_vi"] = r.ttsVi;
  doc["infer_ms"] = r.inferMs;
  String out;
  serializeJsonPretty(doc, out);
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.send(200, "application/json", out);
}

static void handleMode() {
  if (webServer.hasArg("m")) {
    String m = webServer.arg("m");
    g_moneyMode = (m == "money" || m == "1");
  }
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.send(200, "text/plain", g_moneyMode ? "money" : "guide");
}

static void handleFlash() {
  if (webServer.hasArg("on")) {
    g_flashOn = (webServer.arg("on") == "1");
    digitalWrite(FLASH_LED_GPIO, g_flashOn ? HIGH : LOW);
  }
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.send(200, "text/plain", g_flashOn ? "ON" : "OFF");
}

static void handleWifiScan() {
  int n = WiFi.scanNetworks();
  JsonDocument doc;
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < n && i < 20; ++i) {
    String ss = WiFi.SSID(i);
    if (ss.length() == 0) continue;
    JsonObject obj = arr.add<JsonObject>();
    obj["ssid"] = ss;
    obj["rssi"] = WiFi.RSSI(i);
  }
  WiFi.scanDelete();
  String out;
  serializeJson(doc, out);
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.send(200, "application/json", out);
}

static void saveWifiCreds(const String &ssid, const String &pass) {
  camPrefs.begin("camwifi", false);
  camPrefs.putString("ssid", ssid);
  camPrefs.putString("pass", pass);
  camPrefs.end();
  g_savedSsid = ssid;
  g_savedPass = pass;
}

static void handleWifiSave() {
  String ssid = webServer.arg("ssid");
  String pass = webServer.arg("pass");
  ssid.trim();
  if (ssid.length() == 0) {
    webServer.send(400, "text/plain", "Missing ssid");
    return;
  }
  saveWifiCreds(ssid, pass);
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.send(200, "text/plain", "Saved! Rebooting to connect...");
  delay(500);
  ESP.restart();
}

static void handleWifiClear() {
  saveWifiCreds("", "");
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.send(200, "text/plain", "Cleared! Rebooting into AP mode...");
  delay(500);
  ESP.restart();
}

// ============================================================================
// mDNS (dogrobot.local) + WiFi Setup (Saved Router -> RobotDog AP -> SoftAP)
// ============================================================================
static void startMdnsService() {
  MDNS.end();
  if (MDNS.begin("dogrobot")) {
    MDNS.addService("http", "tcp", 80);
    Serial.println(F("[mDNS] http://dogrobot.local/ ready (stream :81/stream)"));
  } else {
    Serial.println(F("[mDNS] Failed to start"));
  }
}

static void startFallbackAP() {
  if (g_apFallbackActive) return;
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP("RobotDog-VisionCam", "12345678");
  IPAddress apIp = WiFi.softAPIP();
  dnsServer.start(53, "*", apIp);
  g_apFallbackActive = true;
  startMdnsService();
  Serial.printf("[WiFi] Fallback AP 'RobotDog-VisionCam' (pass 12345678) -> http://%s/ or http://dogrobot.local/\n",
                apIp.toString().c_str());
}

static void setupWiFi() {
  camPrefs.begin("camwifi", false);
  g_savedSsid = camPrefs.getString("ssid", "");
  g_savedPass = camPrefs.getString("pass", "");
  camPrefs.end();

  if (g_savedSsid.length() == 0 && String(WIFI_STA_SSID) != "TEN_WIFI_CO_INTERNET") {
    g_savedSsid = WIFI_STA_SSID;
    g_savedPass = WIFI_STA_PASS;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname("dogrobot");
  WiFi.setSleep(false);

  const char *candSsid[3] = {g_savedSsid.c_str(), WIFI_STA_SSID, WIFI_ALT_SSID};
  const char *candPass[3] = {g_savedPass.c_str(), WIFI_STA_PASS, WIFI_ALT_PASS};
  int chosen = -1;
  int32_t bestRssi = -999;
  int nScan = WiFi.scanNetworks(false, false, false, 180);
  for (int i = 0; i < nScan; ++i) {
    String s = WiFi.SSID(i);
    for (int j = 0; j < 3; ++j) {
      if (candSsid[j] && candSsid[j][0] != '\0' && s == candSsid[j] && WiFi.RSSI(i) > bestRssi) {
        bestRssi = WiFi.RSSI(i);
        chosen = j;
      }
    }
  }
  WiFi.scanDelete();
  if (chosen < 0 && g_savedSsid.length() > 0) chosen = 0;

  if (chosen >= 0) {
    Serial.printf("[WiFi] Connecting to %s...\n", candSsid[chosen]);
    WiFi.begin(candSsid[chosen], candPass[chosen]);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8500) {
      delay(250);
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.printf("[WiFi] Trying Robot AP %s...\n", ROBOT_AP_SSID);
    WiFi.begin(ROBOT_AP_SSID, ROBOT_AP_PASS);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 7500) {
      delay(250);
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    g_apFallbackActive = false;
    Serial.printf("[WiFi] Connected to %s! IP: %s\n",
                  WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
    startMdnsService();
  } else {
    startFallbackAP();
  }
}

static void handleTextCommand(const String &cmd) {
  if (cmd == "FLASH:1") {
    g_flashOn = true;
    digitalWrite(FLASH_LED_GPIO, HIGH);
  } else if (cmd == "FLASH:0") {
    g_flashOn = false;
    digitalWrite(FLASH_LED_GPIO, LOW);
  } else if (cmd == "MONEY:1") {
    g_moneyMode = true;
  } else if (cmd == "MONEY:0") {
    g_moneyMode = false;
  } else if (cmd == "MONEY:SCAN" || cmd == "MONEY" || cmd == "SCAN") {
    g_lastMoneyHttpMs = millis();
    detectMoneyOnChip(true);
  } else if (cmd == "PING") {
    RobotUart.println("$VIS_PONG");
    Serial.println(F("$VIS_PONG"));
  } else if (cmd == "STATUS") {
    Serial.printf("[STATUS] mode=%s ssid=%s ip=%s url=http://dogrobot.local/\n",
                  g_apFallbackActive ? "AP" : "STA",
                  g_apFallbackActive ? "RobotDog-VisionCam" : WiFi.SSID().c_str(),
                  g_apFallbackActive ? WiFi.softAPIP().toString().c_str() : WiFi.localIP().toString().c_str());
  } else if (cmd.startsWith("WIFI:")) {
    String arg = cmd.substring(5);
    if (arg == "CLEAR") {
      saveWifiCreds("", "");
      Serial.println(F("[WiFi] Cleared saved WiFi. Rebooting..."));
      delay(300);
      ESP.restart();
    }
    int comma = arg.indexOf(',');
    String ssid = (comma >= 0) ? arg.substring(0, comma) : arg;
    String pass = (comma >= 0) ? arg.substring(comma + 1) : "";
    ssid.trim();
    if (ssid.length() > 0) {
      saveWifiCreds(ssid, pass);
      Serial.printf("[WiFi] Saved '%s'. Rebooting to connect...\n", ssid.c_str());
      delay(300);
      ESP.restart();
    }
  }
}

static void pollLineStream(Stream &io, String &buf) {
  while (io.available() > 0) {
    char c = static_cast<char>(io.read());
    if (c == '\n' || c == '\r') {
      buf.trim();
      if (buf.length() > 0) {
        handleTextCommand(buf);
      }
      buf = "";
    } else if (buf.length() < 80) {
      buf += c;
    }
  }
}

static String g_usbRxLine;

static void processUartFromRobot() {
  pollLineStream(RobotUart, g_uartRxLine);
  pollLineStream(Serial, g_usbRxLine);
  int pktSize = camUdp.parsePacket();
  if (pktSize > 0) {
    String ucmd;
    while (camUdp.available() > 0) {
      char c = static_cast<char>(camUdp.read());
      if (c != '\n' && c != '\r' && ucmd.length() < 80) ucmd += c;
    }
    ucmd.trim();
    if (ucmd.length() > 0) handleTextCommand(ucmd);
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Giam nguy co reset gia khi bat WiFi
  Serial.begin(115200);
  RobotUart.begin(CAM_UART_BAUD, SERIAL_8N1, CAM_UART_RX_PIN, CAM_UART_TX_PIN);

  pinMode(FLASH_LED_GPIO, OUTPUT);
  digitalWrite(FLASH_LED_GPIO, LOW);

  g_cameraOk = initCameraOV3660();
  setupWiFi();
  camUdp.begin(CAM_UDP_CMD_PORT);

  webServer.on("/", HTTP_GET, handleRoot);
  webServer.on("/capture", HTTP_GET, handleCapture);
  webServer.on("/last.jpg", HTTP_GET, handleLastJpeg);
  webServer.on("/status", HTTP_GET, handleStatus);
  webServer.on("/flash", HTTP_GET, handleFlash);
  webServer.on("/money", HTTP_GET, handleMoney);
  webServer.on("/mode", HTTP_GET, handleMode);
  webServer.on("/wifi/scan", HTTP_GET, handleWifiScan);
  webServer.on("/wifi/save", HTTP_GET, handleWifiSave);
  webServer.on("/wifi/clear", HTTP_GET, handleWifiClear);
  webServer.onNotFound(handleRoot);
  webServer.begin();

  if (g_cameraOk) {
    Serial.println(F("[EI] Running startup self-test inference (Snapshot mode, Stream :81 OFF)..."));
    detectMoneyOnChip(false);
  }
  Serial.println(F("[ESP32-CAM] Vision node ready."));
}

void loop() {
  if (g_apFallbackActive) {
    dnsServer.processNextRequest();
  } else if (WiFi.status() != WL_CONNECTED) {
    if (g_staLostSinceMs == 0) {
      g_staLostSinceMs = millis();
      WiFi.reconnect();
    } else if (millis() - g_staLostSinceMs > 20000) {
      Serial.println(F("[WiFi] Lost WiFi >20s -> switching to fallback AP RobotDog-VisionCam"));
      startFallbackAP();
    }
  } else {
    g_staLostSinceMs = 0;
  }

  webServer.handleClient();
  processUartFromRobot();

  uint32_t now = millis();
  bool dashboardScanning = ((g_lastMoneyHttpMs > 0) && (now - g_lastMoneyHttpMs < 3500)) ||
                           ((g_lastSnapHttpMs > 0) && (now - g_lastSnapHttpMs < 1800));
  if (g_cameraOk && !dashboardScanning) {
    if (g_moneyMode) {
      if (now - g_lastMoneyAutoMs >= 1100) {
        g_lastMoneyAutoMs = now;
        detectMoneyOnChip(true);
      }
    } else {
      bool dueAi = (now - g_lastAiPostMs >= AI_UPLOAD_INTERVAL_MS);
      bool dueEdge = (now - g_lastEdgeMs >= EDGE_FALLBACK_INTERVAL_MS);

      if (dueAi || dueEdge) {
        if (g_workJpgBuf && g_lastJpgLen > 0 && (now - g_lastStreamFrameMs < 1500)) {
          if (dueEdge) {
            g_lastEdgeMs = now;
            size_t len = 0;
            portENTER_CRITICAL(&g_jpgMux);
            len = g_lastJpgLen;
            if (len > 0 && len <= 40960) memcpy(g_workJpgBuf, g_lastJpgBuf, len);
            portEXIT_CRITICAL(&g_jpgMux);
            if (len > 0) analyzeJpegEdgeOffline(g_workJpgBuf, len, 320, 240);
          }
        } else {
          camera_fb_t *fb = esp_camera_fb_get();
          if (fb) {
            cacheLatestJpeg(fb->buf, fb->len);
            bool serverOk = false;
            if (dueAi) {
              g_lastAiPostMs = now;
              serverOk = pushFrameToVisionServer(fb);
            }
            if (!serverOk && dueEdge) {
              g_lastEdgeMs = now;
              size_t len = fb->len;
              int fw = static_cast<int>(fb->width);
              int fh = static_cast<int>(fb->height);
              if (g_workJpgBuf && len <= 40960) {
                memcpy(g_workJpgBuf, fb->buf, len);
                esp_camera_fb_return(fb);
                analyzeJpegEdgeOffline(g_workJpgBuf, len, fw, fh);
              } else {
                esp_camera_fb_return(fb);
              }
            } else {
              esp_camera_fb_return(fb);
            }
          }
        }
      }
    }
  }

  if (now - g_lastHeartbeatMs >= UART_HEARTBEAT_MS) {
    g_lastHeartbeatMs = now;
    char hb[64];
    snprintf(hb, sizeof(hb), "$VIS_HB,%d,%s\n", g_cameraOk ? 1 : 0,
             (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString().c_str() : "AP");
    RobotUart.print(hb);
    sendUdpLine(String(hb));
  }
}

