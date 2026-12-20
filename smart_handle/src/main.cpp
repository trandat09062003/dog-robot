#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <driver/i2s.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#include "EspNowProtocol.h"
#include "HandleConfig.h"

// ============================================================================
// Minimal PCF8574 LCD 1602 I2C Driver (zero external library dependencies)
// ============================================================================
class Lcd1602 {
public:
  bool begin(TwoWire &w) {
    _wire = &w;
    for (uint8_t addr : {0x27, 0x3F}) {
      _wire->beginTransmission(addr);
      if (_wire->endTransmission() == 0) {
        _addr = addr;
        _found = true;
        break;
      }
    }
    if (!_found) return false;
    delay(50);
    write4(0x30, 0); delay(5);
    write4(0x30, 0); delayMicroseconds(150);
    write4(0x30, 0);
    write4(0x20, 0); // 4-bit mode
    cmd(0x28);       // 2 lines, 5x8
    cmd(0x0C);       // Display ON, cursor OFF
    cmd(0x06);       // Increment cursor
    clear();
    return true;
  }
  bool isFound() const { return _found; }
  uint8_t getAddr() const { return _addr; }
  void clear() { cmd(0x01); delay(2); }
  void printLine(uint8_t row, const String &s) {
    if (!_found) return;
    cmd(row == 0 ? 0x80 : 0xC0);
    for (uint8_t i = 0; i < 16; ++i) {
      uint8_t ch = (i < s.length()) ? static_cast<uint8_t>(s[i]) : ' ';
      data(ch);
    }
  }
private:
  TwoWire *_wire = nullptr;
  uint8_t _addr = 0x27;
  bool _found = false;
  void writeByte(uint8_t b) {
    _wire->beginTransmission(_addr);
    _wire->write(b | 0x08); // Backlight ON
    _wire->endTransmission();
  }
  void write4(uint8_t nibble, uint8_t rs) {
    uint8_t b = (nibble & 0xF0) | rs;
    writeByte(b | 0x04);
    delayMicroseconds(1);
    writeByte(b & ~0x04);
    delayMicroseconds(50);
  }
  void cmd(uint8_t c) { write4(c & 0xF0, 0); write4((c << 4) & 0xF0, 0); }
  void data(uint8_t d) { write4(d & 0xF0, 1); write4((d << 4) & 0xF0, 1); }
};

// Handle currently uses 1 Joystick + 4 Buttons + INMP441 Mic (no MAX98357A / Vib / Buzzer)
#define ENABLE_HANDLE_AMP 0
#define ENABLE_HANDLE_HAPTICS 0

static Lcd1602 g_lcd;
static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static bool g_paired = false;
static bool g_failsafe = false;
static uint8_t g_robotMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint32_t g_lastRxMs = 0;
static uint32_t g_lastTxMs = 0;
static uint32_t g_lastLcdMs = 0;
static uint32_t g_txSeq = 0;

static RobotToHandlePacket g_robotTelem{};
static uint8_t g_opMode = OP_GUIDE_AUTO;
static uint8_t g_speedScale = 100;
static uint8_t g_handleBatPct = 100;

static bool g_sosActive = false;
static uint32_t g_sosPressStartMs = 0;
static int g_btnAActiveLevel = LOW;
static bool g_micReady = false;
static bool g_ampReady = false;
static float g_micRms = 0.0f;
static float g_micPeak = 0.0f;
static int32_t g_micMinRaw = 0;
static int32_t g_micMaxRaw = 0;
static size_t g_micNonZero = 0;
static bool g_micVoice = false;
static uint32_t g_lastMicPollMs = 0;

static constexpr uint32_t WAV_SAMPLE_RATE = 16000;
static constexpr size_t WAV_MAX_SAMPLES = 48000; // Up to 3.0s Hold-to-Talk @ 16kHz 16-bit mono
static uint8_t *g_wavBuf = nullptr;
static bool g_recActive = false;
static bool g_recReady = false;
static size_t g_recCount = 0;
static uint32_t g_recSeq = 0;
static float g_dcOffset = 0.0f;
static bool g_dcInit = false;
static WebServer g_web(80);
static bool g_webStarted = false;

static void writeLe32(uint8_t *p, uint32_t v) {
  p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
}
static void writeLe16(uint8_t *p, uint16_t v) {
  p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF;
}

static void finalizeWavHeader(size_t sampleCount) {
  if (!g_wavBuf) return;
  uint32_t dataBytes = static_cast<uint32_t>(sampleCount * sizeof(int16_t));
  memcpy(g_wavBuf + 0, "RIFF", 4);
  writeLe32(g_wavBuf + 4, 36 + dataBytes);
  memcpy(g_wavBuf + 8, "WAVEfmt ", 8);
  writeLe32(g_wavBuf + 16, 16);
  writeLe16(g_wavBuf + 20, 1); // PCM
  writeLe16(g_wavBuf + 22, 1); // Mono
  writeLe32(g_wavBuf + 24, WAV_SAMPLE_RATE);
  writeLe32(g_wavBuf + 28, WAV_SAMPLE_RATE * 2);
  writeLe16(g_wavBuf + 32, 2);
  writeLe16(g_wavBuf + 34, 16);
  memcpy(g_wavBuf + 36, "data", 4);
  writeLe32(g_wavBuf + 40, dataBytes);
}

static void normalizeWavBuffer(size_t sampleCount) {
  if (!g_wavBuf || sampleCount < 16) return;
  int16_t *pcm = reinterpret_cast<int16_t *>(g_wavBuf + 44);
  int64_t sum = 0;
  for (size_t i = 0; i < sampleCount; ++i) sum += pcm[i];
  float mean = static_cast<float>(sum) / static_cast<float>(sampleCount);
  float maxAbs = 0.0f;
  for (size_t i = 0; i < sampleCount; ++i) {
    float v = static_cast<float>(pcm[i]) - mean;
    float a = fabsf(v);
    if (a > maxAbs) maxAbs = a;
  }
  float gain = (maxAbs > 80.0f) ? (22000.0f / maxAbs) : 1.0f;
  if (gain > 20.0f) gain = 20.0f;
  if (gain < 1.0f) gain = 1.0f;
  for (size_t i = 0; i < sampleCount; ++i) {
    float v = (static_cast<float>(pcm[i]) - mean) * gain;
    if (v > 32767.0f) v = 32767.0f;
    if (v < -32768.0f) v = -32768.0f;
    pcm[i] = static_cast<int16_t>(v);
  }
}

static void startWavRecord() {
  if (!g_micReady) return;
  if (!g_wavBuf) {
    g_wavBuf = static_cast<uint8_t *>(malloc(44 + WAV_MAX_SAMPLES * sizeof(int16_t)));
  }
  if (!g_wavBuf) {
    Serial.println(F("[WARN] WAV buffer alloc failed (out of heap)"));
    return;
  }
  i2s_zero_dma_buffer(I2S_NUM_0);
  g_dcOffset = 0.0f;
  g_dcInit = false;
  g_recCount = 0;
  g_recActive = true;
  g_recReady = false;
  g_micRms = 0.0f;
  g_micPeak = 0.0f;
  Serial.println(F("[MIC WAV] Hold start -> recording INMP441..."));
}

static void stopWavRecord() {
  if (!g_recActive) return;
  g_recActive = false;
  g_micRms = 0.0f;
  g_micPeak = 0.0f;
  g_micVoice = false;
  normalizeWavBuffer(g_recCount);
  finalizeWavHeader(g_recCount);
  g_recReady = (g_recCount > 800);
  g_recSeq++;
  Serial.printf("[MIC WAV] Released -> ready=%d samples=%u (%.2fs) seq=%lu\n",
                g_recReady ? 1 : 0, static_cast<unsigned>(g_recCount),
                static_cast<float>(g_recCount) / 16000.0f,
                static_cast<unsigned long>(g_recSeq));
}

static void setupHandleWeb() {
  if (g_webStarted) return;
  g_web.on("/status", HTTP_GET, []() {
    String json = "{";
    json += "\"ok\":true,";
    json += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
    json += "\"recording\":" + String(g_recActive ? "true" : "false") + ",";
    json += "\"ready\":" + String(g_recReady ? "true" : "false") + ",";
    json += "\"recSeq\":" + String(g_recSeq) + ",";
    json += "\"samples\":" + String(g_recCount) + ",";
    json += "\"sampleRate\":" + String(WAV_SAMPLE_RATE) + ",";
    json += "\"rms\":" + String(g_micRms, 1) + ",";
    json += "\"peak\":" + String(g_micPeak, 1);
    json += "}";
    g_web.sendHeader("Access-Control-Allow-Origin", "*");
    g_web.sendHeader("Cache-Control", "no-store");
    g_web.send(200, "application/json", json);
  });
  g_web.on("/rec", HTTP_GET, []() {
    startWavRecord();
    g_web.sendHeader("Access-Control-Allow-Origin", "*");
    g_web.sendHeader("Cache-Control", "no-store");
    g_web.send(200, "application/json", "{\"ok\":true,\"recording\":true}");
  });
  g_web.on("/rec_stop", HTTP_GET, []() {
    stopWavRecord();
    String json = "{\"ok\":true,\"ready\":" + String(g_recReady ? "true" : "false") +
                  ",\"samples\":" + String(g_recCount) +
                  ",\"recSeq\":" + String(g_recSeq) + "}";
    g_web.sendHeader("Access-Control-Allow-Origin", "*");
    g_web.sendHeader("Cache-Control", "no-store");
    g_web.send(200, "application/json", json);
  });
  g_web.on("/audio.wav", HTTP_GET, []() {
    g_web.sendHeader("Access-Control-Allow-Origin", "*");
    g_web.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    if (!g_recReady || !g_wavBuf || g_recCount == 0) {
      g_web.send(404, "text/plain", "No recording yet");
      return;
    }
    size_t totalBytes = 44 + g_recCount * sizeof(int16_t);
    g_web.send_P(200, "audio/wav", reinterpret_cast<const char *>(g_wavBuf), totalBytes);
  });
  g_web.begin();
  g_webStarted = true;
  Serial.printf("[HTTP] Handle Audio Server -> http://%s/audio.wav\n", WiFi.localIP().toString().c_str());
}

// ============================================================================
// I2S Audio Helpers (INMP441 on I2S_NUM_0, MAX98357A on I2S_NUM_1)
// ============================================================================
static void initAudio() {
  const i2s_config_t micCfg = {
      .mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX),
      .sample_rate = 16000,
      .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
      .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
      .communication_format = I2S_COMM_FORMAT_STAND_I2S,
      .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
      .dma_buf_count = 8,
      .dma_buf_len = 128,
      .use_apll = false};
  const i2s_pin_config_t micPins = {
      .bck_io_num = PIN_MIC_SCK,
      .ws_io_num = PIN_MIC_WS,
      .data_out_num = I2S_PIN_NO_CHANGE,
      .data_in_num = PIN_MIC_SD};
  if (i2s_driver_install(I2S_NUM_0, &micCfg, 0, nullptr) == ESP_OK &&
      i2s_set_pin(I2S_NUM_0, &micPins) == ESP_OK) {
    g_micReady = true;
  }

#if ENABLE_HANDLE_AMP
  const i2s_config_t ampCfg = {
      .mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX),
      .sample_rate = 16000,
      .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
      .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
      .communication_format = I2S_COMM_FORMAT_STAND_I2S,
      .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
      .dma_buf_count = 8,
      .dma_buf_len = 128,
      .use_apll = false,
      .tx_desc_auto_clear = true};
  const i2s_pin_config_t ampPins = {
      .bck_io_num = PIN_AMP_BCLK,
      .ws_io_num = PIN_AMP_LRC,
      .data_out_num = PIN_AMP_DIN,
      .data_in_num = I2S_PIN_NO_CHANGE};
  if (i2s_driver_install(I2S_NUM_1, &ampCfg, 0, nullptr) == ESP_OK &&
      i2s_set_pin(I2S_NUM_1, &ampPins) == ESP_OK) {
    g_ampReady = true;
  }
#endif
}

static void playAmpTone(float freqHz, uint16_t durationMs) {
#if !ENABLE_HANDLE_AMP
  (void)freqHz;
  (void)durationMs;
  return;
#else
  if (!g_ampReady) return;
  const int sampleRate = 16000;
  const int totalSamples = (sampleRate * durationMs) / 1000;
  int16_t buf[128];
  int sent = 0;
  while (sent < totalSamples) {
    int n = min(128, totalSamples - sent);
    for (int i = 0; i < n; ++i) {
      float t = static_cast<float>(sent + i) / static_cast<float>(sampleRate);
      buf[i] = static_cast<int16_t>(sinf(2.0f * PI * freqHz * t) * 5000.0f);
    }
    size_t bw = 0;
    i2s_write(I2S_NUM_1, buf, n * sizeof(int16_t), &bw, 20);
    sent += n;
  }
  i2s_zero_dma_buffer(I2S_NUM_1);
#endif
}

static void pollMic(bool blockingPrint = false) {
  if (!g_micReady) return;
  int32_t samples[128]; // interleaved L,R frames (64 stereo pairs)
  size_t bytesRead = 0;
  TickType_t waitTicks = blockingPrint ? pdMS_TO_TICKS(50) : 0;
  esp_err_t err = i2s_read(I2S_NUM_0, samples, sizeof(samples), &bytesRead, waitTicks);
  if (err != ESP_OK || bytesRead < 32) return;

  size_t pairs = (bytesRead / sizeof(int32_t)) / 2;
  int32_t valsL[64], valsR[64];
  size_t nzL = 0, nzR = 0;
  int64_t sumL = 0, sumR = 0;
  int32_t minL = 0x7fffffff, maxL = -0x7fffffff;
  int32_t minR = 0x7fffffff, maxR = -0x7fffffff;

  for (size_t i = 0; i < pairs; ++i) {
    int32_t l = samples[2 * i] >> 14;
    int32_t r = samples[2 * i + 1] >> 14;
    valsL[i] = l;
    valsR[i] = r;
    sumL += l;
    sumR += r;
    if (l != 0 && l != -1) nzL++;
    if (r != 0 && r != -1) nzR++;
    if (l < minL) minL = l;
    if (l > maxL) maxL = l;
    if (r < minR) minR = r;
    if (r > maxR) maxR = r;
  }

  // Pick whichever slot is active (GND -> Right/Left depending on WS polarity, 3V3 -> opposite)
  bool useR = (nzR > nzL);
  const int32_t *vals = useR ? valsR : valsL;
  double mean = static_cast<double>(useR ? sumR : sumL) / static_cast<double>(pairs);
  double sumSq = 0.0, peak = 0.0;
  for (size_t i = 0; i < pairs; ++i) {
    double ac = static_cast<double>(vals[i]) - mean;
    double absAc = (ac < 0.0) ? -ac : ac;
    if (absAc > peak) peak = absAc;
    sumSq += ac * ac;
  }
  float rms = sqrtf(static_cast<float>(sumSq / static_cast<double>(pairs)));
  float scaledRms = constrain(sqrtf(rms) * 3.8f, 0.0f, 100.0f);
  g_micRms = g_micRms * 0.25f + scaledRms * 0.75f;
  g_micPeak = constrain(sqrtf(static_cast<float>(peak)) * 3.2f, 0.0f, 100.0f);
  g_micMinRaw = useR ? minR : minL;
  g_micMaxRaw = useR ? maxR : maxL;
  g_micNonZero = useR ? nzR : nzL;
  g_micVoice = (g_micRms > 38.0f);

  if (g_recActive && g_wavBuf) {
    int16_t *pcm = reinterpret_cast<int16_t *>(g_wavBuf + 44);
    for (size_t i = 0; i < pairs && g_recCount < WAV_MAX_SAMPLES; ++i) {
      if (!g_dcInit) {
        g_dcOffset = static_cast<float>(vals[i]);
        g_dcInit = true;
      } else {
        g_dcOffset = g_dcOffset * 0.995f + static_cast<float>(vals[i]) * 0.005f;
      }
      float ac = (static_cast<float>(vals[i]) - g_dcOffset) * 4.0f;
      if (ac > 32767.0f) ac = 32767.0f;
      if (ac < -32768.0f) ac = -32768.0f;
      pcm[g_recCount++] = static_cast<int16_t>(ac);
    }
    if (g_recCount >= WAV_MAX_SAMPLES) {
      normalizeWavBuffer(g_recCount);
      finalizeWavHeader(g_recCount);
      g_recActive = false;
      g_recReady = true;
      g_micRms = 0.0f;
      g_micPeak = 0.0f;
      g_micVoice = false;
      g_recSeq++;
      Serial.printf("[MIC WAV] Ready seq=%lu (%u samples)\n",
                    static_cast<unsigned long>(g_recSeq), static_cast<unsigned>(g_recCount));
    }
  }

  if (blockingPrint) {
    Serial.printf("[MIC] slot=%s | L_nz=%u/%u(%ld..%ld) R_nz=%u/%u(%ld..%ld) | rms=%.1f peak=%.1f\n",
                  (nzL == 0 && nzR == 0) ? "NONE" : (useR ? "R" : "L"),
                  static_cast<unsigned>(nzL), static_cast<unsigned>(pairs), static_cast<long>(minL), static_cast<long>(maxL),
                  static_cast<unsigned>(nzR), static_cast<unsigned>(pairs), static_cast<long>(minR), static_cast<long>(maxR),
                  g_micRms, g_micPeak);
  }
}

// ============================================================================
// ESP-NOW Callback
// ============================================================================
static void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (!mac || !data || len != static_cast<int>(sizeof(RobotToHandlePacket))) {
    return;
  }
  RobotToHandlePacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.magic != ESPNOW_MAGIC) {
    return;
  }

  if (!g_paired || memcmp(g_robotMac, mac, 6) != 0) {
    memcpy(g_robotMac, mac, 6);
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;
    peer.encrypt = false;
    if (!esp_now_is_peer_exist(mac)) {
      esp_now_add_peer(&peer);
    }
    g_paired = true;
  }

  g_robotTelem = pkt;
  g_lastRxMs = millis();
  g_failsafe = false;
}

static uint8_t readHandleBatteryPct() {
  uint32_t mv = analogReadMilliVolts(PIN_HANDLE_VBAT);
  float v = (static_cast<float>(mv) / 1000.0f) * 2.0f; // 100k/100k divider
  if (v < 2.6f) return 100; // Divider not installed yet or USB powered
  float pct = ((v - 3.2f) / (4.2f - 3.2f)) * 100.0f;
  return static_cast<uint8_t>(constrain(static_cast<int>(pct), 0, 100));
}

static void triggerServerHook(const char *path) {
  if (WiFi.status() != WL_CONNECTED) return;
  if (String(VISION_BASE_URL).indexOf("192.168.1.100") >= 0) return;
  HTTPClient http;
  http.setConnectTimeout(250);
  http.setTimeout(350);
  String url = String(VISION_BASE_URL) + path;
  if (http.begin(url)) {
    int code = http.POST("{}");
    if (code == 200) {
      String res = http.getString();
      Serial.printf("[SERVER %s] %s\n", path, res.c_str());
    }
    http.end();
  }
}

// ============================================================================
// Haptics (2 Vib Relays) + 2 Active Buzzers
// ============================================================================
static void updateHapticsAndBuzzers() {
  uint32_t now = millis();
  bool linkDown = g_paired && (now - g_lastRxMs > 2500);
  if (linkDown) {
    g_failsafe = true;
  }
#if ENABLE_HANDLE_HAPTICS
  // Emergency SOS or Failsafe > 1s: continuous siren + rapid dual vibration
  if (g_sosActive || g_failsafe) {
    bool pulse = ((now / 150) % 2) == 0;
    digitalWrite(PIN_VIB_L, pulse ? HIGH : LOW);
    digitalWrite(PIN_VIB_R, pulse ? HIGH : LOW);
    digitalWrite(PIN_BUZ_L, HIGH);
    digitalWrite(PIN_BUZ_R, HIGH);
    return;
  }

  if (!g_paired) {
    digitalWrite(PIN_VIB_L, LOW);
    digitalWrite(PIN_VIB_R, LOW);
    digitalWrite(PIN_BUZ_L, LOW);
    digitalWrite(PIN_BUZ_R, LOW);
    return;
  }

  uint16_t dL = g_robotTelem.ussCm[0];
  uint16_t dR = g_robotTelem.ussCm[1];
  uint16_t minD = min(dL, dR);

  bool drop = (g_robotTelem.flags & RFLAG_DROP) != 0;
  bool pir  = (g_robotTelem.flags & RFLAG_PIR) != 0;

  bool vibL = (dL < 55) || (g_robotTelem.visHazard >= 2 && g_robotTelem.visDir == 1) || drop || pir;
  bool vibR = (dR < 55) || (g_robotTelem.visHazard >= 2 && g_robotTelem.visDir == 3) || drop || pir;
  if (g_robotTelem.visHazard >= 2 && g_robotTelem.visDir == 2) {
    vibL = true;
    vibR = true;
  }
  digitalWrite(PIN_VIB_L, vibL ? HIGH : LOW);
  digitalWrite(PIN_VIB_R, vibR ? HIGH : LOW);

  // Buzzer beep rate scales inversely with distance (<80cm slow -> <25cm urgent)
  bool buzOn = false;
  if (drop || g_robotTelem.visHazard >= 3) {
    buzOn = ((now / 100) % 2) == 0;
  } else if (minD < 25) {
    buzOn = ((now / 120) % 2) == 0;
  } else if (minD < 45) {
    buzOn = ((now / 280) % 2) == 0;
  } else if (minD < 75 || pir) {
    buzOn = (now % 800) < 100;
  }
  digitalWrite(PIN_BUZ_L, buzOn ? HIGH : LOW);
  digitalWrite(PIN_BUZ_R, buzOn ? HIGH : LOW);
#endif
}

static void updateLcd() {
  uint32_t now = millis();
  if (now - g_lastLcdMs < 250) return;
  g_lastLcdMs = now;

  if (g_failsafe) {
    g_lcd.printLine(0, "!! LOST LINK !!");
    g_lcd.printLine(1, "FAILSAFE > 2.5s");
    return;
  }
  if (g_sosActive) {
    g_lcd.printLine(0, "!! SOS ACTIVE !!");
    char b[17];
    snprintf(b, sizeof(b), "%.4f,%.4f", g_robotTelem.gpsLatE7 / 1e7, g_robotTelem.gpsLonE7 / 1e7);
    g_lcd.printLine(1, b);
    return;
  }

  char l1[17], l2[17];
  if (!g_paired) {
    snprintf(l1, sizeof(l1), "WAIT ROBOT NOW..");
    snprintf(l2, sizeof(l2), "HB:%3u%% %s", g_handleBatPct,
             (g_opMode == OP_GUARD_STAY) ? "GUARD" : "AUTO");
  } else {
    uint16_t dL = min<uint16_t>(g_robotTelem.ussCm[0], 999);
    uint16_t dR = min<uint16_t>(g_robotTelem.ussCm[1], 999);
    snprintf(l1, sizeof(l1), "L:%3u R:%3u %s", dL, dR,
             (g_opMode == OP_GUARD_STAY) ? "GRD" : "AUT");
    if (g_robotTelem.flags & RFLAG_GPS_FIX) {
      snprintf(l2, sizeof(l2), "%.2f,%.2f R%2u%%",
               g_robotTelem.gpsLatE7 / 1e7, g_robotTelem.gpsLonE7 / 1e7,
               g_robotTelem.robotBatPct);
    } else {
      snprintf(l2, sizeof(l2), "S:%u RB:%2u HB:%2u",
               g_robotTelem.gpsSats, g_robotTelem.robotBatPct, g_handleBatPct);
    }
  }
  g_lcd.printLine(0, l1);
  g_lcd.printLine(1, l2);
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Prevent false USB-hub brownout when starting WiFi RF
  Serial.begin(115200);
  delay(80);
  Serial.println(F("\nBooting Smart Handle ESP32 (Joystick + 4 Buttons + INMP441 Mic)..."));
  Serial.flush();

  pinMode(PIN_BTN_SOS, INPUT_PULLUP);
  pinMode(PIN_JOY_SW, INPUT_PULLUP);
  pinMode(PIN_BTN_A, INPUT_PULLUP);
  pinMode(PIN_BTN_B, INPUT_PULLUP);
  pinMode(PIN_BTN_C, INPUT_PULLUP);
  pinMode(PIN_BTN_D, INPUT_PULLUP);
  delay(10);
  g_btnAActiveLevel = (digitalRead(PIN_BTN_A) == LOW) ? HIGH : LOW;
#if ENABLE_HANDLE_HAPTICS
  pinMode(PIN_VIB_L, OUTPUT); digitalWrite(PIN_VIB_L, LOW);
  pinMode(PIN_VIB_R, OUTPUT); digitalWrite(PIN_VIB_R, LOW);
  pinMode(PIN_BUZ_L, OUTPUT); digitalWrite(PIN_BUZ_L, LOW);
  pinMode(PIN_BUZ_R, OUTPUT); digitalWrite(PIN_BUZ_R, LOW);
#endif
  analogSetPinAttenuation(PIN_JOY_VRX, ADC_11db);
  analogSetPinAttenuation(PIN_JOY_VRY, ADC_11db);
  analogSetPinAttenuation(PIN_HANDLE_VBAT, ADC_11db);

  pinMode(PIN_LCD_SDA, INPUT_PULLUP);
  pinMode(PIN_LCD_SCL, INPUT_PULLUP);
  if (digitalRead(PIN_LCD_SDA) == HIGH && digitalRead(PIN_LCD_SCL) == HIGH) {
    Wire.begin(PIN_LCD_SDA, PIN_LCD_SCL, 100000);
    Wire.setTimeOut(50);
    if (g_lcd.begin(Wire)) {
      Serial.printf("[OK] LCD 1602 at 0x%02X\n", g_lcd.getAddr());
    } else {
      Serial.println(F("[INFO] LCD 1602 not attached (Headless Handle mode)"));
    }
  } else {
    Serial.println(F("[INFO] LCD I2C pins low/busy, skipping LCD init"));
  }

  initAudio();
  if (g_micReady && !g_wavBuf) {
    g_wavBuf = static_cast<uint8_t *>(malloc(44 + WAV_MAX_SAMPLES * sizeof(int16_t)));
    Serial.printf("[%s] WAV buffer (%u bytes)\n",
                  g_wavBuf ? "OK" : "WARN",
                  static_cast<unsigned>(44 + WAV_MAX_SAMPLES * sizeof(int16_t)));
  }
  Serial.printf("[%s] INMP441 I2S0 Mic (SCK=%d, WS=%d, SD=%d)\n",
                g_micReady ? "OK" : "WARN", PIN_MIC_SCK, PIN_MIC_WS, PIN_MIC_SD);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  if (String(HANDLE_WIFI_SSID) != "TEN_WIFI_CO_INTERNET") {
    WiFi.begin(HANDLE_WIFI_SSID, HANDLE_WIFI_PASS);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 5000) {
      delay(200);
    }
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi] Connected to %s! IP: %s (ch=%d)\n",
                  WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(),
                  static_cast<int>(WiFi.channel()));
    setupHandleWeb();
  } else {
    WiFi.disconnect(false);
    delay(100);
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    Serial.printf("[WiFi] Offline fallback -> ESP-NOW ch=%d\n", ESPNOW_CHANNEL);
  }

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_peer_info_t bcast{};
    memcpy(bcast.peer_addr, BROADCAST_MAC, 6);
    bcast.channel = 0;
    bcast.encrypt = false;
    esp_now_add_peer(&bcast);
    Serial.println(F("[OK] Handle ESP-NOW ready"));
  }
  g_robotTelem.ussCm[0] = 999;
  g_robotTelem.ussCm[1] = 999;
  Serial.printf("[INFO] Handle MAC=%s | Channel=%d | D13(BtnA) boot=%s -> active=%s\n",
                WiFi.macAddress().c_str(), static_cast<int>(WiFi.channel()),
                (g_btnAActiveLevel == HIGH) ? "LOW" : "HIGH",
                (g_btnAActiveLevel == HIGH) ? "HIGH" : "LOW");
  Serial.println(F("[CMD] Type: info | mic | tone | sos"));
}

static void handleSerialCmd(String cmd, int rawX, int rawY, int joyX, int joyY, bool joyClick,
                            bool btnA, bool btnB, bool btnC, bool btnD, bool sosPressed) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd == "info" || cmd == "status") {
    Serial.printf("[HANDLE INFO] MAC=%s | Bat=%u%% | Paired=%s | Failsafe=%s | Mode=%s | SOS=%s\n",
                  WiFi.macAddress().c_str(), g_handleBatPct,
                  g_paired ? "YES" : "NO", g_failsafe ? "YES" : "NO",
                  (g_opMode == OP_GUARD_STAY) ? "GUARD_STAY" : "GUIDE_AUTO",
                  g_sosActive ? "ON" : "OFF");
    Serial.printf("[JOY] raw=(%d,%d) mapped=(%d,%d) SW=%s | BTNs: A=%d B=%d C=%d D=%d SOS=%d\n",
                  rawX, rawY, joyX, joyY, joyClick ? "PRESSED" : "IDLE",
                  btnA ? 1 : 0, btnB ? 1 : 0, btnC ? 1 : 0, btnD ? 1 : 0, sosPressed ? 1 : 0);
    Serial.printf("[MIC] ready=%s | nonZero=%u | min=%ld max=%ld | rms=%.1f peak=%.1f | voice=%s\n",
                  g_micReady ? "YES" : "NO", static_cast<unsigned>(g_micNonZero),
                  static_cast<long>(g_micMinRaw), static_cast<long>(g_micMaxRaw),
                  g_micRms, g_micPeak, g_micVoice ? "YES" : "NO");
  } else if (cmd == "mic") {
    for (int i = 0; i < 4; ++i) {
      pollMic(true);
      delay(40);
    }
  } else if (cmd == "tone") {
    playAmpTone(880.0f, 150);
    Serial.println(F("[AMP] Played 880Hz test tone"));
  } else if (cmd == "sos") {
    g_sosActive = !g_sosActive;
    Serial.printf("[SOS] Manual toggle -> %s\n", g_sosActive ? "ON" : "OFF");
  }
}

void loop() {
  uint32_t now = millis();
  g_handleBatPct = readHandleBatteryPct();

  // Group 1: Dedicated SOS Button (GPIO 33 -> GND, press >= 80ms toggles SOS ON/OFF)
  static bool sosLatchedInPress = false;
  bool sosPressed = (digitalRead(PIN_BTN_SOS) == LOW);
  if (sosPressed) {
    if (g_sosPressStartMs == 0) {
      g_sosPressStartMs = now;
    } else if (!sosLatchedInPress && (now - g_sosPressStartMs >= 80)) {
      sosLatchedInPress = true;
      g_sosActive = !g_sosActive;
      Serial.printf("[SOS] %s\n", g_sosActive ? "TRIGGERED!" : "CLEARED!");
      if (g_sosActive) {
        playAmpTone(1400.0f, 300);
        triggerServerHook("/api/sos");
      } else {
        playAmpTone(600.0f, 120);
      }
    }
  } else {
    g_sosPressStartMs = 0;
    sosLatchedInPress = false;
  }

  // Group 2: Thumbstick Joystick (VRX, VRY, SW)
  int rawX = analogRead(PIN_JOY_VRX);
  int rawY = analogRead(PIN_JOY_VRY);
  int joyX = map(rawX, 0, 4095, 100, -100); // Inverted X so push left = -100 (TURN_LEFT), push right = +100 (TURN_RIGHT)
  int joyY = map(rawY, 0, 4095, -100, 100);
  if (abs(joyX) < 12) joyX = 0;
  if (abs(joyY) < 12) joyY = 0;
  // Use Y stick gently to adjust walking pace when slightly tilted, full push walks
  if (joyY > 15) {
    g_speedScale = static_cast<uint8_t>(constrain(100 + joyY / 2, 100, 150));
  } else if (joyY < -15) {
    g_speedScale = static_cast<uint8_t>(constrain(100 + joyY / 2, 45, 100));
  }
  bool joyClick = (digitalRead(PIN_JOY_SW) == LOW);

  // Group 3: 4 Diamond Buttons (A, B, C, D)
  static bool initBtns = false;
  static bool prevA = false, prevB = false, prevC = false, prevD = false;
  static uint32_t lastAMs = 0;
  bool curA = (digitalRead(PIN_BTN_A) == g_btnAActiveLevel); // D13: auto-calibrated idle polarity
  bool curB = (digitalRead(PIN_BTN_B) == LOW);
  bool curC = (digitalRead(PIN_BTN_C) == LOW);
  bool curD = (digitalRead(PIN_BTN_D) == LOW);
  if (!initBtns) {
    initBtns = true;
    prevA = curA; prevB = curB; prevC = curC; prevD = curD;
  }
  if (curA != prevA && (now - lastAMs >= 50)) {
    lastAMs = now;
    prevA = curA;
    if (curA) {
      playAmpTone(1046.0f, 80);
      startWavRecord();
      Serial.println(F("[BTN A - D13] HOLD -> Recording INMP441"));
    } else {
      stopWavRecord();
      Serial.println(F("[BTN A - D13] RELEASE -> Stop Recording"));
    }
  }
  bool btnA = prevA; // Send debounced state matching actual WAV recording
  static uint32_t lastBMs = 0;
  if (curB && !prevB && (now - lastBMs >= 250)) {
    lastBMs = now;
    g_opMode = (g_opMode == OP_GUIDE_AUTO) ? OP_GUARD_STAY : OP_GUIDE_AUTO;
    g_sosActive = false; // Allow clearing SOS with Mode switch
    playAmpTone((g_opMode == OP_GUARD_STAY) ? 520.0f : 780.0f, 120);
    Serial.printf("[BTN B] Mode -> %s\n", (g_opMode == OP_GUARD_STAY) ? "GUARD_STAY" : "GUIDE_AUTO");
  }
  prevB = curB;

  if (curC && !prevC) {
    playAmpTone(980.0f, 100);
    Serial.println(F("[BTN C] Trigger OCR / Money scan"));
    triggerServerHook("/api/ai/ocr");
  }
  prevC = curC;

  if (curD && !prevD) {
    Serial.printf("[BTN D] RobotBat=%u%% | HandleBat=%u%% | Link=%s\n",
                  g_robotTelem.robotBatPct, g_handleBatPct,
                  (g_paired && !g_failsafe) ? "OK" : "LOST");
    playAmpTone(660.0f, 90);
    delay(40);
    playAmpTone(880.0f, 90);
  }
  prevD = curD;

  // Auto-hunt Robot Dog's active Wi-Fi/ESP-NOW channel if not paired (>3s after boot) or link lost >3s
  static uint32_t lastHuntMs = 0;
  static uint8_t huntIdx = 0;
  static const uint8_t HUNT_CHS[] = {11, 1, 6, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13};
  if (g_paired && g_failsafe && (now - g_lastRxMs > 4000)) {
    g_paired = false;
    Serial.println(F("[ESP-NOW] Failsafe >4s -> reset pair & re-hunt"));
  }
  bool needHunt = (WiFi.status() != WL_CONNECTED) &&
                  ((!g_paired && now > 3000) || (g_failsafe && (now - g_lastRxMs > 3000)));
  if (needHunt && (now - lastHuntMs >= 400)) {
    lastHuntMs = now;
    uint8_t ch = HUNT_CHS[huntIdx % sizeof(HUNT_CHS)];
    huntIdx++;
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  }

  // Send ESP-NOW packet every 50ms (<0.2s latency)
  if (now - g_lastTxMs >= 50) {
    g_lastTxMs = now;
    HandleToRobotPacket tx{};
    tx.magic = ESPNOW_MAGIC;
    tx.seq = ++g_txSeq;
    tx.joyX = static_cast<int8_t>(joyX);
    tx.joyY = static_cast<int8_t>(joyY);
    tx.speedScale = g_speedScale;
    tx.opMode = g_opMode;
    tx.handleBatPct = g_handleBatPct;
    tx.micRms = static_cast<uint8_t>(constrain(static_cast<int>(g_micRms + 0.5f), 0, 100));
    if (WiFi.status() == WL_CONNECTED) {
      IPAddress ip = WiFi.localIP();
      tx.handleIp[0] = ip[0]; tx.handleIp[1] = ip[1]; tx.handleIp[2] = ip[2]; tx.handleIp[3] = ip[3];
    } else {
      memset(tx.handleIp, 0, 4);
    }

    uint8_t fl = HFLAG_NONE;
    if (g_sosActive) fl |= HFLAG_SOS;
    if (joyClick) fl |= HFLAG_CONFIRM;
    if (btnA) fl |= HFLAG_AI_ASK;
    if (curB) fl |= HFLAG_BTN_B;
    if (curC) fl |= HFLAG_OCR_REQ;
    if (curD) fl |= HFLAG_STAT_REQ;
    tx.flags = fl;

    const uint8_t *target = (g_paired && !g_failsafe) ? g_robotMac : BROADCAST_MAC;
    esp_now_send(target, reinterpret_cast<const uint8_t *>(&tx), sizeof(tx));
  }

  updateHapticsAndBuzzers();
  updateLcd();
  if (g_webStarted) {
    g_web.handleClient();
  }
  // Only capture mic when Hold-to-Talk is active (no idle mic noise when button not pressed)
  if (g_recActive) {
    for (int k = 0; k < 12 && g_recActive; ++k) {
      pollMic(false);
    }
  } else {
    g_micRms = 0.0f;
    g_micPeak = 0.0f;
    g_micVoice = false;
  }
  if (Serial.available()) {
    static String sLine;
    while (Serial.available()) {
      char c = static_cast<char>(Serial.read());
      if (c == '\n' || c == '\r') {
        if (sLine.length() > 0) {
          handleSerialCmd(sLine, rawX, rawY, joyX, joyY, joyClick, btnA, curB, curC, curD, sosPressed);
          sLine = "";
        }
      } else {
        sLine += c;
      }
    }
  }
}

