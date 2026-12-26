#include "OnlineVoiceClient.h"
#if __has_include("HandleSecrets.h")
#include "HandleSecrets.h"
#else
#include "HandleSecrets.example.h"
#endif
#include <ArduinoJson.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <mbedtls/base64.h>

namespace OnlineVoice {

static const char *GEMINI_HOST = "generativelanguage.googleapis.com";
static constexpr int GEMINI_PORT = 443;
static const char *PRIMARY_MODEL = "gemini-flash-lite-latest";
static const char *FALLBACK_MODEL = "gemini-3.5-flash-lite";

struct CmdEntry {
  VoiceCmdCode code;
  const char *cmd;
  const char *label;
};

static const CmdEntry CMD_TABLE[] = {
    {VCMD_WALK,           "walk",           "WALK_FWD (Đi thẳng / Đi tới)"},
    {VCMD_CRAWL,          "crawl",          "CRAWL_FWD (Đi chậm 3 chân)"},
    {VCMD_BACK,           "back",           "WALK_BACK (Đi lùi)"},
    {VCMD_LEFT,           "left",           "TURN_LEFT (Rẽ trái)"},
    {VCMD_RIGHT,          "right",          "TURN_RIGHT (Rẽ phải)"},
    {VCMD_SLEFT,          "sleft",          "STRAFE_LEFT (Đi ngang trái)"},
    {VCMD_SRIGHT,         "sright",         "STRAFE_RIGHT (Đi ngang phải)"},
    {VCMD_STAND,          "stand",          "STAND (Đứng dậy / Bật 12 servo)"},
    {VCMD_SIT,            "sit",            "POSE_SIT (Ngồi xuống)"},
    {VCMD_LIE,            "lie",            "POSE_LIE (Nằm xuống)"},
    {VCMD_WAVE,           "wave",           "POSE_WAVE (Giơ chân chào)"},
    {VCMD_STOP,           "stop",           "STOP (Dừng di chuyển)"},
    {VCMD_OFF,            "off",            "OFF (Tắt 12 servo)"},
    {VCMD_HOME,           "home",           "HOME (Về góc 90 độ)"},
    {VCMD_MODE_AUTO,      "mode_auto",      "GUIDE_AUTO (Chế độ tự động)"},
    {VCMD_MODE_MANUAL,    "mode_manual",    "MANUAL (Chế độ thủ công)"},
    {VCMD_SORT_MISSING,   "sort_missing",   "SORT_MISSING (Servo gạt Thiếu LK CH12)"},
    {VCMD_SORT_MISPLACED, "sort_misplaced", "SORT_MISPLACED (Servo gạt Sai VT CH13)"},
    {VCMD_SORT_RESET,     "sort_reset",     "SORT_RESET (Thu 2 cần gạt phân loại)"},
    {VCMD_MONEY,          "money",          "SCAN_MONEY (Quét mệnh giá tiền)"},
};

static WiFiClientSecure s_tls;
static SemaphoreHandle_t s_mutex = nullptr;
static bool s_tlsInit = false;
static String s_apiKey;
static uint8_t s_b64Chunk[4016]; // Protected by s_mutex (3000 raw bytes -> 4000 b64 bytes)

static const char *SYSTEM_PROMPT =
    "Bạn là bộ giải mã giọng nói tiếng Việt cho Robot Chó 4 chân & hệ thống gạt phân loại lỗi linh kiện.\n"
    "Nghe audio (hoặc đọc câu) tiếng Việt và trả về DUY NHẤT JSON: {\"text\":\"<nguyên văn câu nghe được>\",\"cmd\":\"<1 mã lệnh>\"}.\n"
    "Danh sách cmd hợp lệ (CHỈ chọn 1 mã duy nhất):\n"
    "- walk: đi thẳng, đi tới, tiến lên, bước tới, chạy tới, đi lên\n"
    "- crawl: đi chậm, bò tới, rón rén\n"
    "- back: đi lùi, lùi lại, quay lui\n"
    "- left: rẽ trái, quay trái, quẹo trái, sang trái, bên trái\n"
    "- right: rẽ phải, quay phải, quẹo phải, sang phải, bên phải\n"
    "- sleft: đi ngang trái, dịch trái, né trái\n"
    "- sright: đi ngang phải, dịch phải, né phải\n"
    "- stand: đứng dậy, đứng lên, bật servo, khởi động\n"
    "- sit: ngồi xuống, ngồi\n"
    "- lie: nằm xuống, nằm\n"
    "- wave: chào, vẫy tay, bắt tay, giơ chân\n"
    "- stop: dừng lại, đứng yên, ngừng, thôi, dừng\n"
    "- off: tắt servo, tắt động cơ, ngắt điện, tắt\n"
    "- home: về giữa, tư thế gốc, home\n"
    "- mode_auto: chế độ tự động, dẫn đường\n"
    "- mode_manual: chế độ thủ công, đứng gác\n"
    "- sort_missing: lỗi thiếu linh kiện, thiếu linh kiện, mất linh kiện, gạt thiếu\n"
    "- sort_misplaced: lỗi sai vị trí, sai vị trí linh kiện, lệch vị trí, lắp sai, gạt sai\n"
    "- sort_reset: đặt lại phân loại, reset lỗi, thu cần gạt\n"
    "- money: quét tiền, đọc mệnh giá, xem tờ tiền\n"
    "- none: im lặng, nhiễu hoặc không liên quan lệnh nào\n"
    "QUAN TRỌNG: Chỉ xuất lệnh khi nghe RÕ giọng người nói tiếng Việt. Nếu chỉ có tiếng xì, tiếng ồn nền hoặc im lặng thì BẮT BUỘC trả về {\"text\":\"\",\"cmd\":\"none\"}, tuyệt đối không đoán mò từ danh sách.";

static void ensureMutex() {
  if (!s_mutex) s_mutex = xSemaphoreCreateMutex();
  if (!s_tlsInit) {
    s_tls.setInsecure();
    s_tls.setTimeout(10);
    s_tlsInit = true;
  }
}

void init() {
  ensureMutex();
  Preferences p;
  p.begin("voice_ai", true);
  String saved = p.getString("gem_key", "");
  p.end();
  s_apiKey = (saved.length() > 10) ? saved : String(SECRET_GEMINI_API_KEY);
}

void setApiKey(const String &geminiKey) {
  String k = geminiKey;
  k.trim();
  s_apiKey = k.length() > 10 ? k : String(SECRET_GEMINI_API_KEY);
  Preferences p;
  p.begin("voice_ai", false);
  p.putString("gem_key", k);
  p.end();
}

String getApiKey() {
  if (s_apiKey.length() == 0) s_apiKey = String(SECRET_GEMINI_API_KEY);
  return s_apiKey;
}

VoiceCmdCode parseCmdCode(const String &cmd) {
  String c = cmd;
  c.trim();
  c.toLowerCase();
  for (const auto &e : CMD_TABLE) {
    if (c == e.cmd) return e.code;
  }
  return VCMD_NONE;
}

const char *codeToCmdStr(VoiceCmdCode code) {
  for (const auto &e : CMD_TABLE) {
    if (e.code == code) return e.cmd;
  }
  return "none";
}

const char *cmdLabelVi(const String &cmd) {
  String c = cmd;
  c.trim();
  c.toLowerCase();
  for (const auto &e : CMD_TABLE) {
    if (c == e.cmd) return e.label;
  }
  return "Chưa khớp lệnh robot";
}

static bool ensureConnectedLocked() {
  if (s_tls.connected()) {
    while (s_tls.available()) s_tls.read();
    return true;
  }
  s_tls.stop();
  s_tls.setInsecure();
  s_tls.setTimeout(10);
  uint32_t t0 = millis();
  bool ok = s_tls.connect(GEMINI_HOST, GEMINI_PORT);
  if (ok) {
    Serial.printf("[VOICE TLS] Connected to Gemini in %lu ms (freeHeap=%u)\n",
                  millis() - t0, static_cast<unsigned>(ESP.getFreeHeap()));
  }
  return ok;
}

static void prewarmWorker(void *) {
  if (WiFi.status() == WL_CONNECTED && getApiKey().length() > 10) {
    ensureMutex();
    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(3000)) == pdTRUE) {
      ensureConnectedLocked();
      xSemaphoreGive(s_mutex);
    }
  }
  vTaskDelete(nullptr);
}

void prewarmAsync() {
  if (WiFi.status() != WL_CONNECTED) return;
  ensureMutex();
  xTaskCreatePinnedToCore(prewarmWorker, "gem_warm", 6144, nullptr, 1, nullptr, 0);
}

static bool readHttpResponse(WiFiClientSecure &client, int &statusCode, String &outBody, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (client.connected() && client.available() == 0) {
    if (millis() - t0 > timeoutMs) {
      client.stop();
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  statusCode = 0;
  int contentLen = -1;
  bool chunked = false;
  bool connClose = false;

  String statusLine = client.readStringUntil('\n');
  statusLine.trim();
  if (statusLine.startsWith("HTTP/1.")) {
    int sp = statusLine.indexOf(' ');
    if (sp > 0) statusCode = statusLine.substring(sp + 1).toInt();
  }

  while (client.connected() || client.available()) {
    String line = client.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) break;
    String low = line;
    low.toLowerCase();
    if (low.startsWith("content-length:")) contentLen = low.substring(15).toInt();
    else if (low.startsWith("transfer-encoding:") && low.indexOf("chunked") >= 0) chunked = true;
    else if (low.startsWith("connection:") && low.indexOf("close") >= 0) connClose = true;
  }

  outBody = "";
  if (contentLen > 0) {
    outBody.reserve(contentLen + 16);
    int rem = contentLen;
    uint32_t rt = millis();
    uint8_t buf[512];
    while (rem > 0 && (client.connected() || client.available()) && (millis() - rt < 8000)) {
      int av = client.available();
      if (av > 0) {
        int n = min(av, min(rem, static_cast<int>(sizeof(buf))));
        int r = client.read(buf, n);
        if (r > 0) { outBody.concat(reinterpret_cast<const char *>(buf), r); rem -= r; rt = millis(); }
      } else {
        vTaskDelay(pdMS_TO_TICKS(2));
      }
    }
  } else if (chunked) {
    uint32_t rt = millis();
    while ((client.connected() || client.available()) && (millis() - rt < 8000)) {
      String hexLen = client.readStringUntil('\n');
      hexLen.trim();
      if (hexLen.length() == 0) {
        if (!client.connected() && !client.available()) break;
        vTaskDelay(pdMS_TO_TICKS(2));
        continue;
      }
      long csz = strtol(hexLen.c_str(), nullptr, 16);
      if (csz <= 0) {
        client.readStringUntil('\n');
        break;
      }
      int rem = static_cast<int>(csz);
      uint8_t buf[512];
      while (rem > 0 && (client.connected() || client.available()) && (millis() - rt < 8000)) {
        int av = client.available();
        if (av > 0) {
          int n = min(av, min(rem, static_cast<int>(sizeof(buf))));
          int r = client.read(buf, n);
          if (r > 0) { outBody.concat(reinterpret_cast<const char *>(buf), r); rem -= r; rt = millis(); }
        } else {
          vTaskDelay(pdMS_TO_TICKS(2));
        }
      }
      client.readStringUntil('\n');
    }
  } else {
    uint32_t rt = millis();
    int depth = 0;
    bool inStr = false, esc = false, started = false;
    while ((client.connected() || client.available()) && (millis() - rt < 6000)) {
      while (client.available() > 0) {
        char c = static_cast<char>(client.read());
        outBody += c;
        rt = millis();
        if (esc) { esc = false; continue; }
        if (c == '\\' && inStr) { esc = true; continue; }
        if (c == '"') { inStr = !inStr; continue; }
        if (!inStr) {
          if (c == '{') { depth++; started = true; }
          else if (c == '}') { depth--; if (started && depth <= 0) break; }
        }
      }
      if (started && depth <= 0) break;
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }

  if (connClose) client.stop();
  return outBody.length() > 0;
}

static bool parseGeminiJsonOutput(const String &httpBody, VoiceAiResult &out) {
  JsonDocument outer;
  if (deserializeJson(outer, httpBody) != DeserializationError::Ok) {
    out.error = "Invalid API JSON";
    return false;
  }
  const char *rawPart = outer["candidates"][0]["content"]["parts"][0]["text"];
  if (!rawPart) {
    const char *apiErr = outer["error"]["message"];
    out.error = apiErr ? String(apiErr) : String("Empty AI response");
    return false;
  }
  String innerStr(rawPart);
  innerStr.trim();
  if (innerStr.startsWith("```")) {
    int nl = innerStr.indexOf('\n');
    if (nl >= 0) innerStr = innerStr.substring(nl + 1);
    int endFence = innerStr.lastIndexOf("```");
    if (endFence >= 0) innerStr = innerStr.substring(0, endFence);
    innerStr.trim();
  }
  JsonDocument inner;
  if (deserializeJson(inner, innerStr) == DeserializationError::Ok) {
    out.text = String(inner["text"] | "");
    out.cmd = String(inner["cmd"] | "none");
  } else {
    out.text = innerStr;
    out.cmd = "none";
  }
  out.text.trim();
  out.cmd.trim();
  out.cmd.toLowerCase();
  out.code = parseCmdCode(out.cmd);
  if (out.code == VCMD_NONE) out.cmd = "none";
  else out.cmd = String(codeToCmdStr(out.code));
  out.label = String(cmdLabelVi(out.cmd));
  out.ok = true;
  return true;
}

static bool callGeminiModel(const char *modelName, const String &promptText,
                            const uint8_t *wavData, size_t wavLen, VoiceAiResult &out) {
  String key = getApiKey();
  if (key.length() < 10) {
    out.error = "Missing GEMINI_API_KEY";
    return false;
  }
  if (WiFi.status() != WL_CONNECTED) {
    out.error = "WiFi offline";
    return false;
  }

  JsonDocument promptDoc;
  promptDoc.set(promptText);
  String promptJson;
  serializeJson(promptDoc, promptJson);

  String prefix = "{\"contents\":[{\"parts\":[{\"text\":";
  prefix += promptJson;
  prefix += "}";
  size_t b64Len = 0;
  if (wavData && wavLen > 44) {
    b64Len = ((wavLen + 2) / 3) * 4;
    prefix += ",{\"inline_data\":{\"mime_type\":\"audio/wav\",\"data\":\"";
  }
  String suffix = (wavData && wavLen > 44)
                      ? "\"}}]}],\"generationConfig\":{\"temperature\":0.0,\"maxOutputTokens\":96,\"responseMimeType\":\"application/json\"}}"
                      : "]}],\"generationConfig\":{\"temperature\":0.0,\"maxOutputTokens\":96,\"responseMimeType\":\"application/json\"}}";

  size_t contentLen = prefix.length() + b64Len + suffix.length();

  ensureMutex();
  if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(8000)) != pdTRUE) {
    out.error = "Voice busy";
    return false;
  }

  String body;
  int httpCode = 0;
  bool gotResp = false;

  for (int attempt = 0; attempt < 2; ++attempt) {
    if (!ensureConnectedLocked()) {
      out.error = "TLS connect failed";
      xSemaphoreGive(s_mutex);
      return false;
    }

    String path = String("/v1beta/models/") + modelName + ":generateContent?key=" + key;
    String reqHdr = String("POST ") + path + " HTTP/1.1\r\n" +
                    "Host: " + GEMINI_HOST + "\r\n" +
                    "Content-Type: application/json\r\n" +
                    "Content-Length: " + String(contentLen) + "\r\n" +
                    "Connection: keep-alive\r\n\r\n";

    if (s_tls.write(reinterpret_cast<const uint8_t *>(reqHdr.c_str()), reqHdr.length()) == 0) {
      s_tls.stop();
      continue;
    }
    s_tls.write(reinterpret_cast<const uint8_t *>(prefix.c_str()), prefix.length());

    if (wavData && wavLen > 44) {
      size_t off = 0;
      while (off < wavLen && s_tls.connected()) {
        size_t chunk = wavLen - off;
        if (chunk > 3000) chunk = 3000; // Exact multiple of 3 -> zero mid-stream padding
        size_t olen = 0;
        if (mbedtls_base64_encode(s_b64Chunk, sizeof(s_b64Chunk), &olen, wavData + off, chunk) != 0) {
          break;
        }
        size_t sent = 0;
        while (sent < olen && s_tls.connected()) {
          size_t w = s_tls.write(s_b64Chunk + sent, olen - sent);
          if (w == 0) break;
          sent += w;
        }
        off += chunk;
      }
    }

    s_tls.write(reinterpret_cast<const uint8_t *>(suffix.c_str()), suffix.length());

    gotResp = readHttpResponse(s_tls, httpCode, body, 12000);
    if (gotResp) break;
    s_tls.stop();
  }

  xSemaphoreGive(s_mutex);

  if (!gotResp) {
    out.error = "HTTP timeout";
    return false;
  }
  if (httpCode != 200) {
    parseGeminiJsonOutput(body, out);
    if (out.error.length() == 0) out.error = "HTTP " + String(httpCode);
    return false;
  }
  return parseGeminiJsonOutput(body, out);
}

bool recognizeWavToCmd(const uint8_t *wavData, size_t wavLen, VoiceAiResult &out) {
  out = VoiceAiResult{};
  uint32_t t0 = millis();
  if (!wavData || wavLen <= 44) {
    out.error = "Empty WAV";
    return false;
  }
  String prompt = String(SYSTEM_PROMPT);
  bool ok = callGeminiModel(PRIMARY_MODEL, prompt, wavData, wavLen, out);
  if (!ok) {
    Serial.printf("[VOICE AI] %s failed (%s), trying fallback %s...\n",
                  PRIMARY_MODEL, out.error.c_str(), FALLBACK_MODEL);
    ok = callGeminiModel(FALLBACK_MODEL, prompt, wavData, wavLen, out);
  }
  out.elapsedMs = millis() - t0;
  return ok;
}

bool classifyTextToCmd(const String &spokenText, VoiceAiResult &out) {
  out = VoiceAiResult{};
  uint32_t t0 = millis();
  String txt = spokenText;
  txt.trim();
  if (txt.length() == 0) {
    out.error = "Empty text";
    return false;
  }
  String prompt = String(SYSTEM_PROMPT) + "\nCâu người dùng: \"" + txt + "\"";
  bool ok = callGeminiModel(PRIMARY_MODEL, prompt, nullptr, 0, out);
  if (!ok) ok = callGeminiModel(FALLBACK_MODEL, prompt, nullptr, 0, out);
  if (ok && out.text.length() == 0) out.text = txt;
  out.elapsedMs = millis() - t0;
  return ok;
}

} // namespace OnlineVoice

