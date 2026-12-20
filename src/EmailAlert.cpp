#include "EmailAlert.h"
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <mbedtls/base64.h>

#if __has_include("EmailSecrets.h")
#include "EmailSecrets.h"
#else
#include "EmailSecrets.example.h"
#endif

static String b64Encode(const String &in) {
  size_t outLen = 0;
  size_t maxOut = ((in.length() + 2) / 3) * 4 + 4;
  char *buf = static_cast<char *>(malloc(maxOut));
  if (!buf) return "";
  int rc = mbedtls_base64_encode(reinterpret_cast<unsigned char *>(buf), maxOut, &outLen,
                                 reinterpret_cast<const unsigned char *>(in.c_str()), in.length());
  String res = (rc == 0) ? String(buf) : String("");
  free(buf);
  return res;
}

static bool waitSmtpCode(WiFiClientSecure &cli, int expectedPrefix, String &lastLine, uint32_t timeoutMs = 8000) {
  uint32_t t0 = millis();
  String line;
  lastLine = "";
  while (millis() - t0 < timeoutMs) {
    while (cli.available() > 0) {
      char c = static_cast<char>(cli.read());
      if (c == '\n') {
        line.trim();
        lastLine = line;
        if (line.length() >= 3) {
          int code = line.substring(0, 3).toInt();
          bool cont = (line.length() >= 4 && line.charAt(3) == '-');
          if (!cont) {
            return (code / 100 == expectedPrefix) || (code == expectedPrefix);
          }
        }
        line = "";
      } else if (c != '\r') {
        line += c;
      }
    }
    if (!cli.connected() && cli.available() == 0) break;
    vTaskDelay(pdMS_TO_TICKS(15));
  }
  return false;
}

EmailAlert::EmailAlert()
    : _mutex(nullptr),
      _wakeSem(nullptr),
      _taskHandle(nullptr),
      _sending(false),
      _sentCount(0),
      _lastSosMs(0),
      _lastWarnMs(0),
      _lastStatus("San sang gui ve " ALERT_EMAIL_TO) {}

void EmailAlert::begin() {
  _mutex = xSemaphoreCreateMutex();
  _wakeSem = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(workerTask, "EmailAlertTask", 10240, this, 1, &_taskHandle, 0);
}

const char *EmailAlert::getRecipients() const {
  return ALERT_EMAIL_TO;
}

String EmailAlert::getLastStatus() const {
  if (!_mutex) return _lastStatus;
  xSemaphoreTake(_mutex, portMAX_DELAY);
  String copy = _lastStatus;
  xSemaphoreGive(_mutex);
  return copy;
}

bool EmailAlert::triggerAlert(const char *eventKey, const String &subject, const String &htmlBody,
                              uint32_t cooldownMs, const String &camIp) {
  if (!_mutex || !_wakeSem) return false;
  uint32_t now = millis();
  String key = eventKey ? String(eventKey) : String("ALERT");

  if (cooldownMs > 0) {
    if (key == "SOS") {
      if (_lastSosMs > 0 && now - _lastSosMs < cooldownMs) return false;
      _lastSosMs = now;
    } else {
      if (_lastWarnMs > 0 && now - _lastWarnMs < cooldownMs) return false;
      _lastWarnMs = now;
    }
  }

  xSemaphoreTake(_mutex, portMAX_DELAY);
  _job.active = true;
  _job.eventKey = key;
  _job.subject = subject;
  _job.htmlBody = htmlBody;
  _job.camIp = camIp;
  _lastStatus = "Dang xep hang gui (" + key + ")...";
  xSemaphoreGive(_mutex);

  xSemaphoreGive(_wakeSem);
  return true;
}

bool EmailAlert::triggerStatusEmail(const char *eventKey, const String &titleVi,
                                      float ussL, float ussR, uint16_t radarCm,
                                      uint8_t batPct, float volts,
                                      bool gpsFix, double lat, double lon, uint8_t sats, uint32_t nmeaCount,
                                      bool handleAlive, const String &camIp,
                                      uint32_t cooldownMs) {
  String subj = "[ROBOT DOG] " + titleVi;
  String gpsHtml;
  if (gpsFix) {
    char coord[96];
    snprintf(coord, sizeof(coord), "%.6f, %.6f (%u ve tinh)", lat, lon, sats);
    char link[128];
    snprintf(link, sizeof(link), "https://maps.google.com/?q=%.6f,%.6f", lat, lon);
    gpsHtml = String(coord) + " &mdash; <a href='" + String(link) + "'>Mo Google Maps</a>";
  } else {
    char gbuf[96];
    snprintf(gbuf, sizeof(gbuf), "Chua fix GPS (%u ve tinh, %lu goi NMEA)",
             sats, static_cast<unsigned long>(nmeaCount));
    gpsHtml = String(gbuf);
  }

  char body[1150];
  snprintf(body, sizeof(body),
           "<div style='font-family:Arial,sans-serif;max-width:600px;border:2px solid #dc2626;border-radius:10px;padding:16px;background:#fff8f8'>"
           "<h2 style='color:#dc2626;margin-top:0'>%s</h2>"
           "<p><b>Su kien:</b> %s</p>"
           "<p><b>Vi tri GPS:</b> %s</p>"
           "<p><b>Pin Robot:</b> %u%% (%.2fV)</p>"
           "<p><b>Sieu am:</b> Trai %.1f cm | Phai %.1f cm | <b>Radar:</b> %u cm</p>"
           "<p><b>Tay cam ESP-NOW:</b> %s | <b>ESP32-CAM IP:</b> %s</p>"
           "{{CAM_IMG_BLOCK}}"
           "<hr><small>Gui tu dong tu ESP32 Robot Dog Dan Duong (%s)</small></div>",
           titleVi.c_str(),
           eventKey ? eventKey : "ALERT",
           gpsHtml.c_str(),
           batPct, volts,
           ussL, ussR, radarCm,
           handleAlive ? "Dang ket noi (ALIVE)" : "Mat ket noi / Offline",
           camIp.length() > 0 ? camIp.c_str() : "0.0.0.0",
           WiFi.localIP().toString().c_str());

  return triggerAlert(eventKey, subj, String(body), cooldownMs, camIp);
}

void EmailAlert::workerTask(void *arg) {
  EmailAlert *self = static_cast<EmailAlert *>(arg);
  for (;;) {
    xSemaphoreTake(self->_wakeSem, portMAX_DELAY);
    PendingJob localJob;
    xSemaphoreTake(self->_mutex, portMAX_DELAY);
    if (self->_job.active) {
      localJob = self->_job;
      self->_job.active = false;
    }
    xSemaphoreGive(self->_mutex);

    if (!localJob.active) continue;

    self->_sending = true;
    String status;
    bool ok = self->sendBlocking(localJob.subject, localJob.htmlBody, localJob.camIp, status);
    self->_sending = false;

    xSemaphoreTake(self->_mutex, portMAX_DELAY);
    if (ok) {
      self->_sentCount++;
    }
    self->_lastStatus = status;
    xSemaphoreGive(self->_mutex);

    Serial.printf("[EMAIL %s] %s\n", localJob.eventKey.c_str(), status.c_str());
  }
}

bool EmailAlert::fetchCamSnapshot(const String &camIp, uint8_t **outBuf, size_t &outLen) {
  *outBuf = nullptr;
  outLen = 0;
  if (camIp.length() < 7 || camIp == "0.0.0.0" || camIp == "AP") {
    return false;
  }
  HTTPClient http;
  http.setConnectTimeout(1500);
  http.setTimeout(2200);
  String url = "http://" + camIp + "/capture";
  if (!http.begin(url)) {
    return false;
  }
  int code = http.GET();
  if (code != 200) {
    http.end();
    return false;
  }
  int len = http.getSize();
  if (len <= 0 || len > 45000) {
    http.end();
    return false;
  }
  uint8_t *buf = static_cast<uint8_t *>(malloc(static_cast<size_t>(len)));
  if (!buf) {
    http.end();
    return false;
  }
  WiFiClient *stream = http.getStreamPtr();
  size_t got = 0;
  uint32_t t0 = millis();
  while (got < static_cast<size_t>(len) && (millis() - t0 < 2200)) {
    int av = stream->available();
    if (av > 0) {
      int r = stream->readBytes(buf + got, min(static_cast<size_t>(av), static_cast<size_t>(len) - got));
      if (r > 0) got += static_cast<size_t>(r);
    } else {
      if (!http.connected()) break;
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
  http.end();
  if (got >= 100 && buf[0] == 0xFF && buf[1] == 0xD8) {
    *outBuf = buf;
    outLen = got;
    return true;
  }
  free(buf);
  return false;
}

bool EmailAlert::sendBlocking(const String &subject, const String &htmlBody,
                              const String &camIp, String &statusOut) {
  if (WiFi.status() != WL_CONNECTED) {
    statusOut = "Loi: Chua ket noi Wi-Fi Router (khong co Internet)";
    return false;
  }
  String user = String(ALERT_SMTP_USER);
  String pass = String(ALERT_SMTP_PASS);
  String toRaw = String(ALERT_EMAIL_TO);
  if (user.indexOf("your_") >= 0 || pass.indexOf("your_") >= 0) {
    statusOut = "Loi: Chua cau hinh EmailSecrets.h";
    return false;
  }

  // Grab live JPEG snapshot from ESP32-CAM BEFORE opening TLS SMTP socket
  uint8_t *jpgBuf = nullptr;
  size_t jpgLen = 0;
  bool hasPhoto = fetchCamSnapshot(camIp, &jpgBuf, jpgLen);

  String finalHtml = htmlBody;
  if (hasPhoto) {
    finalHtml.replace("{{CAM_IMG_BLOCK}}",
                      "<p><b>Anh Camera hien tai (ESP32-CAM):</b><br>"
                      "<img src='cid:robot_cam' alt='Robot Camera' style='max-width:100%;border-radius:8px;border:1px solid #cbd5e1;margin-top:6px'/></p>");
  } else {
    finalHtml.replace("{{CAM_IMG_BLOCK}}",
                      "<p><i>(Chua lay duoc anh tu ESP32-CAM luc nay)</i></p>");
  }

  WiFiClientSecure cli;
  cli.setInsecure();
  cli.setTimeout(9);

  if (!cli.connect(ALERT_SMTP_HOST, ALERT_SMTP_PORT)) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi: Khong ket noi duoc smtp.gmail.com:465";
    return false;
  }

  String resp;
  if (!waitSmtpCode(cli, 2, resp)) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi banner SMTP: " + resp;
    cli.stop();
    return false;
  }

  cli.print("EHLO robotdog.local\r\n");
  if (!waitSmtpCode(cli, 2, resp)) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi EHLO: " + resp;
    cli.stop();
    return false;
  }

  cli.print("AUTH LOGIN\r\n");
  if (!waitSmtpCode(cli, 3, resp)) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi AUTH LOGIN: " + resp;
    cli.stop();
    return false;
  }

  cli.print(b64Encode(user) + "\r\n");
  if (!waitSmtpCode(cli, 3, resp)) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi user SMTP: " + resp;
    cli.stop();
    return false;
  }

  cli.print(b64Encode(pass) + "\r\n");
  if (!waitSmtpCode(cli, 2, resp)) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi App Password Gmail: " + resp;
    cli.stop();
    return false;
  }

  cli.printf("MAIL FROM:<%s>\r\n", user.c_str());
  if (!waitSmtpCode(cli, 2, resp)) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi MAIL FROM: " + resp;
    cli.stop();
    return false;
  }

  int recipCount = 0;
  int start = 0;
  String toHeader = "";
  while (start <= static_cast<int>(toRaw.length())) {
    int comma = toRaw.indexOf(',', start);
    String addr = (comma < 0) ? toRaw.substring(start) : toRaw.substring(start, comma);
    addr.trim();
    if (addr.length() > 3 && addr.indexOf('@') > 0) {
      cli.printf("RCPT TO:<%s>\r\n", addr.c_str());
      if (!waitSmtpCode(cli, 2, resp)) {
        if (jpgBuf) free(jpgBuf);
        statusOut = "Loi RCPT TO (" + addr + "): " + resp;
        cli.stop();
        return false;
      }
      if (toHeader.length() > 0) toHeader += ", ";
      toHeader += addr;
      recipCount++;
    }
    if (comma < 0) break;
    start = comma + 1;
  }

  if (recipCount == 0) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi: Khong co dia chi Gmail nhan hop le";
    cli.stop();
    return false;
  }

  cli.print("DATA\r\n");
  if (!waitSmtpCode(cli, 3, resp)) {
    if (jpgBuf) free(jpgBuf);
    statusOut = "Loi DATA: " + resp;
    cli.stop();
    return false;
  }

  String encSubj = "=?UTF-8?B?" + b64Encode(subject) + "?=";
  cli.printf("From: Robot Dog Dan Duong <%s>\r\n", user.c_str());
  cli.printf("To: %s\r\n", toHeader.c_str());
  cli.printf("Subject: %s\r\n", encSubj.c_str());
  cli.print("MIME-Version: 1.0\r\n");

  if (hasPhoto && jpgBuf) {
    static constexpr const char *BND = "RobotDogCamBoundary2026";
    cli.printf("Content-Type: multipart/related; boundary=\"%s\"\r\n\r\n", BND);
    cli.printf("--%s\r\n", BND);
    cli.print("Content-Type: text/html; charset=UTF-8\r\n\r\n");
    cli.print(finalHtml);
    cli.print("\r\n");

    cli.printf("--%s\r\n", BND);
    cli.print("Content-Type: image/jpeg; name=\"robot_cam.jpg\"\r\n");
    cli.print("Content-Transfer-Encoding: base64\r\n");
    cli.print("Content-ID: <robot_cam>\r\n");
    cli.print("Content-Disposition: inline; filename=\"robot_cam.jpg\"\r\n\r\n");

    // Stream Base64 in 57-byte raw chunks -> 76-char lines (minimal RAM footprint)
    char b64Line[84];
    for (size_t off = 0; off < jpgLen; off += 57) {
      size_t chunk = min(static_cast<size_t>(57), jpgLen - off);
      size_t outLen = 0;
      mbedtls_base64_encode(reinterpret_cast<unsigned char *>(b64Line), sizeof(b64Line),
                            &outLen, jpgBuf + off, chunk);
      b64Line[outLen] = '\r';
      b64Line[outLen + 1] = '\n';
      cli.write(reinterpret_cast<const uint8_t *>(b64Line), outLen + 2);
    }
    cli.printf("\r\n--%s--\r\n", BND);
  } else {
    cli.print("Content-Type: text/html; charset=UTF-8\r\n\r\n");
    cli.print(finalHtml);
  }
  cli.print("\r\n.\r\n");

  if (jpgBuf) free(jpgBuf);

  if (!waitSmtpCode(cli, 2, resp, 12000)) {
    statusOut = "Loi xac nhan gui DATA: " + resp;
    cli.stop();
    return false;
  }

  cli.print("QUIT\r\n");
  cli.stop();
  statusOut = hasPhoto
      ? ("Da gui kem anh CAM (" + String(jpgLen) + "B) toi " + toHeader)
      : ("Da gui (khong co anh CAM) toi " + toHeader);
  return true;
}
