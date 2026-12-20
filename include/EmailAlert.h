#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

/**
 * Non-blocking Gmail SMTP alert sender (TLS port 465 on Core 0 background task)
 * for Robot Dog SOS / Drop / Failsafe / Manual test reports.
 */
class EmailAlert {
public:
  EmailAlert();

  void begin();
  bool triggerAlert(const char *eventKey, const String &subject, const String &htmlBody,
                    uint32_t cooldownMs = 60000, const String &camIp = "");
  bool triggerStatusEmail(const char *eventKey, const String &titleVi,
                          float ussL, float ussR, uint16_t radarCm,
                          uint8_t batPct, float volts,
                          bool gpsFix, double lat, double lon, uint8_t sats, uint32_t nmeaCount,
                          bool handleAlive, const String &camIp,
                          uint32_t cooldownMs = 60000);

  bool isSending() const { return _sending; }
  uint32_t getSentCount() const { return _sentCount; }
  String getLastStatus() const;
  const char *getRecipients() const;

private:
  struct PendingJob {
    bool active = false;
    String eventKey;
    String subject;
    String htmlBody;
    String camIp;
  };

  PendingJob _job;
  SemaphoreHandle_t _mutex;
  SemaphoreHandle_t _wakeSem;
  TaskHandle_t _taskHandle;

  volatile bool _sending;
  uint32_t _sentCount;
  uint32_t _lastSosMs;
  uint32_t _lastWarnMs;
  String _lastStatus;

  static void workerTask(void *arg);
  bool fetchCamSnapshot(const String &camIp, uint8_t **outBuf, size_t &outLen);
  bool sendBlocking(const String &subject, const String &htmlBody, const String &camIp, String &statusOut);
};
