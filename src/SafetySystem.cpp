#include "SafetySystem.h"
#include <esp_timer.h>

SafetySystem::SafetySystem()
    : _wire(nullptr),
      _pcfAddr(0x20),
      _pcfDetected(false),
      _pirPin(-1),
      _vbatPin(-1),
      _dfpTxPin(-1),
      _dfpRxPin(-1),
      _radarPin(-1),
      _dropDetected(false),
      _pirActive(false),
      _radarHuman(false),
      _batPct(100),
      _batVolts(8.4f),
      _beginMs(0),
      _dfpInited(false),
      _dfpOk(false),
      _dfpFiles(0),
      _lastPollMs(0),
      _lastVbatMs(0),
      _lastVoiceMs(0),
      _lastTrack(0),
      _autoStopAtMs(0) {}

void SafetySystem::begin(TwoWire &wire, uint8_t pcfAddr, int pirPin, int vbatPin,
                         int dfpTxPin, int dfpRxPin, int radarPin) {
  _wire = &wire;
  _pcfAddr = pcfAddr;
  _pirPin = pirPin;
  _vbatPin = vbatPin;
  _dfpTxPin = dfpTxPin;
  _dfpRxPin = dfpRxPin;
  _radarPin = radarPin;

  if (_pirPin >= 0) {
    pinMode(_pirPin, INPUT);
  }
  if (_radarPin >= 0) {
    pinMode(_radarPin, INPUT_PULLDOWN);
  }
  if (_vbatPin >= 0) {
    analogSetPinAttenuation(_vbatPin, ADC_11db);
  }
  if (_dfpTxPin >= 0) {
    pinMode(_dfpTxPin, OUTPUT);
    digitalWrite(_dfpTxPin, HIGH); // UART idle state
  }
  if (_dfpRxPin >= 0) {
    pinMode(_dfpRxPin, INPUT_PULLUP);
  }

  // Probe optional PCF8574 (0x20)
  _wire->beginTransmission(_pcfAddr);
  if (_wire->endTransmission() == 0) {
    _pcfDetected = true;
    // Set P0..P7 high as inputs
    _wire->beginTransmission(_pcfAddr);
    _wire->write(0xFF);
    _wire->endTransmission();
  } else {
    _pcfDetected = false;
  }

  _beginMs = millis();
  _dfpInited = false;
}

void SafetySystem::ensureDfpInit() {
  if (_dfpInited || _dfpTxPin < 0) {
    return;
  }
  _dfpInited = true;
  // Note: Do NOT send 0x11/0x19 on clone chips (triggers auto-play-all at boot).
  // Use 0x16 STOP at init + auto-stop after each track's exact duration.
  sendDfpFrame(0x16, 0x00, 0x00);
  delay(40);
  setVoiceVolume(28);
  delay(60);
  uint8_t rx[12] = {0};
  int nRx = queryDfp(0x48, 0x00, 0x00, rx, sizeof(rx), 0x00, 120);
  if (nRx >= 10 && rx[3] == 0x48) {
    _dfpOk = true;
    _dfpFiles = rx[6];
  }
}

void SafetySystem::update() {
  uint32_t now = millis();
  if (!_dfpInited && _dfpTxPin >= 0 && (now - _beginMs >= 1400)) {
    ensureDfpInit();
  }
  if (_autoStopAtMs != 0 && static_cast<int32_t>(now - _autoStopAtMs) >= 0) {
    _autoStopAtMs = 0;
    sendDfpFrame(0x16, 0x00, 0x00); // Stop after 1 track so clone chips don't play entire SD card
  }

  if (now - _lastPollMs >= 25) {
    _lastPollMs = now;

    if (_pcfDetected && _wire) {
      if (_wire->requestFrom(_pcfAddr, static_cast<uint8_t>(1)) == 1) {
        uint8_t bits = _wire->read();
        // P0=IR Left, P1=IR Right, P2=U-slot (active HIGH when edge/drop detected)
        bool irL = (bits & 0x01) != 0;
        bool irR = (bits & 0x02) != 0;
        bool uSlot = (bits & 0x04) != 0;
        _dropDetected = (irL || irR || uSlot);
      }
    } else {
      _dropDetected = false;
    }

    if (_pirPin >= 0) {
      _pirActive = (digitalRead(_pirPin) == HIGH);
    }
    bool outHigh = (_radarPin >= 0) && (digitalRead(_radarPin) == HIGH);
    bool uartHuman = _radarUartOk && (now - _radarLastUartMs < 2500) && (_radarState > 0);
    _radarHuman = outHigh || uartHuman;
  }

  if (_vbatPin >= 0 && now - _lastVbatMs >= 500) {
    _lastVbatMs = now;
    uint32_t mv = analogReadMilliVolts(_vbatPin);
    // 100k / 33k voltage divider -> factor (133 / 33) = 4.0303
    float v = (static_cast<float>(mv) / 1000.0f) * 4.0303f;
    // If divider is not connected (floating near 0V), report 100% safely
    if (v < 2.0f) {
      _batVolts = 8.4f;
      _batPct = 100;
    } else {
      _batVolts = _batVolts * 0.8f + v * 0.2f;
      // Auto-detect 2S (6.4..8.4V) vs 3S (9.6..12.6V)
      float minV = (_batVolts > 9.2f) ? 9.6f : 6.4f;
      float maxV = (_batVolts > 9.2f) ? 12.6f : 8.4f;
      float pct = ((_batVolts - minV) / (maxV - minV)) * 100.0f;
      _batPct = static_cast<uint8_t>(constrain(static_cast<int>(pct), 0, 100));
    }
  }
}

void SafetySystem::txByte9600(uint8_t b) {
  // Exact 9600 bps (104.167 us/bit) timed from start edge via esp_timer
  const int64_t bitUs = 104;
  noInterrupts();
  int64_t t0 = esp_timer_get_time();
  digitalWrite(_dfpTxPin, LOW); // Start bit
  for (uint8_t i = 0; i < 8; ++i) {
    int64_t target = t0 + static_cast<int64_t>(i + 1) * bitUs;
    while (esp_timer_get_time() < target) {}
    digitalWrite(_dfpTxPin, (b & 0x01) ? HIGH : LOW);
    b >>= 1;
  }
  int64_t stopTarget = t0 + 9 * bitUs;
  while (esp_timer_get_time() < stopTarget) {}
  digitalWrite(_dfpTxPin, HIGH); // Stop bit + 0.5-bit margin for clone receivers
  interrupts();
  int64_t endTarget = t0 + 10 * bitUs + 60;
  while (esp_timer_get_time() < endTarget) {}
}

void SafetySystem::sendDfpFrame(uint8_t cmd, uint8_t paramH, uint8_t paramL, uint8_t ack) {
  if (_dfpTxPin < 0) {
    return;
  }
  uint8_t buf[10] = {0x7E, 0xFF, 0x06, cmd, ack, paramH, paramL, 0x00, 0x00, 0xEF};
  int16_t sum = 0;
  for (int i = 1; i < 7; ++i) {
    sum += buf[i];
  }
  uint16_t checksum = static_cast<uint16_t>(-sum);
  buf[7] = static_cast<uint8_t>((checksum >> 8) & 0xFF);
  buf[8] = static_cast<uint8_t>(checksum & 0xFF);
  for (int i = 0; i < 10; ++i) {
    txByte9600(buf[i]);
  }
}

bool SafetySystem::rxByte9600(uint8_t &outByte, uint32_t timeoutUs) {
  if (_dfpRxPin < 0) {
    return false;
  }
  int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeoutUs);
  while (digitalRead(_dfpRxPin) == HIGH) {
    if (esp_timer_get_time() >= deadline) {
      return false;
    }
  }
  const int64_t bitUs = 104;
  noInterrupts();
  int64_t t0 = esp_timer_get_time();
  uint8_t val = 0;
  for (uint8_t i = 0; i < 8; ++i) {
    int64_t sampleAt = t0 + 156 + static_cast<int64_t>(i) * bitUs;
    while (esp_timer_get_time() < sampleAt) {}
    if (digitalRead(_dfpRxPin) == HIGH) {
      val |= static_cast<uint8_t>(1U << i);
    }
  }
  int64_t stopAt = t0 + 9 * bitUs + 40;
  while (esp_timer_get_time() < stopAt) {}
  interrupts();
  outByte = val;
  return true;
}

int SafetySystem::queryDfp(uint8_t cmd, uint8_t paramH, uint8_t paramL, uint8_t *replyBuf,
                           int maxLen, uint8_t ack, uint32_t timeoutMs) {
  if (_dfpTxPin < 0) {
    return 0;
  }
  sendDfpFrame(cmd, paramH, paramL, ack);
  if (_dfpRxPin < 0 || !replyBuf || maxLen <= 0) {
    return 0;
  }
  int count = 0;
  uint8_t b = 0;
  if (rxByte9600(b, timeoutMs * 1000UL)) {
    replyBuf[count++] = b;
    while (count < maxLen && rxByte9600(b, 20000UL)) {
      replyBuf[count++] = b;
    }
  }
  return count;
}

void SafetySystem::setVoiceVolume(uint8_t vol0to30) {
  uint8_t v = constrain(vol0to30, 0, 30);
  sendDfpFrame(0x06, 0x00, v);
}

uint32_t SafetySystem::getTrackDurationMs(uint16_t track) {
  static const uint16_t DUR_MS[20] = {
      3624, 6048, 5016, 5400, 4584, // 0001..0005
      2808, 2040, 3048, 2976, 3192, // 0006..0010
      1560, 1608, 1560, 1584, 1872, // 0011..0015 (1k..20k)
      1848, 1944, 1992, 1992, 1968  // 0016..0020 (50k..500k + Chua xac dinh)
  };
  if (track >= 1 && track <= 20) {
    return DUR_MS[track - 1];
  }
  return 4000;
}

void SafetySystem::playVoiceTrack(uint16_t track, uint32_t cooldownMs, uint8_t cmd) {
  uint32_t now = millis();
  // Prevent any automatic track from interrupting another track mid-playback (<4000ms),
  // while manual tests (cooldownMs <= 500ms) still trigger promptly.
  if (_lastVoiceMs > 0) {
    if (cooldownMs > 500 && (now - _lastVoiceMs < 4000)) {
      return;
    }
    if (track == _lastTrack && (now - _lastVoiceMs < cooldownMs)) {
      return;
    }
  }
  ensureDfpInit();
  _lastTrack = track;
  _lastVoiceMs = now;
  _autoStopAtMs = now + getTrackDurationMs(track) + 280;
  sendDfpFrame(cmd, static_cast<uint8_t>((track >> 8) & 0xFF),
               static_cast<uint8_t>(track & 0xFF));
}

void SafetySystem::pollRadarUart(Stream &s) {
  while (s.available() > 0) {
    uint8_t b = static_cast<uint8_t>(s.read());
    if (_radarIdx == 0) {
      if (b == 0xAA) _radarBuf[_radarIdx++] = b;
    } else if (_radarIdx == 1) {
      if (b == 0xAA) _radarBuf[_radarIdx++] = b;
      else _radarIdx = (b == 0xAA) ? 1 : 0;
    } else {
      _radarBuf[_radarIdx++] = b;
      if (_radarIdx >= 7) {
        if (_radarBuf[5] == 0x55 && _radarBuf[6] == 0x55) {
          _radarState = _radarBuf[2];
          _radarDistCm = static_cast<uint16_t>(_radarBuf[3]) |
                         (static_cast<uint16_t>(_radarBuf[4]) << 8);
          _radarUartOk = true;
          _radarLastUartMs = millis();
          bool outHigh = (_radarPin >= 0) && (digitalRead(_radarPin) == HIGH);
          _radarHuman = outHigh || (_radarState > 0);
        }
        _radarIdx = 0;
      }
    }
  }
}

