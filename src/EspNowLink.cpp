#include "EspNowLink.h"
#include <WiFi.h>
#include <string.h>

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
EspNowLink *EspNowLink::_instance = nullptr;

EspNowLink::EspNowLink()
    : _initialized(false),
      _paired(false),
      _failsafe(false),
      _hasNewRx(false),
      _lastRxMs(0),
      _lastTxMs(0) {
  memset(_peerMac, 0xFF, sizeof(_peerMac));
  memset(&_lastRx, 0, sizeof(_lastRx));
  _lastRx.speedScale = 100;
}

void EspNowLink::onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (!_instance || !mac || !data || len != static_cast<int>(sizeof(HandleToRobotPacket))) {
    return;
  }
  HandleToRobotPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.magic != ESPNOW_MAGIC) {
    return;
  }

  if (!_instance->_paired || memcmp(_instance->_peerMac, mac, 6) != 0) {
    memcpy(_instance->_peerMac, mac, 6);
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0; // Follow active WiFi radio channel (STA router channel or AP Channel 1)
    peer.encrypt = false;
    if (!esp_now_is_peer_exist(mac)) {
      esp_now_add_peer(&peer);
    }
    _instance->_paired = true;
  }

  _instance->_lastRx = pkt;
  _instance->_lastRxMs = millis();
  _instance->_failsafe = false;
  _instance->_hasNewRx = true;
}

bool EspNowLink::begin() {
  _instance = this;
  if (esp_now_init() != ESP_OK) {
    return false;
  }
  esp_now_register_recv_cb(onDataRecv);

  // Register broadcast peer so Robot can announce itself before pairing
  esp_now_peer_info_t bcast{};
  memcpy(bcast.peer_addr, BROADCAST_MAC, 6);
  bcast.channel = 0;
  bcast.encrypt = false;
  if (!esp_now_is_peer_exist(BROADCAST_MAC)) {
    esp_now_add_peer(&bcast);
  }

  _initialized = true;
  return true;
}

void EspNowLink::update(const RobotToHandlePacket &txPkt) {
  if (!_initialized) {
    return;
  }
  uint32_t now = millis();
  if (_paired && (now - _lastRxMs > 2500)) {
    _failsafe = true;
    if (now - _lastRxMs > 4500) {
      // Allow immediate clean re-pair if the Handle rebooted or changed channel
      _paired = false;
    }
  }

  if (now - _lastTxMs >= 60) {
    _lastTxMs = now;
    const uint8_t *target = (_paired && !_failsafe) ? _peerMac : BROADCAST_MAC;
    esp_now_send(target, reinterpret_cast<const uint8_t *>(&txPkt), sizeof(txPkt));
  }
}

bool EspNowLink::isLinkAlive(uint32_t timeoutMs) const {
  if (!_paired || _lastRxMs == 0) {
    return false;
  }
  return (millis() - _lastRxMs) <= timeoutMs;
}

uint32_t EspNowLink::getLastRxAgeMs() const {
  if (_lastRxMs == 0) {
    return 999999;
  }
  return millis() - _lastRxMs;
}

HandleToRobotPacket EspNowLink::consumeCommand() {
  _hasNewRx = false;
  return _lastRx;
}

