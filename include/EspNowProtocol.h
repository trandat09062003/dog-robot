#pragma once

#include <Arduino.h>

// ============================================================================
// Shared ESP-NOW Protocol (Robot ESP32 #1 <-> Smart Handle ESP32 #2)
// ============================================================================
static constexpr uint16_t ESPNOW_MAGIC = 0x5244; // "RD"
static constexpr uint8_t ESPNOW_CHANNEL = 1;

enum DogOpMode : uint8_t {
  OP_GUIDE_AUTO = 0, // Dat duong tu dong (4 sieu am + chong roi + camera + IMU)
  OP_GUARD_STAY = 1  // Dung yen bao ve (dung PIR canh goc khuat phia sau)
};

enum HandleFlags : uint8_t {
  HFLAG_NONE      = 0x00,
  HFLAG_SOS       = 0x01, // Trigger SOS giu >= 3s
  HFLAG_CONFIRM   = 0x02, // Nhan truc Joystick SW
  HFLAG_AI_ASK    = 0x04, // Nut A: Dang hoi Xiaozhi AI
  HFLAG_OCR_REQ   = 0x08, // Nut C: Yeu cau chup OCR / Doc tien
  HFLAG_STAT_REQ  = 0x10, // Nut D: Yeu cau kiem tra trang thai
  HFLAG_BTN_B     = 0x20  // Nut B: Dang bam doi che do
};

enum RobotFlags : uint8_t {
  RFLAG_NONE      = 0x00,
  RFLAG_DROP      = 0x01, // Chong roi khan cap (IR / Chu U)
  RFLAG_PIR       = 0x02, // Phat hien chuyen dong phia sau
  RFLAG_USER_FAR  = 0x04, // Di xa nguoi -> dung & canh bao
  RFLAG_GPS_FIX   = 0x08, // GPS da bat duoc toa do
  RFLAG_CAM_OK    = 0x10, // ESP32-CAM dang hoat dong
  RFLAG_FAILSAFE  = 0x20, // Robot dang kich hoat Failsafe
  RFLAG_WALKING   = 0x40  // Robot dang di chuyen -> kich hoat canh bao vat can
};

enum VoiceCmdCode : uint8_t {
  VCMD_NONE = 0,
  VCMD_WALK,
  VCMD_CRAWL,
  VCMD_BACK,
  VCMD_LEFT,
  VCMD_RIGHT,
  VCMD_SLEFT,
  VCMD_SRIGHT,
  VCMD_STAND,
  VCMD_SIT,
  VCMD_LIE,
  VCMD_WAVE,
  VCMD_STOP,
  VCMD_OFF,
  VCMD_HOME,
  VCMD_MODE_AUTO,
  VCMD_MODE_MANUAL,
  VCMD_SORT_MISSING,
  VCMD_SORT_MISPLACED,
  VCMD_SORT_RESET,
  VCMD_MONEY
};

#pragma pack(push, 1)
struct HandleToRobotPacket {
  uint16_t magic;       // 0x5244
  uint32_t seq;         // So thu tu goi tin
  int8_t joyX;          // -100..+100 (trai/phai)
  int8_t joyY;          // -100..+100 (toi/lui)
  uint8_t speedScale;   // 40..150 (%) dieu chinh toc do buoc
  uint8_t opMode;       // DogOpMode (0: GUIDE_AUTO, 1: GUARD_STAY)
  uint8_t flags;        // HandleFlags bitmask
  uint8_t handleBatPct; // 0..100% pin Tay cam
  uint8_t micRms;       // 0..100 muc am thanh Mic INMP441 tren Tay cam
  uint8_t handleIp[4];  // Dia chi IP Wi-Fi cua Tay cam (0.0.0.0 neu chua co)
  uint8_t voiceCmd;     // VoiceCmdCode tu AI Mic Online
  uint8_t voiceSeq;     // Tang +1 moi lan co lenh giong noi moi
};

struct RobotToHandlePacket {
  uint16_t magic;       // 0x5244
  uint32_t seq;         // So thu tu goi tin
  uint16_t ussCm[4];    // 0:Truoc-T, 1:Truoc-P, 2:Hong-T, 3:Sau (999 = thong)
  int16_t rollX10;      // Roll * 10 (deg)
  int16_t pitchX10;     // Pitch * 10 (deg)
  int32_t gpsLatE7;     // Vi do * 1e7
  int32_t gpsLonE7;     // Kinh do * 1e7
  uint8_t gpsSats;      // So ve tinh GPS
  uint8_t robotBatPct;  // 0..100% pin Robot
  uint8_t opMode;       // DogOpMode hien tai
  uint8_t visHazard;    // 0..3 tu ESP32-CAM
  uint8_t visDir;       // 0:NONE, 1:LEFT, 2:CENTER, 3:RIGHT
  uint8_t flags;        // RobotFlags bitmask
};
#pragma pack(pop)

