#pragma once

#include <Arduino.h>
#include "EspNowProtocol.h"

struct VoiceAiResult {
  bool ok = false;
  String text;
  String cmd = "none";
  String label = "Khong ro lenh";
  String error;
  VoiceCmdCode code = VCMD_NONE;
  uint32_t elapsedMs = 0;
};

namespace OnlineVoice {

void init();
void setApiKey(const String &geminiKey);
String getApiKey();
void prewarmAsync();

VoiceCmdCode parseCmdCode(const String &cmd);
const char *codeToCmdStr(VoiceCmdCode code);
const char *cmdLabelVi(const String &cmd);

// Transcribe 16kHz mono WAV directly via Gemini Audio-to-JSON (streamed Base64, minimal RAM)
bool recognizeWavToCmd(const uint8_t *wavData, size_t wavLen, VoiceAiResult &out);

// Classify a Vietnamese text sentence via Gemini (for manual text test / Groq STT text)
bool classifyTextToCmd(const String &spokenText, VoiceAiResult &out);

} // namespace OnlineVoice

