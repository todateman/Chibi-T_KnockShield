// tpic8101.h : TPIC8101 の設定コマンドと換算表（TI データシート SLIS110C による）
#pragma once
#include <stdint.h>

namespace tpic {
static const uint8_t CMD_PRESCALER_6MHZ = 0x44;  // 010 0010 0 : 6 MHz、SDO 有効
static const uint8_t CMD_CHANNEL_1      = 0xE0;
inline uint8_t cmdFreq(uint8_t code) { return (uint8_t)(0x00 | (code & 0x3F)); }
inline uint8_t cmdGain(uint8_t code) { return (uint8_t)(0x80 | (code & 0x3F)); }
inline uint8_t cmdTau(uint8_t code)  { return (uint8_t)(0xC0 | (code & 0x1F)); }

// 積分時定数 [us]
static const uint16_t TAU_US[32] = {
  40, 45, 50, 55, 60, 65, 70, 75, 80, 90, 100, 110, 120, 130, 140, 150,
  160, 180, 200, 220, 240, 260, 280, 300, 320, 360, 400, 440, 480, 520, 560, 600};

// 中心周波数 [10 Hz 単位]。この用途で使う 50 番以降だけを持つ
static const uint8_t FREQ_TABLE_FIRST = 50;
static const uint16_t FREQ_X10HZ[14] = {
  1083, 1122, 1165, 1210, 1260, 1314, 1372, 1436, 1507, 1584, 1671, 1767, 1876, 1998};

static const uint16_t OUT_SETTLE_US = 20;        // 窓を閉じてから OUT を読むまで
}  // namespace tpic
