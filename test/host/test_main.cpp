// スケッチ全体（main.cpp）を模擬環境で動かし、CSV とコマンドを確かめる
//   g++ -std=c++17 -Itest/host/mock -o test/host/run_main test/host/test_main.cpp && test/host/run_main
#include "Arduino.h"
#include "SPI.h"
FakePort port1, port3; FakeIcu icu; int prio[32]; double nowUs = 5000; int pins[32];
void (*isr[8])(); FakeSerial Serial; FakeSPI SPI;
#include "../../src/main.cpp"
#include <sstream>
#include <vector>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("  NG line %d: %s  ", __LINE__, #c); printf(__VA_ARGS__); printf("\n"); } } while (0)

// TPIC8101 のモデル: 出力 = 200 + 強さ × 窓の時間 [us]
static bool hold = false; static double openAt = 0, outAdc = 0, level = 1.0; static int opens = 0;
int analogRead(int) { nowUs += 10; double v = 200 + outAdc; return (int)(v > 16383 ? 16383 : v); }

static double deg = 400, rpm = 2500, adv = 25, knockGain = 1;
static bool ign = true;
static void turn(double degrees, int loopEvery = 1) {
  const double step = 0.05, end = deg + degrees; long k = 0;
  while (deg < end) {
    const double d0 = std::fmod(deg, 720); deg += step; nowUs += step / (rpm * 6e-6);
    const double d1 = d0 + step, on = 720 - adv - 5000 * rpm * 6e-6;
    if (ign && d0 < on && d1 >= on) { ign = false; port1.PIDR &= ~(1u << 4); isr[3](); }
    if (!ign && d0 < 720 - adv && d1 >= 720 - adv) { ign = true; port1.PIDR |= 1u << 4; isr[3](); }
    // ノック窓だけ信号を強くする
    const double pos = std::fmod(deg, 720); level = pos < 60 ? knockGain : 1.0;
    if (std::floor(deg) != std::floor(deg - step)) {
      port3.PIDR = ((long)std::floor(deg) % 360 == 0) ? 1u << 3 : 0;
      isr[2]();
    }
    if (loopEvery && ++k % loopEvery == 0) loop();
  }
}
static std::vector<std::vector<std::string>> rows() {
  std::vector<std::vector<std::string>> r; std::stringstream ss(Serial.out); std::string l;
  while (std::getline(ss, l)) {
    if (!l.empty() && l.back() == '\r') l.pop_back();
    if (l.empty() || l[0] == '#' || l[0] == 's') continue;
    std::vector<std::string> f; std::stringstream ls(l); std::string x;
    while (std::getline(ls, x, ',')) f.push_back(x);
    r.push_back(f);
  }
  return r;
}
static void send(const char *s) { Serial.in += s; Serial.in += "\n"; for (int i = 0; i < 40; i++) loop(); }
static bool has(const char *s) { return Serial.out.find(s) != std::string::npos; }

int main() {
  port1.PIDR = 1u << 4; icu.IELSR_b[3].IELS = 1; icu.IELSR_b[5].IELS = 2;
  port1.POSR.f = [](uint32_t v) { if (v == 8) { hold = true; opens++; openAt = nowUs; } };
  port1.PORR.f = [](uint32_t v) { if (v == 8) { if (hold && isr[2] && deg != 400) outAdc = (nowUs - openAt) * level; else outAdc = 0; hold = false; } };
  setup();
  for (int i = 0; i < 40; i++) loop();
  CHECK(prio[3] == 4 && prio[5] == 4, "割り込みの優先度");
  CHECK((SPI.sent == std::vector<uint8_t>{0x44, 0xE0, 0x39, 0xA2, 0xCA}), "SPI の並び");
  CHECK(zeroDone && zeroAdc == 200, "zero=%u", zeroAdc);
  CHECK(has("freq=57(14.36kHz)") && has("seq,ms,rpm"), "%s", Serial.out.c_str());

  for (double r : {2000.0, 2500.0, 4000.0, 6000.0}) {
    rpm = r; knockGain = 2.0; Serial.out.clear();
    turn(720 * 30);
    auto v = rows();
    CHECK(v.size() >= 28, "rpm=%g rows=%zu", r, v.size());
    for (size_t i = 3; i < v.size(); i++) {
      CHECK(v[i].size() == 11, "列 %zu", v[i].size());
      CHECK(v[i][10] == "0", "rpm=%g flags=%s", r, v[i][10].c_str());
      CHECK(std::fabs(atof(v[i][2].c_str()) - r) < r * 0.01, "rpm=%s", v[i][2].c_str());
      CHECK(std::fabs(atof(v[i][3].c_str()) - 25) <= 0.3, "spark=%s", v[i][3].c_str());
      CHECK(std::fabs(atof(v[i][9].c_str()) - 2.0) < 0.05, "ki=%s", v[i][9].c_str());
    }
  }
  // しきい値
  send("THR 3000 2.5"); send("THR 6500 1.5"); send("THR 5000 1.0");
  CHECK(thrCount == 2, "昇順でない行は拒否する thr=%u", thrCount);
  rpm = 2500; Serial.out.clear(); turn(720 * 6); CHECK(rows().back()[10] == "0", "%s", rows().back()[10].c_str());
  rpm = 4000; Serial.out.clear(); turn(720 * 6); CHECK(rows().back()[10] == "200", "%s", rows().back()[10].c_str());
  CHECK(pins[LED_KNOCK] == HIGH, "LED");
  // 飽和
  rpm = 2000; knockGain = 10; Serial.out.clear(); turn(720 * 6);
  CHECK(strtol(rows().back()[10].c_str(), 0, 16) & FLG_SAT, "%s", rows().back()[10].c_str());
  knockGain = 1;
  // loop() が 1 回転以上遅れたら、混ざった値を出さずに無効とする
  Serial.out.clear(); turn(720 * 3, 0); for (int i = 0; i < 50; i++) loop();
  for (auto &f : rows()) CHECK(strtol(f[10].c_str(), 0, 16) & FLG_INVALID, "flags=%s", f[10].c_str());
  CHECK(cycleLost > 0, "lost=%u", cycleLost);
  // 運転中の設定変更は次の燃焼から戻る
  turn(720 * 2); SPI.sent.clear(); Serial.in += "FREQ 0x3A\n"; Serial.out.clear(); turn(720 * 5);
  CHECK(cfg.freq == 0x3A && SPI.sent.size() == 5 && SPI.sent[2] == 0x3A, "n=%zu", SPI.sent.size());
  CHECK(has("# OK") && rows().back()[10] == "0" , "%s", rows().back()[10].c_str());
  Serial.in += "ZERO\n"; Serial.out.clear(); turn(720); CHECK(has("# ERR"), "運転中の ZERO は拒否");
  Serial.in += "KWIN 15 45\n"; Serial.out.clear(); turn(720 * 6);
  CHECK(std::fabs(atof(rows().back()[7].c_str()) - 30 / (2000 * 6e-6)) < 30, "win=%s", rows().back()[7].c_str());
  // 停止
  nowUs += 60000; loop(); CHECK(!hold && !tracker.synced(), "停止");
  Serial.out.clear(); send("KWIN 50 40"); CHECK(has("# ERR"), "不正な窓"); 
  Serial.out.clear(); send("FREQ 64"); CHECK(has("# ERR") && cfg.freq == 0x3A, "範囲外");
  Serial.out.clear(); send("THR 7000 abc"); CHECK(has("# ERR"), "数値でない");
  Serial.out.clear(); send("0123456789012345678901234567890123456789012345678901234567890"); CHECK(has("# ERR"), "長すぎる行");
  CHECK(parseX1000("1.85") == 1850 && parseX1000("2") == 2000 && parseX1000("1.2345") == 1234, "小数");
  Serial.out.clear(); SPI.dead = true; send("GAIN 10"); CHECK(has("# ERR"), "応答なし"); SPI.dead = false;
  // USB が詰まっても止まらない
  Serial.room = 0; deg = 400; rpm = 6000; turn(720 * 300); CHECK(dropLines > 0, "drop"); 
  Serial.room = 256; Serial.out.clear(); turn(720 * 20); CHECK(rows().back()[10] == "0" || rows().back()[10] == "200", "%s", rows().back()[10].c_str());
  printf(fails ? "FAILED %d\n" : "all passed\n", fails);
  return fails != 0;
}
