// PC 上で CycleTracker を模擬クランク信号で動かす試験
//   g++ -std=c++17 -Wall -Wextra -o test/host/run test/host/test_cycle_tracker.cpp && test/host/run
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>
#include "../../src/cycle_tracker.h"
#include "../../src/tpic8101.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("  NG %s:%d %s  ", __FILE__, __LINE__, #c); printf(__VA_ARGS__); printf("\n"); } } while (0)

struct Out {
  std::vector<CycleRecord> rec;
  std::vector<double> openDeg, closeDeg;   // 実角度（圧縮上死点基準、0〜720）
  bool hold = false;
};

// 実角度 deg は圧縮上死点が 0。NE_Z は 0 と 360。
struct Sim {
  CycleTracker tr;
  Out out;
  double tUs = 1000, deg;
  double rpm, ripple = 0;                  // ripple: 圧縮側で遅く、膨張側で速い割合
  double adv = 25, dwellUs = 5000;
  bool sparkOn = true, onExhaust = false;
  bool ign = true;                         // HIGH = 非通電
  double latencyUs = 0;                    // 割り込みの遅れ
  std::function<int(int)> edgeFilter = [](int) { return 1; };
  long n = 0;
  explicit Sim(double r, double start = 400) : deg(start), rpm(r) {}

  double degPerUs(double d) const {
    // 圧縮行程（540〜720）で最も遅く、膨張行程（0〜180）で最も速い
    const double f = 1 + ripple * std::sin(d * M_PI / 360.0);
    return rpm * 6e-6 * f;
  }
  void act(uint8_t a) {
    if (a & ACT_OPEN) { CHECK(!out.hold, "二重に開いた"); out.hold = true; out.openDeg.push_back(std::fmod(deg, 720)); }
    if (a & ACT_CLOSE) { CHECK(out.hold, "開いていない"); out.hold = false; out.closeDeg.push_back(std::fmod(deg, 720)); }
    if (a & ACT_CYCLE) out.rec.push_back(tr.record());
  }
  void run(double degrees) {
    const double end = deg + degrees;
    const double step = 0.02;
    while (deg < end) {
      const double d0 = deg, w = degPerUs(std::fmod(deg, 720));
      deg += step;
      tUs += step / w;
      const uint32_t t = (uint32_t)(uint64_t)(tUs + latencyUs);
      // 点火: 火花は 720-adv（onExhaust なら 360-adv）
      const double sp = (onExhaust ? 360.0 : 720.0) - adv;
      const double c0 = std::fmod(d0, 720), c1 = c0 + step;
      const double onDeg = sp - dwellUs * rpm * 6e-6;
      if (sparkOn && c0 < onDeg && c1 >= onDeg && ign) { ign = false; tr.onIgnFall(t); }
      const double spw = sp >= 720 ? sp - 720 : sp;
      if (!ign && c0 <= spw && c1 > spw) { ign = true; tr.onIgnRise(t); }
      if (std::floor(deg) != std::floor(d0)) {
        const int e = (int)std::floor(deg);
        const bool z = (e % 360) == 0;
        for (int k = edgeFilter(e); k > 0; k--) { n++; act(tr.onNeEdge(t, z)); }
      }
    }
  }
};

static void steady() {
  for (double rpm : {600.0, 2000.0, 2500.0, 4000.0, 6000.0})
    for (double rip : {0.0, 0.08}) {
      Sim s(rpm);
      s.ripple = rip;
      s.adv = 23.4;
      s.dwellUs = rpm < 1000 ? 6500 : 5000;
      s.run(720 * 20);
      CHECK(s.out.rec.size() >= 18, "rpm=%g n=%zu", rpm, s.out.rec.size());
      for (size_t i = 2; i < s.out.rec.size(); i++) {
        const CycleRecord &r = s.out.rec[i];
        const uint16_t expect = rpm < 1000 ? FLG_WINRANGE : 0;   // 600 rpm の 40° は約 11 ms
        CHECK(r.flags == expect, "rpm=%g flags=%x", rpm, r.flags);
        CHECK(std::fabs(r.sparkX10 / 10.0 - 23.4) <= 0.25, "rpm=%g spark=%g", rpm, r.sparkX10 / 10.0);
        CHECK(std::fabs(120e6 / r.cycleUs - rpm) < rpm * 0.01, "rpm=%g got=%g", rpm, 120e6 / r.cycleUs);
        CHECK(std::fabs((double)r.dwellUs - s.dwellUs) < s.dwellUs * 0.12, "dwell=%u", r.dwellUs);
      }
      for (size_t i = 0; i + 1 < s.out.openDeg.size(); i += 2) {
        CHECK(std::fabs(s.out.openDeg[i] - 10) < 0.1 && std::fabs(s.out.closeDeg[i] - 50) < 0.1,
              "rpm=%g open=%g close=%g", rpm, s.out.openDeg[i], s.out.closeDeg[i]);
        CHECK(std::fabs(s.out.openDeg[i + 1] - 80) < 0.1 && std::fabs(s.out.closeDeg[i + 1] - 120) < 0.1,
              "rpm=%g ref=%g-%g", rpm, s.out.openDeg[i + 1], s.out.closeDeg[i + 1]);
      }
    }
}

static void crankingZeroAdvance() {       // 進角 0°: 火花は上死点の直後
  Sim s(600);
  s.adv = -0.6;
  s.dwellUs = 6500;
  s.run(720 * 8);
  CHECK(s.out.rec.size() >= 6, "n=%zu", s.out.rec.size());
  for (size_t i = 0; i < s.out.openDeg.size(); i++)
    CHECK(s.out.openDeg[i] < 90, "排気側で開いた %g", s.out.openDeg[i]);
  for (size_t i = 2; i < s.out.rec.size(); i++)
    CHECK(s.out.rec[i].sparkX10 >= -9 && s.out.rec[i].sparkX10 <= -4, "spark=%d", s.out.rec[i].sparkX10);
}

static void sparkCut() {                   // 点火を止めても、惰性回転中は窓を開き続ける
  Sim s(3000);
  s.run(720 * 5);
  s.sparkOn = false;
  const size_t n = s.out.rec.size();
  s.run(720 * 5);
  CHECK(s.out.rec.size() >= n + 4, "n=%zu", s.out.rec.size());
  CHECK(s.out.rec.back().flags == FLG_NOSPARK, "flags=%x", s.out.rec.back().flags);
  for (double d : s.out.openDeg) CHECK(d < 90, "%g", d);
}

static void noSparkNoWindow() {            // 点火を一度も見ていなければ測らない
  Sim s(3000);
  s.sparkOn = false;
  s.run(720 * 5);
  CHECK(s.out.openDeg.empty() && s.out.rec.empty(), "n=%zu", s.out.rec.size());
}

static void missingAndExtraEdges() {       // パルス抜け・余分なパルスで同期を外し、戻る
  for (int extra : {0, 1}) {
    Sim s(4000);
    s.run(720 * 5);
    long base = s.n;
    s.edgeFilter = [&, base](int) { return (s.n - base) >= 100 && (s.n - base) < 105 ? (extra ? 2 : 0) : 1; };
    if (!extra) { int left = 5; s.edgeFilter = [left](int e) mutable { return (e % 720 > 200 && left > 0) ? (left--, 0) : 1; }; }
    s.run(720 * 2);
    s.edgeFilter = [](int) { return 1; };
    const size_t n = s.out.rec.size();
    s.run(720 * 5);
    CHECK(s.out.rec.size() >= n + 4, "extra=%d", extra);
    CHECK(s.out.rec.back().flags == 0, "extra=%d flags=%x", extra, s.out.rec.back().flags);
    CHECK(std::fabs(s.out.openDeg.back() - 80) < 0.1 || std::fabs(s.out.openDeg.back() - 10) < 0.1, "%g", s.out.openDeg.back());
  }
}

static void shortPulse() {                 // 停止明けの数 us の点火パルスを火花とみなさない
  Sim s(600);
  s.sparkOn = false;
  s.run(700);
  s.tr.onIgnFall((uint32_t)s.tUs);
  s.tr.onIgnRise((uint32_t)s.tUs + 3);
  s.run(720);
  CHECK(s.out.openDeg.empty(), "短いパルスで窓が開いた");
  s.sparkOn = true;
  s.dwellUs = 6500;
  s.run(720 * 4);
  CHECK(!s.out.rec.empty() && (s.out.rec.front().flags & FLG_SHORTDWELL), "flags=%x", s.out.rec.empty() ? 0 : s.out.rec.front().flags);
}

static void phaseFlip() {                  // ECU の頭出しが 360° 入れ替わったら追従する
  Sim s(3000);
  s.run(720 * 5);
  s.onExhaust = true;
  s.run(720 * 5);
  bool seen = false;
  for (auto &r : s.out.rec) seen |= (r.flags & FLG_PHASE) != 0;
  CHECK(seen, "FLG_PHASE が立たない");
  CHECK(std::fabs(std::fmod(s.out.openDeg.back(), 360) - 80) < 0.1 || std::fabs(std::fmod(s.out.openDeg.back(), 360) - 10) < 0.1, "%g", s.out.openDeg.back());
  CHECK(s.out.openDeg.back() > 360, "%g", s.out.openDeg.back());
}

static void stopInWindow() {               // 窓の途中で止まったら閉じる
  Sim s(2500, 400);
  s.run(720 * 5 - 400 + 30);               // 上死点後 30° で停止
  CHECK(s.out.hold, "窓の途中のはず");
  s.act(s.tr.abort());
  CHECK(!s.out.hold && !s.tr.synced(), "閉じていない");
  CHECK(s.out.rec.back().flags & FLG_DESYNC, "flags=%x", s.out.rec.back().flags);
  CHECK(s.tr.abort() == 0, "2 回目は何もしない");
}

static void inhibited() {
  Sim s(2500);
  s.run(720 * 4);
  s.tr.inhibit = true;
  s.run(720);
  s.tr.inhibit = false;
  bool seen = false;
  s.run(720 * 3);
  for (auto &r : s.out.rec) seen |= (r.flags & FLG_CONFIG) != 0;
  CHECK(seen, "FLG_CONFIG が立たない");
  CHECK(s.out.rec.back().flags == 0, "flags=%x", s.out.rec.back().flags);
}

static void wrapAround() {                 // micros() の桁あふれ（約 71 分）をまたぐ
  Sim s(3000);
  s.tUs = 4294967296.0 - 150000;
  s.run(720 * 12);
  for (size_t i = 2; i < s.out.rec.size(); i++) {
    CHECK(s.out.rec[i].flags == 0, "flags=%x", s.out.rec[i].flags);
    CHECK(std::fabs(120e6 / s.out.rec[i].cycleUs - 3000) < 30, "cycle=%u", s.out.rec[i].cycleUs);
  }
}

static void commands() {
  CHECK(tpic::cmdFreq(0x39) == 0x39 && tpic::cmdGain(0x22) == 0xA2 && tpic::cmdTau(0x0A) == 0xCA, "code");
  CHECK(tpic::FREQ_X10HZ[0x39 - 50] == 1436 && tpic::FREQ_X10HZ[63 - 50] == 1998, "freq");
  CHECK(tpic::TAU_US[0x0A] == 100 && tpic::TAU_US[31] == 600, "tau");
}

int main() {
  struct { const char *name; void (*f)(); } t[] = {
    {"steady", steady}, {"crankingZeroAdvance", crankingZeroAdvance}, {"sparkCut", sparkCut},
    {"noSparkNoWindow", noSparkNoWindow}, {"missingAndExtraEdges", missingAndExtraEdges},
    {"shortPulse", shortPulse}, {"phaseFlip", phaseFlip}, {"stopInWindow", stopInWindow},
    {"inhibited", inhibited}, {"wrapAround", wrapAround}, {"commands", commands}};
  for (auto &x : t) { const int b = fails; x.f(); printf("%s %s\n", fails == b ? "OK" : "NG", x.name); }
  printf(fails ? "FAILED %d\n" : "all passed\n", fails);
  return fails != 0;
}
