// cycle_tracker.h : クランク信号と点火信号から、圧縮上死点・実点火角・測定窓を決める
//
// Arduino に依存しない。PC 上の試験（test/host）で同じコードを動かす。
//
// 角度の約束
//   pos = 0 が圧縮上死点。NE_A の立ち上がり 1 回で 1 進む（1°/パルス）。
//   NE_Z は上死点ごと（2 回転に 2 回）に出るので、それだけでは圧縮と排気を区別できない。
//   点火は 2 回転に 1 回なので、火花に近いほうの NE_Z を圧縮上死点とする。
//   進角 0° のクランキングでは火花が NE_Z の直後に来るため、直前・直後の両方を見る。
#pragma once
#include <stdint.h>

// onNeEdge() / onIgnRise() / abort() が返す指示
enum : uint8_t {
  ACT_OPEN   = 0x01,  // INT/HOLD を HIGH（積分開始）
  ACT_CLOSE  = 0x02,  // INT/HOLD を LOW（保持）
  ACT_KNOCK  = 0x04,  // ACT_CLOSE と同時: 閉じたのはノック窓
  ACT_REF    = 0x08,  // ACT_CLOSE と同時: 閉じたのは基準窓
  ACT_CYCLE  = 0x10,  // 1 燃焼分が終わった（record() が有効）
};

// CSV の flags 列（16 進）
enum : uint16_t {
  FLG_NOSPARK    = 0x0001,  // この燃焼の火花が見つからない（惰性回転など）
  FLG_SHORTDWELL = 0x0002,  // 通電が短すぎるパルスを無視した
  FLG_DESYNC     = 0x0004,  // 途中で同期が外れた
  FLG_PHASE      = 0x0008,  // 火花の位置から圧縮/排気の判定を入れ替えた
  FLG_LATE       = 0x0010,  // ADC の読み取りが間に合わなかった
  FLG_CONFIG     = 0x0020,  // 設定変更中のため窓を開けなかった
  FLG_SAT        = 0x0040,  // 出力がほぼ飽和（ゲインか時定数を見直す）
  FLG_REFLOW     = 0x0080,  // 基準値が小さすぎて比を計算できない
  FLG_WINRANGE   = 0x0100,  // 窓の時間が TPIC8101 の範囲（0.5〜10 ms）の外
  FLG_KNOCK      = 0x0200,  // しきい値を超えた
  FLG_MISSED     = 0x0400,  // 窓を開く角度を過ぎてから同期した
};
static const uint16_t FLG_INVALID =
    FLG_DESYNC | FLG_LATE | FLG_CONFIG | FLG_REFLOW | FLG_WINRANGE | FLG_MISSED;

struct WindowConfig {
  int16_t knockOpen  = 10;   // [°ATDC]
  int16_t knockClose = 50;
  int16_t refOpen    = 80;
  int16_t refClose   = 120;
  bool valid() const {
    return knockOpen >= 1 && knockOpen < knockClose && knockClose < refOpen &&
           refOpen < refClose && refClose <= 300;
  }
};

struct CycleRecord {
  uint32_t seq       = 0;
  uint32_t tdcUs     = 0;     // 圧縮上死点の時刻
  uint32_t cycleUs   = 0;     // 直近 2 回転の時間（0 = 不明）
  uint32_t dwellUs   = 0;
  int16_t  sparkX10  = 0;     // 実点火角 [0.1°BTDC]。負は上死点後
  uint32_t knockUs   = 0;     // ノック窓の実時間
  uint32_t refUs     = 0;     // 基準窓の実時間
  uint16_t flags     = 0;
};

class CycleTracker {
public:
  static const int16_t  EDGES_PER_REV = 360;
  static const int16_t  REV_TOLERANCE = 2;     // NE_Z 間のパルス数の許容差
  static const int16_t  SPARK_NEAR    = 90;    // 圧縮上死点からこの角度以内の火花だけを使う
  static const uint32_t MIN_DWELL_US  = 1000;  // これより短い通電は火花とみなさない

  WindowConfig window;
  volatile bool inhibit = false;   // true の間は新しい窓を開かない（SPI 設定中）

  bool synced() const { return synced_; }
  uint32_t lastEdgeUs() const { return lastEdge_; }
  const CycleRecord &record() const { return done_; }

  // NE_A の立ち上がりごとに呼ぶ。z はその時点の NE_Z の論理値。
  uint8_t onNeEdge(uint32_t t, bool z) {
    uint8_t act = 0;
    const uint32_t prev = lastEdge_;
    lastEdge_ = t;
    if (count_ < 30000) count_++;

    if (sparkWait_) {               // 火花の後、最初のパルス: 1° 未満を時間で補間
      sparkWait_ = false;
      sparkRun_  = true;
      sparkEdges_ = 1;
      const uint32_t span = t - prev;
      uint32_t rest = (t - sparkT_) * 10UL;
      sparkFrac10_ = span ? (int16_t)((rest + span / 2) / span) : 0;
      if (sparkFrac10_ > 10) sparkFrac10_ = 10;
    } else if (sparkRun_ && sparkEdges_ < 1000) {
      sparkEdges_++;
    }

    const bool rise = z && !zPrev_;
    zPrev_ = z;
    if (rise) act |= onZ(t);

    if (synced_ && comp_ && active_) act |= windows(t);
    return act;
  }

  // IGN_OUT（LOW = 通電）
  void onIgnFall(uint32_t t) { dwellStart_ = t; dwelling_ = true; }

  void onIgnRise(uint32_t t) {
    if (!dwelling_) return;
    dwelling_ = false;
    const uint32_t dwell = t - dwellStart_;
    if (dwell < MIN_DWELL_US) { shortDwell_ = true; return; }
    sparkT_ = t;
    sparkDwell_ = dwell;

    if (zSeen_ && count_ < SPARK_NEAR) {
      // 圧縮上死点の直後の火花（進角 0° 付近のクランキング）
      const uint32_t degUs = revUs_ ? revUs_ / EDGES_PER_REV : 0;
      int16_t frac = degUs ? (int16_t)((t - lastEdge_) * 10UL / degUs) : 0;
      if (frac > 9) frac = 9;
      const bool wrong = synced_ && !comp_;
      if (!synced_ || wrong) {
        synced_ = true;
        comp_ = true;
        begin(lastZ_);
        if (wrong) cur_.flags |= FLG_PHASE;
      }
      if (active_) {
        cur_.sparkX10 = (int16_t)(-(count_ * 10 + frac));
        cur_.dwellUs = dwell;
        cur_.flags &= (uint16_t)~FLG_NOSPARK;
      }
      sparkWait_ = sparkRun_ = false;
    } else {
      sparkWait_ = true;             // 次の NE_Z が圧縮上死点になるはず
      sparkRun_ = false;
    }
  }

  // 停止・タイムアウト時に呼ぶ。開いている窓を閉じ、同期を外す。
  uint8_t abort() {
    const uint8_t act = drop();
    zSeen_ = false;
    revUs_ = prevRevUs_ = 0;
    sparkWait_ = sparkRun_ = dwelling_ = shortDwell_ = false;
    return act;
  }

private:
  uint8_t onZ(uint32_t t) {
    uint8_t act = 0;
    const int16_t diff = (int16_t)(count_ - EDGES_PER_REV);
    const bool good = zSeen_ && diff >= -REV_TOLERANCE && diff <= REV_TOLERANCE;
    prevRevUs_ = good ? revUs_ : 0;
    revUs_ = good ? t - lastZ_ : 0;
    lastZ_ = t;
    zSeen_ = true;
    count_ = 0;

    if (!good) act |= drop();        // パルス抜け・逆転・ノイズ
    else if (synced_) comp_ = !comp_;

    int16_t x10 = 0;
    bool spark = false;
    if (sparkRun_) {
      const int32_t v = (int32_t)(sparkEdges_ - 1) * 10 + sparkFrac10_;
      if (v <= SPARK_NEAR * 10) { x10 = (int16_t)v; spark = true; }
    }
    sparkRun_ = sparkWait_ = false;

    bool wrong = false;
    if (spark) {
      wrong = synced_ && !comp_;
      synced_ = true;
      comp_ = true;
    }
    if (synced_ && comp_) {
      begin(t);
      if (wrong) cur_.flags |= FLG_PHASE;
      if (spark) {
        cur_.sparkX10 = x10;
        cur_.dwellUs = sparkDwell_;
        cur_.flags &= (uint16_t)~FLG_NOSPARK;
      }
    }
    return act;
  }

  void begin(uint32_t tdc) {
    cur_ = CycleRecord();
    cur_.seq = ++seq_;
    cur_.tdcUs = tdc;
    cur_.cycleUs = (revUs_ && prevRevUs_) ? revUs_ + prevRevUs_ : 0;
    cur_.flags = FLG_NOSPARK;
    if (shortDwell_) { cur_.flags |= FLG_SHORTDWELL; shortDwell_ = false; }
    active_ = true;
    open_ = false;
    knockDone_ = false;
  }

  uint8_t windows(uint32_t t) {
    const int16_t pos = count_;
    if (pos == window.knockOpen || pos == window.refOpen) {
      if (inhibit) { cur_.flags |= FLG_CONFIG; return 0; }
      open_ = true;
      openT_ = t;
      return ACT_OPEN;
    }
    if (pos == window.knockClose) {
      knockDone_ = true;
      if (!open_) { if (!(cur_.flags & FLG_CONFIG)) cur_.flags |= FLG_MISSED; return 0; }
      open_ = false;
      cur_.knockUs = t - openT_;
      checkRange(cur_.knockUs);
      return ACT_CLOSE | ACT_KNOCK;
    }
    if (pos == window.refClose) {
      uint8_t act = ACT_CYCLE;
      if (open_) {
        open_ = false;
        cur_.refUs = t - openT_;
        checkRange(cur_.refUs);
        act |= ACT_CLOSE | ACT_REF;
      } else if (!(cur_.flags & FLG_CONFIG)) {
        cur_.flags |= FLG_MISSED;
      }
      if (!knockDone_) cur_.flags |= FLG_MISSED;
      active_ = false;
      done_ = cur_;
      return act;
    }
    return 0;
  }

  void checkRange(uint32_t us) {
    if (us < 500 || us > 10000) cur_.flags |= FLG_WINRANGE;
  }

  uint8_t drop() {
    uint8_t act = 0;
    if (open_) { act |= ACT_CLOSE; open_ = false; }
    if (active_) {
      cur_.flags |= FLG_DESYNC;
      active_ = false;
      done_ = cur_;
      act |= ACT_CYCLE;
    }
    synced_ = false;
    comp_ = false;
    return act;
  }

  CycleRecord cur_, done_;
  uint32_t seq_ = 0, lastEdge_ = 0, lastZ_ = 0, revUs_ = 0, prevRevUs_ = 0;
  uint32_t sparkT_ = 0, sparkDwell_ = 0, dwellStart_ = 0, openT_ = 0;
  int16_t count_ = 0, sparkEdges_ = 0, sparkFrac10_ = 0;
  bool zPrev_ = false, zSeen_ = false, synced_ = false, comp_ = false;
  bool active_ = false, open_ = false, knockDone_ = false;
  bool sparkWait_ = false, sparkRun_ = false, dwelling_ = false, shortDwell_ = false;
};
