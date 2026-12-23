// Chibi-T_KnockShield : 燃焼 1 回ごとにノック強度と実点火角を CSV で出す計測装置
//
// ECU（UNOR4_Chibi-T_EFI）とは別の Arduino UNO R4 Minima に載せる。ECU の信号は読むだけで、
// 点火・噴射の制御はしない。調整時だけ使い、大会では外す。
#include <Arduino.h>
#include <SPI.h>
#include "cycle_tracker.h"
#include "tpic8101.h"

#if !defined(ARDUINO_UNOR4_MINIMA) && !defined(ARDUINO_MINIMA)
#error "ピンのレジスタ番号が UNO R4 Minima 専用です"
#endif

#define FW_VERSION "0.1.0"

//-----------------------------------------------------------------------------
// ピン
//-----------------------------------------------------------------------------
const uint8_t OUT_IN    = A0;  // TPIC8101 OUT
// A1 はセンサの生波形用に空けてある（未使用）
const uint8_t NE_A_IN   = 2;   // P105 : クランク角 A（1°/パルス）
const uint8_t IGN_IN    = 3;   // P104 : ECU の IGN_OUT（LOW = 通電）
const uint8_t HOLD_OUT  = 4;   // P103 : INT/HOLD（HIGH = 積分）
const uint8_t TEST_OUT  = 5;   // TEST（HIGH = 通常動作）
const uint8_t LED_KNOCK = 6;
const uint8_t LED_RUN   = 7;
const uint8_t NE_Z_IN   = 9;   // P303 : クランク角 Z（上死点ごと）
const uint8_t SPU_CS    = 10;

static inline bool readZ()    { return (R_PORT3->PIDR >> 3) & 1; }
static inline bool readIgn()  { return (R_PORT1->PIDR >> 4) & 1; }
static inline void holdHigh() { R_PORT1->POSR = (uint16_t)(1U << 3); }
static inline void holdLow()  { R_PORT1->PORR = (uint16_t)(1U << 3); }

//-----------------------------------------------------------------------------
// 設定
//-----------------------------------------------------------------------------
const uint16_t ADC_FULL      = 16383;            // 14 bit
const uint16_t ADC_SAT       = ADC_FULL * 9 / 10;
const int32_t  REF_MIN       = 32;               // 基準値がこれ以下なら比を出さない
const uint32_t STOP_US       = 50000UL;          // NE_A がこの時間途絶えたら停止とみなす
const uint8_t  THR_MAX       = 8;

struct Config {
  uint8_t freq = 0x39;   // 14.36 kHz
  uint8_t gain = 0x22;   // 0.381（ノックなしの運転で 2〜3 割になる値へ直す）
  uint8_t tau  = 0x0A;   // 100 us
} cfg;

struct Threshold { uint16_t rpm; uint16_t kiX1000; };
Threshold thr[THR_MAX];
uint8_t  thrCount = 0;
uint16_t zeroAdc  = 0;       // 無信号時のオフセット
bool     zeroDone = false;
bool     output   = true;

//-----------------------------------------------------------------------------
// 割り込みと loop() の受け渡し
//-----------------------------------------------------------------------------
CycleTracker tracker;
struct AdcWant { volatile bool pending; volatile uint32_t openId; volatile uint32_t closeUs; };
AdcWant want[2];                    // 0: ノック窓、1: 基準窓
volatile uint32_t openCount  = 0;
volatile bool     holdState  = false;
volatile bool     cycleReady = false;
volatile uint32_t cycleLost  = 0;
CycleRecord       cycleRec;

bool engineStopped() { return micros() - tracker.lastEdgeUs() > STOP_US; }

uint16_t adcVal[2];
bool     adcOk[2];

static inline void handle(uint8_t act, uint32_t t) {
  if (act & ACT_OPEN) {
    holdHigh();
    holdState = true;
    openCount = openCount + 1;
  }
  if (act & ACT_CLOSE) {
    holdLow();
    holdState = false;
    if (act & (ACT_KNOCK | ACT_REF)) {
      AdcWant &w = want[(act & ACT_REF) ? 1 : 0];
      w.openId = openCount;
      w.closeUs = t;
      w.pending = true;
    }
  }
  if (act & ACT_CYCLE) {
    if (cycleReady) cycleLost = cycleLost + 1;
    cycleRec = tracker.record();
    cycleReady = true;
  }
}

void neIsr() {
  const uint32_t t = micros();
  handle(tracker.onNeEdge(t, readZ()), t);
}

void ignIsr() {
  const uint32_t t = micros();
  if (readIgn()) tracker.onIgnRise(t);
  else           tracker.onIgnFall(t);
}

// D2 / D3 の割り込みを USB・ミリ秒タイマより優先する。
// 6000 rpm では NE_A が約 28 us ごとに来るので、USB の処理待ちで取りこぼさないようにする。
void raiseIrqPriority() {
  for (uint32_t i = 0; i < 32; i++) {
    const uint32_t ev = R_ICU->IELSR_b[i].IELS;
    if (ev == ELC_EVENT_ICU_IRQ0 || ev == ELC_EVENT_ICU_IRQ1)
      NVIC_SetPriority((IRQn_Type)i, 4);
  }
}

//-----------------------------------------------------------------------------
// 出力（USB が詰まっても loop() を止めない）
//-----------------------------------------------------------------------------
char     ring[4096];
uint16_t ringHead = 0, ringTail = 0;
uint32_t dropLines = 0;

uint16_t ringFree() {
  return (uint16_t)((ringTail + sizeof(ring) - ringHead - 1) % sizeof(ring));
}

void putLine(const char *s) {
  const size_t n = strlen(s);
  if (ringFree() < n + 2) { dropLines++; return; }
  for (size_t i = 0; i < n + 2; i++) {
    ring[ringHead] = i < n ? s[i] : (i == n ? '\r' : '\n');
    ringHead = (uint16_t)((ringHead + 1) % sizeof(ring));
  }
}

void pumpSerial() {
  if (ringHead == ringTail) return;
  int room = Serial.availableForWrite();
  if (room <= 0) return;
  uint16_t n = (ringHead > ringTail ? ringHead : (uint16_t)sizeof(ring)) - ringTail;
  if (n > room) n = (uint16_t)room;
  if (n > 64) n = 64;
  const size_t sent = Serial.write((const uint8_t *)&ring[ringTail], n);
  ringTail = (uint16_t)((ringTail + sent) % sizeof(ring));
}

//-----------------------------------------------------------------------------
// TPIC8101
//-----------------------------------------------------------------------------
uint8_t spuSend(uint8_t tx) {
  SPI.beginTransaction(SPISettings(1000000UL, MSBFIRST, SPI_MODE1));
  digitalWrite(SPU_CS, LOW);
  const uint8_t rx = SPI.transfer(tx);
  digitalWrite(SPU_CS, HIGH);
  SPI.endTransaction();
  return rx;
}

// 積分中の SPI は無視されるので、窓が閉じるのを待って送る。
// 応答（エコー）が同じフレームで返るか次のフレームで返るかは実機で確かめる必要があるため、
// どちらでも一致とみなす。
bool applyConfig() {
  tracker.inhibit = true;
  const uint32_t t0 = millis();
  while (holdState && millis() - t0 < 200) {
    if (engineStopped()) {          // 窓を開けたまま停止した場合
      noInterrupts();
      handle(tracker.abort(), micros());
      interrupts();
    }
  }
  bool ok = !holdState;
  if (ok) {
    const uint8_t seq[5] = {tpic::CMD_PRESCALER_6MHZ, tpic::CMD_CHANNEL_1,
                            tpic::cmdFreq(cfg.freq), tpic::cmdGain(cfg.gain),
                            tpic::cmdTau(cfg.tau)};
    uint8_t prev = seq[0];
    for (uint8_t i = 0; i < 5; i++) {
      const uint8_t rx = spuSend(seq[i]);
      if (i > 0 && rx != seq[i] && rx != prev) ok = false;
      prev = seq[i];
    }
  }
  tracker.inhibit = false;
  return ok;
}

uint16_t readOut() { return (uint16_t)analogRead(OUT_IN); }

// 無信号時の出力。エンジンが止まっているときだけ測る。
bool measureZero() {
  if (!engineStopped()) return false;
  tracker.inhibit = true;
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 16; i++) {
    holdHigh();
    delayMicroseconds(2000);
    holdLow();
    delayMicroseconds(tpic::OUT_SETTLE_US);
    sum += readOut();
  }
  tracker.inhibit = false;
  if (!engineStopped()) return false;
  zeroAdc = (uint16_t)(sum / 16);
  zeroDone = true;
  return true;
}

//-----------------------------------------------------------------------------
// 1 燃焼分の計算と出力
//-----------------------------------------------------------------------------
uint16_t thresholdFor(uint32_t rpm) {
  if (thrCount == 0) return 0;
  for (uint8_t i = 0; i < thrCount; i++)
    if (rpm < thr[i].rpm) return thr[i].kiX1000;
  return thr[thrCount - 1].kiX1000;
}

uint32_t knockLedUntil = 0;

void emitCycle(CycleRecord r) {
  if (!(r.flags & FLG_INVALID) && !(adcOk[0] && adcOk[1])) r.flags |= FLG_LATE;
  const uint16_t k = adcOk[0] ? adcVal[0] : 0;
  const uint16_t b = adcOk[1] ? adcVal[1] : 0;
  adcOk[0] = adcOk[1] = false;
  const uint32_t rpm = r.cycleUs ? 120000000UL / r.cycleUs : 0;

  uint32_t kiX1000 = 0;
  if (!(r.flags & FLG_INVALID)) {
    if (k >= ADC_SAT || b >= ADC_SAT) r.flags |= FLG_SAT;
    const int32_t kn = (int32_t)k - zeroAdc, rf = (int32_t)b - zeroAdc;
    if (rf < REF_MIN) {
      r.flags |= FLG_REFLOW;
    } else {
      // 出力は窓の時間に比例するので、それぞれの時間で割ってから比をとる
      const uint64_t num = (uint64_t)(kn > 0 ? kn : 0) * r.refUs * 1000ULL;
      const uint64_t den = (uint64_t)rf * r.knockUs;
      const uint64_t q = num / den;
      kiX1000 = q > 9999999ULL ? 9999999UL : (uint32_t)q;
      const uint16_t th = thresholdFor(rpm);
      if (th && kiX1000 > th) {
        r.flags |= FLG_KNOCK;
        knockLedUntil = millis() + 100;
        digitalWrite(LED_KNOCK, HIGH);
      }
    }
  }
  if (!output) return;

  const int16_t s = r.sparkX10;
  const int16_t a = s < 0 ? -s : s;
  char spark[12] = "";
  if (!(r.flags & FLG_NOSPARK))
    snprintf(spark, sizeof(spark), "%s%d.%d", s < 0 ? "-" : "", a / 10, a % 10);
  char line[128];
  snprintf(line, sizeof(line), "%lu,%lu,%lu,%s,%lu,%u,%u,%lu,%lu,%lu.%03lu,%x",
           (unsigned long)r.seq, (unsigned long)millis(), (unsigned long)rpm, spark,
           (unsigned long)r.dwellUs, k, b, (unsigned long)r.knockUs,
           (unsigned long)r.refUs, (unsigned long)(kiX1000 / 1000),
           (unsigned long)(kiX1000 % 1000), r.flags);
  putLine(line);
}

void serviceAdc() {
  for (uint8_t i = 0; i < 2; i++) {
    AdcWant &w = want[i];
    if (!w.pending || micros() - w.closeUs < tpic::OUT_SETTLE_US) continue;
    const uint32_t id = w.openId;
    const uint16_t v = readOut();
    noInterrupts();
    const bool ok = (openCount == id) && !holdState;  // 読む間に次の窓が開いていない
    w.pending = false;
    interrupts();
    adcVal[i] = v;
    adcOk[i] = ok;
  }
}

//-----------------------------------------------------------------------------
// シリアルコマンド
//-----------------------------------------------------------------------------
void printConfig() {
  char s[128];
  putLine("# Chibi-T_KnockShield " FW_VERSION);
  const uint16_t f = cfg.freq >= tpic::FREQ_TABLE_FIRST
                         ? tpic::FREQ_X10HZ[cfg.freq - tpic::FREQ_TABLE_FIRST] : 0;
  snprintf(s, sizeof(s), "# freq=%u(%u.%02ukHz) gain=%u tau=%u(%uus)", cfg.freq, f / 100,
           f % 100, cfg.gain, cfg.tau, tpic::TAU_US[cfg.tau]);
  putLine(s);
  snprintf(s, sizeof(s), "# kwin=%d-%d rwin=%d-%d zero=%u%s", tracker.window.knockOpen,
           tracker.window.knockClose, tracker.window.refOpen, tracker.window.refClose,
           zeroAdc, zeroDone ? "" : "(not measured)");
  putLine(s);
  for (uint8_t i = 0; i < thrCount; i++) {
    snprintf(s, sizeof(s), "# thr rpm<%u ki=%u.%03u", thr[i].rpm, thr[i].kiX1000 / 1000,
             thr[i].kiX1000 % 1000);
    putLine(s);
  }
  snprintf(s, sizeof(s), "# lost_cycles=%lu dropped_lines=%lu", (unsigned long)cycleLost,
           (unsigned long)dropLines);
  putLine(s);
  putLine("seq,ms,rpm,spark_btdc_deg,dwell_us,knock_adc,ref_adc,win_us,ref_us,ki,flags");
}

// "1.85" → 1850。失敗したら -1
long parseX1000(const char *p) {
  char *end;
  long v = strtol(p, &end, 10);
  if (end == p || v < 0 || v > 60) return -1;
  v *= 1000;
  if (*end == '.') {
    long scale = 100;
    for (end++; *end >= '0' && *end <= '9'; end++) { v += (*end - '0') * scale; scale /= 10; }
  }
  return *end == '\0' ? v : -1;
}

bool parseCode(const char *p, long max, uint8_t &out) {
  if (!p) return false;
  char *end;
  const long v = strtol(p, &end, 0);   // 0x39 の形も受け付ける
  if (end == p || *end || v < 0 || v > max) return false;
  out = (uint8_t)v;
  return true;
}

bool setWindow(bool knock, const char *a, const char *b) {
  if (!a || !b) return false;
  WindowConfig w = tracker.window;
  (knock ? w.knockOpen : w.refOpen) = (int16_t)atoi(a);
  (knock ? w.knockClose : w.refClose) = (int16_t)atoi(b);
  if (!w.valid()) return false;
  // 角度の途中で境界が変わると窓が閉じなくなるので、同期を外してから入れ替える
  noInterrupts();
  handle(tracker.abort(), micros());
  tracker.window = w;
  interrupts();
  return true;
}

void command(char *line) {
  char *c = strtok(line, " \t");
  if (!c) return;
  char *a = strtok(nullptr, " \t");
  char *b = strtok(nullptr, " \t");
  bool ok = false;
  if (!strcmp(c, "?")) { printConfig(); return; }
  if (!strcasecmp(c, "FREQ"))      ok = parseCode(a, 63, cfg.freq) && applyConfig();
  else if (!strcasecmp(c, "GAIN")) ok = parseCode(a, 63, cfg.gain) && applyConfig();
  else if (!strcasecmp(c, "TAU"))  ok = parseCode(a, 31, cfg.tau) && applyConfig();
  else if (!strcasecmp(c, "KWIN")) ok = setWindow(true, a, b);
  else if (!strcasecmp(c, "RWIN")) ok = setWindow(false, a, b);
  else if (!strcasecmp(c, "ZERO")) ok = measureZero();
  else if (!strcasecmp(c, "RUN") && a) { output = (*a != '0'); ok = true; }
  else if (!strcasecmp(c, "THR") && a && !strcasecmp(a, "CLEAR")) { thrCount = 0; ok = true; }
  else if (!strcasecmp(c, "THR") && a && b) {
    // rpm の昇順で追加する（ECU の MAP と同じ「rpm 未満」の階段）
    const long rpm = atol(a), ki = parseX1000(b);
    if (rpm > 0 && rpm <= 20000 && ki > 0 && ki <= 60000 && thrCount < THR_MAX &&
        (thrCount == 0 || rpm > thr[thrCount - 1].rpm)) {
      thr[thrCount++] = {(uint16_t)rpm, (uint16_t)ki};
      ok = true;
    }
  }
  putLine(ok ? "# OK" : "# ERR");
  if (ok) printConfig();
}

void pollCommand() {
  static char buf[48];
  static uint8_t n = 0;
  static bool over = false;
  while (Serial.available()) {
    const char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') {
      buf[n] = '\0';
      if (over) putLine("# ERR");
      else if (n) command(buf);
      n = 0;
      over = false;
      return;                       // 1 回の loop() で 1 コマンドまで
    }
    if (n < sizeof(buf) - 1) buf[n++] = ch; else over = true;
  }
}

//-----------------------------------------------------------------------------
void setup() {
  pinMode(HOLD_OUT, OUTPUT);
  digitalWrite(HOLD_OUT, LOW);
  pinMode(TEST_OUT, OUTPUT);
  digitalWrite(TEST_OUT, HIGH);
  pinMode(SPU_CS, OUTPUT);
  digitalWrite(SPU_CS, HIGH);
  pinMode(LED_KNOCK, OUTPUT);
  pinMode(LED_RUN, OUTPUT);
  // 入力はシュミットバッファが駆動する。ECU 側に電流を流さないよう、プルアップは使わない
  pinMode(NE_A_IN, INPUT);
  pinMode(NE_Z_IN, INPUT);
  pinMode(IGN_IN, INPUT);
  analogReadResolution(14);

  Serial.begin(115200);
  SPI.begin();
  delay(50);
  const bool spu = applyConfig();
  readOut();                        // 初回は ADC の初期化が入るので捨てる
  attachInterrupt(digitalPinToInterrupt(NE_A_IN), neIsr, RISING);
  attachInterrupt(digitalPinToInterrupt(IGN_IN), ignIsr, CHANGE);
  raiseIrqPriority();
  delay(100);
  measureZero();
  if (!spu) putLine("# WARN TPIC8101 no echo");
  printConfig();
}

void loop() {
  serviceAdc();

  if (cycleReady && !want[0].pending && !want[1].pending) {
    noInterrupts();
    const CycleRecord r = cycleRec;
    cycleReady = false;
    interrupts();
    emitCycle(r);
  }

  noInterrupts();
  const bool stopped = engineStopped();
  if (stopped) handle(tracker.abort(), micros());
  interrupts();

  digitalWrite(LED_RUN, tracker.synced() ? HIGH : LOW);
  if (knockLedUntil && (int32_t)(millis() - knockLedUntil) >= 0) {
    digitalWrite(LED_KNOCK, LOW);
    knockLedUntil = 0;
  }
  pollCommand();
  pumpSerial();
}
