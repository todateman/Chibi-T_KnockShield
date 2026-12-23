// PC 上の試験用の最小限の Arduino 互換層（test_main.cpp 専用）
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>
#include <string>
#define ARDUINO_UNOR4_MINIMA
enum { LOW = 0, HIGH = 1, INPUT = 0, OUTPUT = 1, RISING = 4, CHANGE = 2 };
enum { A0 = 14 };
struct FakePort { uint32_t PIDR = 0; struct Reg { void (*f)(uint32_t) = nullptr; void operator=(uint16_t v) { if (f) f(v); } } POSR, PORR; };
extern FakePort port1, port3;
#define R_PORT1 (&port1)
#define R_PORT3 (&port3)
struct FakeIcu { struct { uint32_t IELS; } IELSR_b[32]; };
extern FakeIcu icu;
#define R_ICU (&icu)
enum { ELC_EVENT_ICU_IRQ0 = 1, ELC_EVENT_ICU_IRQ1 = 2 };
typedef int IRQn_Type;
extern int prio[32];
inline void NVIC_SetPriority(IRQn_Type n, int p) { prio[n] = p; }
extern double nowUs;
inline uint32_t micros() { return (uint32_t)(uint64_t)nowUs; }
inline uint32_t millis() { return (uint32_t)(uint64_t)(nowUs / 1000); }
inline void delay(uint32_t ms) { nowUs += ms * 1000.0; }
inline void delayMicroseconds(uint32_t us) { nowUs += us; }
inline void pinMode(int, int) {}
extern int pins[32];
inline void digitalWrite(int p, int v) { pins[p] = v; }
int analogRead(int);
inline void analogReadResolution(int) {}
inline void noInterrupts() {}
inline void interrupts() {}
inline int digitalPinToInterrupt(int p) { return p; }
extern void (*isr[8])();
inline void attachInterrupt(int p, void (*f)(), int) { isr[p] = f; }
struct FakeSerial {
  std::string in, out; int room = 256;
  void begin(long) {}
  int available() { return (int)in.size(); }
  int read() { int c = in[0]; in.erase(0, 1); return c; }
  int availableForWrite() { return room; }
  size_t write(const uint8_t *b, size_t n) { out.append((const char *)b, n); return n; }
};
extern FakeSerial Serial;
