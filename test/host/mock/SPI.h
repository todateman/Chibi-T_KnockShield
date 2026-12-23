#pragma once
#include <cstdint>
#include <vector>
enum { MSBFIRST = 1, SPI_MODE1 = 1 };
struct SPISettings { SPISettings(uint32_t, int, int) {} };
struct FakeSPI {
  std::vector<uint8_t> sent; bool dead = false;
  void begin() {}
  void beginTransaction(SPISettings) {}
  void endTransaction() {}
  uint8_t transfer(uint8_t v) { sent.push_back(v); return dead ? 0xFF : v; }
};
extern FakeSPI SPI;
