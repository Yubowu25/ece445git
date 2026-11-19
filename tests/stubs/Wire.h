#pragma once
#include <cstdint>

class FakeWire {
 public:
  bool begin(int, int, std::uint32_t = 0) { return true; }
  void setTimeOut(unsigned int) {}
  void setClock(std::uint32_t) {}
  void beginTransmission(std::uint8_t) {}
  std::uint8_t endTransmission() { return 0; }
};
static FakeWire Wire;
