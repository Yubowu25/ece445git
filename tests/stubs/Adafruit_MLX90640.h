#pragma once
#include "Arduino.h"
#include "Wire.h"

constexpr std::uint8_t MLX90640_I2CADDR_DEFAULT = 0x33;
constexpr int MLX90640_CHESS = 1;
constexpr int MLX90640_ADC_18BIT = 2;
constexpr int MLX90640_16_HZ = 5;

class Adafruit_MLX90640 {
 public:
  bool begin(std::uint8_t, FakeWire*) { return true; }
  void setMode(int) {}
  void setResolution(int) {}
  void setRefreshRate(int) {}
  int getFrame(float* pixels) {
    if (pixels == nullptr) return -1;
    for (int i = 0; i < 32 * 24; ++i) pixels[i] = 25.0f;
    return 0;
  }
  float getTa(bool) { return 25.0f; }
};
