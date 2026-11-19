#pragma once

// HOST TEST DOUBLE ONLY. The ESP32 build uses the real Arduino core instead.
#include <cstddef>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <deque>
#include <limits>

#ifdef _MSC_VER
#define strtok_r strtok_s
#endif

constexpr int LOW = 0;
constexpr int HIGH = 1;
constexpr int INPUT = 0;
constexpr int OUTPUT = 1;
constexpr int INPUT_PULLUP = 2;
constexpr int ADC_11db = 3;

class FakeSerial {
 public:
  std::string output;
  std::deque<unsigned char> input;
  unsigned long baud = 0;
  int writeCapacity = 4096;

  void begin(unsigned long value) { baud = value; }
  int available() const { return static_cast<int>(input.size()); }
  int read() {
    if (input.empty()) return -1;
    const int value = input.front();
    input.pop_front();
    return value;
  }
  int availableForWrite() const { return writeCapacity; }
  void println(const char* text) {
    output.append(text);
    output.push_back('\n');
  }
  void printf(const char* format, ...) {
    char buffer[512];
    std::va_list args;
    va_start(args, format);
    const int written = std::vsnprintf(buffer, sizeof buffer, format, args);
    va_end(args);
    if (written > 0) output.append(buffer);
  }
  std::size_t write(const std::uint8_t* bytes, std::size_t count) {
    if (bytes == nullptr || writeCapacity <= 0) return 0;
    const std::size_t capacity = static_cast<std::size_t>(writeCapacity);
    if (count > capacity) count = capacity;
    output.append(reinterpret_cast<const char*>(bytes), count);
    return count;
  }
  void feed(const std::string& text) {
    for (unsigned char byte : text) input.push_back(byte);
  }
  void clear() {
    output.clear();
    input.clear();
    baud = 0;
    writeCapacity = 4096;
  }
};

namespace stub {
static std::uint32_t now = 0;
static int digital[64] = {};
static int modes[64] = {};
static std::uint32_t adcMv[64] = {};
static unsigned int adcReads[64] = {};
static std::uint32_t adcDelayMs = 0;
static bool pwmAttached[64] = {};
static std::uint32_t pwmDuty[64] = {};
static unsigned int pwmFrequency[64] = {};
static unsigned int pwmResolution[64] = {};
static bool attachSucceeds = true;
static bool writeSucceeds = true;
static bool queueCreateSucceeds = true;
static bool taskCreateSucceeds = true;
static FakeSerial serial;

inline bool pinValid(int pin) { return pin >= 0 && pin < 64; }
inline void reset() {
  now = 0;
  std::memset(digital, 0, sizeof digital);
  std::memset(modes, 0, sizeof modes);
  std::memset(adcMv, 0, sizeof adcMv);
  std::memset(adcReads, 0, sizeof adcReads);
  std::memset(pwmAttached, 0, sizeof pwmAttached);
  std::memset(pwmDuty, 0, sizeof pwmDuty);
  std::memset(pwmFrequency, 0, sizeof pwmFrequency);
  std::memset(pwmResolution, 0, sizeof pwmResolution);
  adcDelayMs = 0;
  attachSucceeds = true;
  writeSucceeds = true;
  queueCreateSucceeds = true;
  taskCreateSucceeds = true;
  serial.clear();
}
}  // namespace stub

static FakeSerial& Serial = stub::serial;

inline std::uint32_t millis() { return stub::now; }
inline void delay(std::uint32_t duration) { stub::now += duration; }
inline void pinMode(int pin, int mode) {
  if (!stub::pinValid(pin)) return;
  stub::modes[pin] = mode;
  if (mode == INPUT_PULLUP) stub::digital[pin] = HIGH;
}
inline void digitalWrite(int pin, int value) {
  if (stub::pinValid(pin)) stub::digital[pin] = value;
}
inline int digitalRead(int pin) { return stub::pinValid(pin) ? stub::digital[pin] : HIGH; }
inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(int, int) {}
inline std::uint32_t analogReadMilliVolts(int pin) {
  stub::now += stub::adcDelayMs;
  if (!stub::pinValid(pin)) return 0;
  ++stub::adcReads[pin];
  return stub::adcMv[pin];
}
inline bool ledcAttach(int pin, unsigned int frequency, unsigned int resolution) {
  if (!stub::pinValid(pin) || !stub::attachSucceeds) return false;
  stub::pwmAttached[pin] = true;
  stub::pwmFrequency[pin] = frequency;
  stub::pwmResolution[pin] = resolution;
  return true;
}
inline bool ledcWrite(int pin, std::uint32_t duty) {
  if (!stub::pinValid(pin) || !stub::writeSucceeds || !stub::pwmAttached[pin]) return false;
  stub::pwmDuty[pin] = duty;
  return true;
}
inline bool ledcDetach(int pin) {
  if (!stub::pinValid(pin)) return false;
  const bool attached = stub::pwmAttached[pin];
  stub::pwmAttached[pin] = false;
  stub::pwmDuty[pin] = 0;
  return attached;
}
