#pragma once

#include <cstdint>

namespace visual_servo {

class StartGate {
 public:
  bool relayPermit() const { return state_ != State::Release; }

  void reset() {
    state_ = State::Release;
    timing_ = false;
  }

  bool step(uint32_t now, bool eligible, bool pressed, bool relayOff, bool relayReady) {
    if (!eligible) {
      reset();
      return false;
    }

    if (state_ == State::Release) {
      if (stableForDebounce(now, !pressed && relayOff)) {
        state_ = State::Press;
        timing_ = false;
      }
      return false;
    }

    if (state_ == State::Press) {
      if (!pressed && !relayOff) {
        reset();
      } else if (stableForDebounce(now, pressed)) {
        state_ = State::Relay;
        since_ = now;
        return relayReady;
      }
      return false;
    }

    if (now - since_ < 1000) return relayReady;
    reset();
    return false;
  }

 private:
  enum class State { Release, Press, Relay };
  State state_ = State::Release;
  bool timing_ = false;
  uint32_t since_ = 0;

  bool stableForDebounce(uint32_t now, bool level) {
    if (!level) {
      timing_ = false;
    } else if (!timing_) {
      timing_ = true;
      since_ = now;
    } else {
      return now - since_ >= 30;
    }
    return false;
  }
};

}  // namespace visual_servo
