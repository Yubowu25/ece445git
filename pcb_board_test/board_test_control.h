#pragma once
#include <cmath>
#include <cstdint>

namespace pcbtest {
enum class State { ReleaseStart, WaitStart, WaitRelay, Active };
struct Inputs {
  bool startPressed=false, estopHealthy=false, powerGood=false, relayLatched=false;
  bool cameraFresh=false, targetValid=false;
  float u=15.5f, v=11.5f;
};
// Detached two-axis demonstration, not calibrated arm positioning.
class Control {
 public:
  State state=State::ReleaseStart;
  bool relayPermit=false, pwm=false;
  float shoulderUs=1500, elbowUs=1500;
  void stop() {
    state=State::ReleaseStart; relayPermit=false; pwm=false;
    timingRelease_=timingPress_=timingTarget_=false;
  }
  void tick(uint32_t now, const Inputs& in) {
    uint32_t elapsed=haveTick_?now-lastTick_:0;
    lastTick_=now; haveTick_=true;
    if (!in.estopHealthy || !in.powerGood) { stop(); return; }
    if (state==State::ReleaseStart) {
      if (in.startPressed) timingRelease_=false;
      else if (!timingRelease_) { timingRelease_=true; releaseAt_=now; }
      else if (now-releaseAt_>=30) {
        state=State::WaitStart; relayPermit=true;
      }
      return;
    }
    if (state==State::WaitStart) {
      if (!in.startPressed) timingPress_=false;
      else if (!timingPress_) { timingPress_=true; pressAt_=now; }
      else if (now-pressAt_>=30) { state=State::WaitRelay; relayAt_=now; }
      return;
    }
    if (state==State::WaitRelay) {
      if (in.relayLatched) { state=State::Active; }
      else if (now-relayAt_>=1000) stop();
      return;
    }
    // Camera/target loss inhibits PWM below, but keeps the physical START session.
    // E-stop, power-good, and relay loss still stop the session.
    if (!in.relayLatched) { stop(); return; }
    const bool target=in.cameraFresh && in.targetValid && std::isfinite(in.u) &&
      std::isfinite(in.v) && in.u>=0 && in.u<=31 && in.v>=0 && in.v<=23;
    if (!target || elapsed>50) { pwm=false; timingTarget_=false; return; }
    if (!timingTarget_) { timingTarget_=true; targetAt_=now; }
    if (now-targetAt_<400) { pwm=false; return; }
    const float change=80.0f*elapsed/1000.0f;
    approach(shoulderUs,500+2000*in.v/23,change);
    approach(elbowUs,500+2000*(31-in.u)/31,change);
    pwm=true;
  }
 private:
  bool haveTick_=false, timingRelease_=false, timingPress_=false, timingTarget_=false;
  uint32_t lastTick_=0, releaseAt_=0, pressAt_=0, relayAt_=0, targetAt_=0;
  static void approach(float& current,float target,float step) {
    const float delta=target-current;
    current+=delta>step?step:(delta<-step?-step:delta);
  }
};
}
