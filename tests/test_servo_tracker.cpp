// Exercise the standalone tracker against GPIO, ADC, camera, and flash doubles.
#define TRACKING_TEST_S3
#include "../thermal_servo_tracker/tracker_firmware.h"

#include <cstdio>
#include <cstdlib>

namespace {

int checks = 0, failures = 0;
const Pair park{1500, 1500}, goal{15, 11};
const Jacobian rig{{-0.12f, 0.06f}, {0.04f, 0.14f}};

void check(bool pass, const char* description) {
  ++checks;
  if (!pass) {
    ++failures;
    std::fprintf(stderr, "FAIL: %s\n", description);
  }
}

void tick(uint32_t elapsed) {
  stub::now += elapsed;
  loop();
}

void send(const char* command) {
  Serial.feed(std::string(command) + '\n');
  tick(1);
}

void frame(Pair pixel, tracking::DetectionStatus status = tracking::DetectionStatus::Valid) {
  const Observation frame{millis(), status, pixel, CameraState::Streaming, 0};
  xQueueOverwrite(observations, &frame);
  loop();
}

bool outputsOff() {
  return stub::digital[ArmPermit] == LOW && stub::digital[PwmEnable] == LOW &&
         !stub::pwmAttached[BasePwm] && !stub::pwmAttached[ElbowPwm];
}

void reboot() {
  if (observations) vQueueDelete(observations);
  stub::reset();
  travel = {};
  calibration = {};
  latest = {};
  standaloneEnabled = false;
  stableFrames = 0;
  lastRailSample = lastStatus = 0;
  vbus = motorVoltage = 0;
  setup();
}

void pdConnected() {
  stub::adcMv[VbusSense] = 1784;  // 15 V on USB VBUS.
  stub::digital[EstopSense] = LOW;
  stub::digital[BuckGood] = HIGH;
  tick(20);
}

void relayClosed() {
  stub::digital[ArmedSense] = LOW;
  stub::adcMv[MotorSense] = 1918;  // 6 V on the switched servo rail.
  tick(20);
}

void stableTarget() {
  for (int i = 0; i < 3; ++i) {
    tick(80);
    frame(goal);
  }
}

void startupPower() {
  reboot();
  stub::adcMv[VbusSense] = 607;  // 5 V logic fallback.
  tick(20);
  check(stub::digital[BuckEnable] == LOW && outputsOff(), "5 V stays logic-only");
  pdConnected();
  check(stub::digital[BuckEnable] == HIGH && outputsOff() && mode == Mode::Off,
        "15 V enables raw 6 V before commissioning, with relay and PWM off");
  stub::digital[StartButton] = LOW;
  stableTarget();
  check(outputsOff(), "a valid target and START cannot move an uncommissioned arm");
  stub::adcMv[VbusSense] = 607;
  tick(20);
  check(stub::digital[BuckEnable] == LOW && outputsOff(), "invalid USB-PD disables raw 6 V");
}

void commissionAndSave() {
  reboot();
  pdConnected();
  send("limits 1400 1600 1400 1600");
  send("enable 1500 1500");
  tick(2);
  tick(30);
  check(stub::digital[ArmPermit] == HIGH && stub::digital[PwmEnable] == LOW,
        "released START permits coil current before the physical press");
  stub::digital[StartButton] = LOW;
  relayClosed();
  tick(10);
  check(!pwmAttached, "a short START press cannot enable PWM even if the relay closes");
  tick(20);
  check(mode == Mode::Manual && pwmAttached && commanded.x == park.x && commanded.y == park.y,
        "debounced START and confirmed motor voltage enable manual park pulses");

  stableTarget();
  send("learn");
  for (int i = 0; i < 120 && mode == Mode::Learning; ++i) {
    tick(80);
    frame(goal + rig.imageDelta(commanded - park));
  }
  check(mode == Mode::Manual && calibration.valid() && length(calibration.goal - goal) < 0.01f,
        "learning teaches the hood pixel and returns to manual mode");
  check(length(calibration.jacobian.base - rig.base) < 0.001f &&
        length(calibration.jacobian.elbow - rig.elbow) < 0.001f, "probes recover both coupled joint directions");
  send("stop");
  send("save");
  check(outputsOff() && stub::digital[BuckEnable] == HIGH && !stub::savedPreferences().empty(),
        "stop releases relay and PWM; save persists calibration independent of raw 6 V");
}

void standaloneTracking() {
  reboot();
  stub::digital[StartButton] = LOW;
  pdConnected();
  stableTarget();
  tick(40);
  check(calibration.valid() && mode == Mode::Standby && outputsOff(),
        "saved calibration restores; START held during boot cannot arm");
  stub::digital[StartButton] = HIGH;
  tick(1);
  tick(12);
  check(outputsOff(), "a short release cannot qualify START");
  tick(30);
  check(stub::digital[ArmPermit] == HIGH, "a sustained release arms the hardware START path");
  stub::digital[StartButton] = LOW;
  tick(2);
  tick(30);
  check(!pwmAttached, "no servo pulses before relay and ADC voltage confirmation");
  relayClosed();
  check(pwmAttached && mode == Mode::Tracking && Serial.input.empty(), "physical START tracks without serial commands");

  const Pair disturbance{3, -2};
  Pair residual = disturbance;
  for (int i = 0; i < 25 && length(residual) > DeadbandPx; ++i) {
    tick(180);
    frame(goal + residual);
    residual = disturbance + rig.imageDelta(commanded - park);
  }
  check(length(residual) <= DeadbandPx && calibration.localTravel().contains(commanded),
        "the fresh-frame pulse integrator centers a coupled target inside travel limits");

  frame({}, tracking::DetectionStatus::NoTarget);
  check(outputsOff(), "target loss drops the relay permit and PWM");
  stub::adcMv[MotorSense] = 0;
  stub::digital[ArmedSense] = HIGH;
  stableTarget();
  tick(40);
  check(outputsOff(), "target recovery cannot restart with START held");
  stub::digital[StartButton] = HIGH;
  tick(1);
  tick(35);
  stub::digital[StartButton] = LOW;
  tick(1);
  tick(35);
  relayClosed();
  check(pwmAttached, "a new physical press restarts a ready tracker");
  stub::digital[EstopSense] = HIGH;
  tick(1);
  check(outputsOff(), "opening E-stop immediately removes PWM and relay permission");
}

void physicalGateTimeout() {
  visual_servo::StartGate gate;
  gate.step(10, true, false, true, false);
  gate.step(40, true, false, true, false);
  gate.step(50, true, true, true, false);
  gate.step(80, true, true, true, false);
  check(!gate.step(1080, true, true, false, true) && !gate.relayPermit(),
        "late relay indication drops the permit at the one-second deadline");
  check(!gate.step(1100, true, true, false, true) && !gate.relayPermit(),
        "held START cannot retry after relay timeout");
}

}  // namespace

int main() {
  startupPower();
  commissionAndSave();
  standaloneTracking();
  physicalGateTimeout();
  if (observations) vQueueDelete(observations);
  std::printf("servo_tracker: %d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
