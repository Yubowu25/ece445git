#define TRACKING_TEST_S3
#include "../thermal_servo_tracker_quickstart/thermal_servo_tracker_quickstart.ino"
#define main manualTrackerTests
#include "test_servo_tracker.cpp"
#undef main

namespace {

void pressStart() {
  stub::digital[StartButton] = LOW;
  relayClosed();
  tick(35);
}

void releaseStartAtPark() {
  stub::digital[StartButton] = HIGH;
  stub::digital[ArmedSense] = HIGH;
  stub::adcMv[MotorSense] = 0;
  tick(20);
  tick(35);
}

void quickstartWorkflow() {
  const Calibration otherSketch{1, {{1400, 1400}, {1600, 1600}}, park, goal, rig};
  Preferences preferences;
  preferences.putBytes("cal", &otherSketch, sizeof otherSketch);
  reboot();
  check(!calibration.valid(), "quickstart has a separate calibration record");
  stub::digital[StartButton] = LOW;
  pdConnected();
  stableTarget();
  tick(40);
  check(mode == Mode::Standby && outputsOff(), "uncommissioned quickstart cannot teach with START held at boot");

  releaseStartAtPark();
  check(stub::digital[ArmPermit] == HIGH && !pwmAttached, "steady released START permits the coil only");
  pressStart();
  check(mode == Mode::Learning && teachingAutomatically && pwmAttached &&
        length(commanded - QuickPark) < 0.01f, "first physical START teaches from the configured park");

  frame({}, tracking::DetectionStatus::NoTarget);
  check(outputsOff() && !calibration.valid() && preferences.getBytesLength("quick-cal") == 0,
        "losing the tip during teaching stops and leaves no quickstart record");
  stableTarget();
  releaseStartAtPark();
  pressStart();
  for (int i = 0; i < 120 && mode == Mode::Learning; ++i) {
    tick(80);
    frame(goal + rig.imageDelta(commanded - park));
  }
  check(calibration.valid() && length(calibration.goal - goal) < 0.01f && outputsOff(),
        "successful teaching estimates the hood pixel and stops before saving");
  check(preferences.getBytesLength("quick-cal") == sizeof(Calibration) &&
        preferences.getBytesLength("cal") == sizeof(Calibration), "both sketches retain their own flash records");
  check(calibration.travel.low.x == 1460 && calibration.travel.high.x == 1540 &&
        calibration.travel.low.y == 1460 && calibration.travel.high.y == 1540, "quickstart travel stays around verified park");

  tick(80);
  check(outputsOff(), "holding the teaching press cannot immediately start tracking");
  releaseStartAtPark();
  pressStart();
  check(mode == Mode::Tracking && pwmAttached, "second physical START tracks without serial");

  reboot();
  pdConnected();
  stableTarget();
  tick(40);
  pressStart();
  check(mode == Mode::Tracking && pwmAttached && !teachingAutomatically,
        "power cycle restores the teach record and needs only one START");

  const Calibration stale{1, {{1480, 1460}, {1560, 1540}}, {1520, 1500}, goal, rig};
  preferences.putBytes("quick-cal", &stale, sizeof stale);
  reboot();
  check(!calibration.valid() && standaloneEnabled, "changing the park preset invalidates its saved teach record");
}

}  // namespace

int main() {
  quickstartWorkflow();
  if (observations) vQueueDelete(observations);
  std::printf("servo_tracker_quickstart: %d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
