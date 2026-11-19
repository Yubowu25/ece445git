#define TRACKING_TEST_S3
#include "../thermal_servo_tracker_direct/thermal_servo_tracker_direct.ino"
#define main manualTrackerTests
#include "test_servo_tracker.cpp"
#undef main

namespace {

constexpr Pair low{1440, 1440}, high{1560, 1560};

Pair armEnd(Pair pulses, float& heading, float elbowSign) {
  constexpr float radiansPerUs = 3.14159265f / 2000.0f;
  const float base = -0.61f + (pulses.x - park.x) * radiansPerUs;
  const float elbow = 1.31f + elbowSign * (pulses.y - park.y) * radiansPerUs;
  heading = base + elbow;
  return {340.0f * (std::cos(base) + std::cos(heading)),
          340.0f * (std::sin(base) + std::sin(heading))};
}

Pair imageError(Pair pulses, Pair fixedSpot, float elbowSign, float imageSign) {
  float heading = 0;
  const Pair offset = fixedSpot - armEnd(pulses, heading, elbowSign);
  return {imageSign * (offset.x * std::sin(heading) - offset.y * std::cos(heading)) / 5.0f,
          imageSign * (offset.x * std::cos(heading) + offset.y * std::sin(heading)) / 5.0f};
}

void convergesOnArmModel() {
  const Pair offsets[] = {{-14, -12}, {-14, 12}, {14, -12}, {14, 12}};
  for (float elbowSign : {-1.0f, 1.0f}) {
    for (float imageSign : {-1.0f, 1.0f}) {
      for (Pair offset : offsets) {
        visual_servo::DirectCentering controller;
        float heading = 0;
        const Pair spot = armEnd(park, heading, elbowSign) + offset;
        Pair pulse = park;
        for (int i = 0; i < 150; ++i) {
          Pair next;
          if (!controller.next(imageError(pulse, spot, elbowSign, imageSign), pulse, low, high, next)) break;
          pulse = next;
        }
        check(length(imageError(pulse, spot, elbowSign, imageSign)) <= 0.65f &&
              Travel{low, high}.contains(pulse), "340 mm model centers each quadrant with reversed signs");
      }
    }
  }
}

void reversesAndStopsAtLimits() {
  visual_servo::DirectCentering controller;
  Pair next;
  const Pair error{3, 1};
  check(controller.next(error, park, low, high, next) && next.x < park.x && next.y > park.y,
        "the first correction uses the Board V4 demo directions");
  check(controller.next({4, 2}, next, low, high, next) && length(next - park) < 0.01f,
        "a worsening correction returns to the last successful pulses");
  check(!controller.next({0.3f, -0.4f}, park, low, high, next), "near-center target holds position");

  controller = {};
  Pair activePulse = park;
  for (int i = 0; i < 50; ++i) {
    if (!controller.next(error, activePulse, low, high, next)) break;
    activePulse = next;
  }
  check(controller.limited() && length(activePulse - park) < 0.01f, "no observed improvement eventually holds position");
  check(!controller.next(error, park, low, high, next), "unchanged unresponsive target does not cause oscillation");
  check(controller.next({4, 1}, park, low, high, next), "moved target reopens the search");
}

void flashAndRun() {
  reboot();
  stub::digital[StartButton] = LOW;
  pdConnected();
  for (int i = 0; i < 3; ++i) frame(DirectGoal + Pair{3, 2});
  tick(40);
  check(mode == Mode::Standby && outputsOff(), "boot never moves the arm with START held");
  stub::digital[StartButton] = HIGH;
  tick(20);
  tick(35);
  stub::digital[StartButton] = LOW;
  relayClosed();
  tick(35);
  check(mode == Mode::Centering && pwmAttached && !calibration.valid() &&
        stub::savedPreferences().empty(), "physical START runs without a calibration or serial session");
  tick(200);
  frame(DirectGoal + Pair{3, 2});
  check(commanded.x < park.x && commanded.y > park.y, "off-center frame drives base and elbow incrementally");
  tick(200);
  frame(DirectGoal + Pair{4, 3});
  check(length(commanded - park) < 0.01f, "firmware rolls back worsening physical command");
  frame({}, tracking::DetectionStatus::NoTarget);
  check(outputsOff(), "losing the target disables PWM and releases the relay");
}

}  // namespace

int main() {
  convergesOnArmModel();
  reversesAndStopsAtLimits();
  flashAndRun();
  if (observations) vQueueDelete(observations);
  std::printf("servo_tracker_direct: %d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
