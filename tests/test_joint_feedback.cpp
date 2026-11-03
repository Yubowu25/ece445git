#include "../thermal_cam/joint_feedback.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <limits>

namespace {
int checks = 0;
int failures = 0;
constexpr float Degrees = 180.0f / tracking::Pi;

void check(bool condition, const char* description) {
  ++checks;
  if (!condition) {
    ++failures;
    std::fprintf(stderr, "FAIL: %s\n", description);
  }
}

bool near(float actual, float expected, float tolerance = 0.0001f) {
  return std::isfinite(actual) && std::fabs(actual - expected) <= tolerance;
}

bool unchanged(const tracking::FeedbackCalibration& calibration,
               const tracking::FeedbackCalibration& before) {
  return calibration.mv1 == before.mv1 && calibration.mv2 == before.mv2 &&
         calibration.q1deg == before.q1deg && calibration.q2deg == before.q2deg &&
         calibration.calibrated == before.calibrated;
}

void calibrationAndMappingTests() {
  using namespace tracking;
  FeedbackCalibration calibration;
  float angle = 123.0f;
  check(!calibration.calibrated && !calibration.angle(1000.0f, angle) && angle == 123.0f,
        "feedback cannot become measured angle from nominal defaults");
  check(calibration.configure(400.0f, -100.0f, 1600.0f, 20.0f) && calibration.calibrated,
        "well-separated independently measured points configure positive slope");
  check(calibration.angle(400.0f, angle) && near(angle * Degrees, -100.0f),
        "first measured voltage maps to physical shoulder zero convention");
  check(calibration.angle(1600.0f, angle) && near(angle * Degrees, 20.0f),
        "second measured voltage maps to its measured joint angle");
  check(calibration.angle(1000.0f, angle) && near(angle * Degrees, -40.0f),
        "midpoint voltage independently maps to minus 40 degrees");

  for (int millivolts = 400; millivolts <= 1600; millivolts += 10) {
    const float expectedDegrees = -100.0f + static_cast<float>(millivolts - 400) * 0.1f;
    check(calibration.angle(static_cast<float>(millivolts), angle) &&
          near(angle * Degrees, expectedDegrees), "positive-slope measured voltage grid maps consistently");
  }

  FeedbackCalibration reversedPoints;
  check(reversedPoints.configure(1600.0f, 20.0f, 400.0f, -100.0f),
        "calibration point order does not dictate voltage direction");
  check(reversedPoints.angle(1000.0f, angle) && near(angle * Degrees, -40.0f),
        "reversing point order leaves physical mapping unchanged");

  FeedbackCalibration elbow;
  check(elbow.configure(400.0f, 140.0f, 1600.0f, 20.0f),
        "feedback voltage can decrease as physical elbow angle increases");
  check(elbow.angle(1000.0f, angle) && near(angle * Degrees, 80.0f),
        "negative slope maps midpoint to independent 80 degree elbow angle");
  for (int degrees = 20; degrees <= 140; ++degrees) {
    // Independent inverse of the commissioning fixture: V=1800-10*q.
    const float measuredMv = 1800.0f - 10.0f * static_cast<float>(degrees);
    check(elbow.angle(measuredMv, angle) && near(angle * Degrees, static_cast<float>(degrees)),
          "negative-slope inverse voltage fixture returns actual joint angle");
  }

  check(calibration.angle(375.0f, angle) && near(angle * Degrees, -102.5f),
        "exact lower 25 mV noise envelope may extrapolate slightly");
  check(calibration.angle(1625.0f, angle) && near(angle * Degrees, 22.5f),
        "exact upper 25 mV noise envelope may extrapolate slightly");
  const float preserved = angle;
  check(!calibration.angle(374.9f, angle) && angle == preserved,
        "reading beyond lower noise envelope rejects without overwriting last angle");
  check(!calibration.angle(1625.1f, angle) && angle == preserved,
        "reading beyond upper noise envelope rejects without clamping to endpoint");

  FeedbackCalibration fullRange;
  check(fullRange.configure(50.0f, -180.0f, 2200.0f, 180.0f),
        "inclusive ADC and physical angle calibration limits are accepted");
  check(fullRange.angle(50.0f, angle) && near(angle, -Pi), "lower physical limit converts to minus pi");
  check(fullRange.angle(2200.0f, angle) && near(angle, Pi), "upper physical limit converts to pi");
  check(!fullRange.angle(49.9f, angle) && !fullRange.angle(2200.1f, angle),
        "endpoint noise never permits reading outside 50-2200 mV ADC range");

  FeedbackCalibration boundedAngles;
  check(boundedAngles.configure(400.0f, -180.0f, 1600.0f, -60.0f),
        "physical lower-bound fixture configures");
  check(!boundedAngles.angle(375.0f, angle), "noise cannot extrapolate below minus 180 degrees");
  check(boundedAngles.configure(400.0f, 60.0f, 1600.0f, 180.0f),
        "physical upper-bound fixture configures");
  check(!boundedAngles.angle(1625.0f, angle), "noise cannot extrapolate above 180 degrees");
}

void rejectedCalibrationTests() {
  using namespace tracking;
  FeedbackCalibration calibration;
  check(calibration.configure(400.0f, -100.0f, 1600.0f, 20.0f), "rejection fixture starts with valid calibration");
  const FeedbackCalibration original = calibration;
  struct Points { float mv1, q1, mv2, q2; };
  const Points invalid[] = {
    {400.0f, -100.0f, 400.0f, 20.0f},
    {400.0f, -100.0f, 449.9f, 20.0f},
    {400.0f, 0.0f, 1600.0f, 9.9f},
    {400.0f, 0.0f, 1600.0f, 0.0f},
    {49.9f, -100.0f, 1600.0f, 20.0f},
    {400.0f, -100.0f, 2200.1f, 20.0f},
    {400.0f, -180.1f, 1600.0f, 20.0f},
    {400.0f, -100.0f, 1600.0f, 180.1f},
    {400.0f, 0.0f, 450.0f, 50.1f}
  };
  for (const Points& values : invalid) {
    check(!calibration.configure(values.mv1, values.q1, values.mv2, values.q2),
          "singular, narrow, out-of-range or excessive-slope calibration rejected");
    check(unchanged(calibration, original), "invalid replacement does not mutate prior measured calibration");
  }
  const float invalidNumbers[] = {std::numeric_limits<float>::quiet_NaN(),
                                  std::numeric_limits<float>::infinity(),
                                  -std::numeric_limits<float>::infinity()};
  for (float value : invalidNumbers) {
    check(!calibration.configure(value, -100.0f, 1600.0f, 20.0f), "nonfinite first ADC calibration value rejected");
    check(!calibration.configure(400.0f, value, 1600.0f, 20.0f), "nonfinite first measured angle rejected");
    check(!calibration.configure(400.0f, -100.0f, value, 20.0f), "nonfinite second ADC calibration value rejected");
    check(!calibration.configure(400.0f, -100.0f, 1600.0f, value), "nonfinite second measured angle rejected");
    check(unchanged(calibration, original), "nonfinite replacement leaves previous calibration unchanged");
    float angle = 42.0f;
    check(!calibration.angle(value, angle) && angle == 42.0f,
          "nonfinite ADC reading cannot overwrite measured angle");
  }
  FeedbackCalibration exactBounds;
  check(exactBounds.configure(400.0f, 0.0f, 450.0f, 10.0f),
        "exact minimum 50 mV and 10 degree calibration spans accepted");
  check(exactBounds.configure(400.0f, 0.0f, 450.0f, 50.0f),
        "exact maximum slope of one degree per mV accepted");

  float angle = 42.0f;
  calibration.mv2 = calibration.mv1;
  check(!calibration.angle(400.0f, angle) && angle == 42.0f,
        "public-field singular mutation is revalidated at conversion");
  calibration = original;
  calibration.q1deg = std::numeric_limits<float>::quiet_NaN();
  check(!calibration.angle(1000.0f, angle) && angle == 42.0f,
        "public-field nonfinite mutation cannot produce a valid angle");
  calibration = original;
  calibration.calibrated = false;
  check(!calibration.angle(1000.0f, angle), "explicitly invalidated calibration blocks conversion");
}

void freshnessAndCommandTests() {
  using namespace tracking;
  FeedbackSample sample;
  check(!freshFeedback(sample, 0), "uninitialized feedback is invalid even at time zero");
  sample.valid = true;
  sample.joints = Joints{-0.75f, 1.4f};
  sample.sampledAt = 1000U;
  check(freshFeedback(sample, 1000U), "new valid measured sample is fresh");
  check(freshFeedback(sample, 1100U), "exact 100 ms freshness boundary accepted");
  check(!freshFeedback(sample, 1101U), "101 ms old measurement is stale");
  check(freshFeedback(sample, 1050U, 50U) && !freshFeedback(sample, 1051U, 50U),
        "caller can set a stricter freshness window");
  check(!freshFeedback(sample, 999U), "future sample timestamp is not accepted as fresh");
  sample.sampledAt = (std::numeric_limits<uint32_t>::max)() - 50U;
  check(freshFeedback(sample, static_cast<uint32_t>(sample.sampledAt + 100U)),
        "freshness boundary survives millis wraparound");
  check(!freshFeedback(sample, static_cast<uint32_t>(sample.sampledAt + 101U)),
        "stale feedback remains stale across millis wraparound");

  const float invalidNumbers[] = {std::numeric_limits<float>::quiet_NaN(),
                                  std::numeric_limits<float>::infinity(),
                                  -std::numeric_limits<float>::infinity()};
  sample.sampledAt = 1000U;
  for (float value : invalidNumbers) {
    sample.joints = Joints{value, 0.0f};
    check(!freshFeedback(sample, 1000U), "nonfinite measured shoulder rejects whole sample");
    sample.joints = Joints{0.0f, value};
    check(!freshFeedback(sample, 1000U), "nonfinite measured elbow rejects whole sample");
  }

  sample.joints = Joints{0.0f, 0.0f};
  const float tolerance = 5.0f * Pi / 180.0f;
  check(feedbackMatchesCommand(sample, Joints{0.0f, 0.0f}, 1000U), "identical fresh measured and commanded joints match");
  check(feedbackMatchesCommand(sample, Joints{tolerance, -tolerance}, 1000U),
        "exact five degree error boundary accepted on both joints");
  check(!feedbackMatchesCommand(sample, Joints{tolerance + 0.001f, 0.0f}, 1000U),
        "commanded shoulder beyond tolerance does not claim correct position");
  check(!feedbackMatchesCommand(sample, Joints{0.0f, -tolerance - 0.001f}, 1000U),
        "commanded elbow beyond tolerance does not claim correct position");
  check(!feedbackMatchesCommand(sample, Joints{0.0f, 0.0f}, 1101U),
        "a stale sample never confirms even an identical command");
  sample.valid = false;
  check(!feedbackMatchesCommand(sample, Joints{0.0f, 0.0f}, 1000U),
        "invalid sample never confirms command");
  sample.valid = true;
  check(feedbackMatchesCommand(sample, Joints{0.0f, 0.0f}, 1000U, 0.0f) &&
        !feedbackMatchesCommand(sample, Joints{0.00001f, 0.0f}, 1000U, 0.0f),
        "zero tolerance requires exact joint equality");
  check(!feedbackMatchesCommand(sample, Joints{0.0f, 0.0f}, 1000U, -0.1f),
        "negative tolerance rejected");
  for (float value : invalidNumbers) {
    check(!feedbackMatchesCommand(sample, Joints{value, 0.0f}, 1000U), "nonfinite commanded shoulder rejected");
    check(!feedbackMatchesCommand(sample, Joints{0.0f, value}, 1000U), "nonfinite commanded elbow rejected");
    check(!feedbackMatchesCommand(sample, Joints{0.0f, 0.0f}, 1000U, value), "nonfinite match tolerance rejected");
  }
  sample.joints = Joints{-Pi + 0.01f, 0.0f};
  check(!feedbackMatchesCommand(sample, Joints{Pi - 0.01f, 0.0f}, 1000U),
        "travel-limited joints never hide a near-full-turn mismatch with angle wrap");

  FeedbackCalibration shoulder;
  FeedbackCalibration elbow;
  check(shoulder.configure(400.0f, -100.0f, 1600.0f, 20.0f) &&
        elbow.configure(400.0f, 140.0f, 1600.0f, 20.0f), "paired actual-joint fixture calibrates independently");
  sample.valid = shoulder.angle(1000.0f, sample.joints.q1) && elbow.angle(1000.0f, sample.joints.q2);
  sample.sampledAt = 2000U;
  const Joints expected{-40.0f / Degrees, 80.0f / Degrees};
  check(freshFeedback(sample, 2010U) && feedbackMatchesCommand(sample, expected, 2010U, 0.0001f),
        "independent analog readings provide a fresh measured pair matching physical command");
  check(!feedbackMatchesCommand(sample, Joints{expected.q1 + 0.2f, expected.q2}, 2010U),
        "analog measured pair detects a real commanded-versus-measured position mismatch");
}
}  // namespace

int main() {
  calibrationAndMappingTests();
  rejectedCalibrationTests();
  freshnessAndCommandTests();
  std::printf("joint_feedback: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
