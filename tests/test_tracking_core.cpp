#include "../thermal_cam/tracking_core.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {
int checks = 0;
int failures = 0;
float frame[tracking::Pixels];
tracking::DetectionWorkspace scratch;

void check(bool condition, const char* name) {
  ++checks;
  if (!condition) {
    ++failures;
    std::fprintf(stderr, "FAIL: %s\n", name);
  }
}

bool near(float actual, float expected, float tolerance = 0.001f) {
  return std::isfinite(actual) && std::fabs(actual - expected) <= tolerance;
}

void background(float temperature = 25.0f) {
  for (int i = 0; i < tracking::Pixels; ++i) frame[i] = temperature;
}

void rectangle(int x, int y, int width, int height, float temperature = 200.0f) {
  for (int v = y; v < y + height; ++v) {
    for (int u = x; u < x + width; ++u) {
      frame[v * tracking::Width + u] = temperature;
    }
  }
}

void detectionTests() {
  using namespace tracking;
  Calibration calibration;
  background();
  Detection found = detect(frame, calibration, scratch);
  check(found.status == DetectionStatus::NoTarget, "ambient frame has no target");
  check(near(found.threshold, 80.0f), "absolute threshold is 80 C");
  check(!calibration.confirmed, "nominal mapping is unconfirmed");

  rectangle(19, 9, 3, 3);
  frame[10 * Width + 20] = 300.0f;
  found = detect(frame, calibration, scratch);
  check(found.valid(), "single connected hot region accepted for preview");
  check(found.pixels == 9, "region pixel count");
  check(near(found.u, 20.0f) && near(found.v, 10.0f), "symmetric weighted centroid");
  check(near(found.peak, 300.0f), "peak temperature reported");
  check(near(found.error.x, (20.0f - 15.5f) * 104.1f / 32.0f), "nominal raw u to mm");
  check(near(found.error.y, (10.0f - 11.5f) * 63.1f / 24.0f), "nominal raw v to mm");

  calibration.a = 2.0f;
  calibration.b = 0.5f;
  calibration.c = -1.0f;
  calibration.d = 3.0f;
  calibration.offsetX = 1.0f;
  calibration.offsetY = -2.0f;
  found = detect(frame, calibration, scratch);
  check(near(found.error.x, 9.25f) && near(found.error.y, -11.0f),
        "affine axes, cross terms and fixed endpoint offset applied");

  background();
  rectangle(10, 12, 1, 1, 90.0f);
  rectangle(11, 12, 1, 1, 190.0f);
  found = detect(frame, calibration, scratch);
  check(found.valid() && near(found.u, 10.0f + 110.0f / 120.0f),
        "centroid weights use temperature above threshold");

  background();
  rectangle(10, 10, 1, 1);
  rectangle(11, 11, 1, 1);
  found = detect(frame, calibration, scratch);
  check(found.valid() && found.pixels == 2 && near(found.u, 10.5f),
        "diagonal hot pixels form one eight-connected target");

  background();
  rectangle(10, 10, 2, 1);
  rectangle(22, 17, 2, 1);
  check(detect(frame, calibration, scratch).status == DetectionStatus::Ambiguous,
        "two plausible regions rejected rather than choosing hotter region");

  background();
  rectangle(0, 11, 2, 1);
  check(detect(frame, calibration, scratch).status == DetectionStatus::Clipped,
        "edge-clipped region rejected");
  found = detect(frame, calibration, scratch);
  check(!found.valid() && near(found.u, .5f) && near(found.v, 11.0f),
        "partial centroid available for demo without validating arm tracking");
  found = detect(frame, calibration, scratch, true);
  check(found.valid() && near(found.u, .5f), "explicit edge-filter-off accepts border target");
  background();
  rectangle(0, 3, 19, 9);
  check(detect(frame, calibration, scratch).status == DetectionStatus::TooLarge,
        "oversized edge region remains rejected for demo");

  background();
  rectangle(3, 3, 19, 9);
  check(detect(frame, calibration, scratch).status == DetectionStatus::TooLarge,
        "oversized heated region rejected");
  background();
  rectangle(3, 3, 20, 8);
  found = detect(frame, calibration, scratch);
  check(found.valid() && found.pixels == 160, "exact maximum region size is accepted");

  background();
  rectangle(1, 1, 1, 1, 300.0f);
  check(detect(frame, calibration, scratch).status == DetectionStatus::NoTarget,
        "isolated hot pixel is not accepted as tip");
  rectangle(10, 10, 3, 3);
  found = detect(frame, calibration, scratch);
  check(found.valid() && found.pixels == 9 && near(found.u, 11.0f),
        "separate singleton noise does not steer valid target");

  frame[Pixels - 1] = std::numeric_limits<float>::quiet_NaN();
  check(detect(frame, calibration, scratch).status == DetectionStatus::InvalidFrame,
        "one NaN rejects incomplete frame");
  frame[Pixels - 1] = std::numeric_limits<float>::infinity();
  check(detect(frame, calibration, scratch).status == DetectionStatus::InvalidFrame,
        "infinite temperature rejected");
  frame[0] = std::numeric_limits<float>::quiet_NaN();
  found = detect(frame, calibration, scratch);
  check(found.status == DetectionStatus::InvalidFrame && std::isfinite(found.peak),
        "invalid first pixel does not leak NaN to diagnostic peak");
  check(detect(nullptr, calibration, scratch).status == DetectionStatus::InvalidFrame,
        "null frame rejected");

  background(100.0f);
  rectangle(10, 10, 3, 3, 190.0f);
  found = detect(frame, calibration, scratch);
  check(found.valid() && near(found.threshold, 140.0f), "adaptive median plus 40 C threshold");
  background(80.0f);
  check(detect(frame, calibration, scratch).status == DetectionStatus::NoTarget,
        "hot uniform background does not create a target");
  calibration.a = std::numeric_limits<float>::quiet_NaN();
  check(detect(frame, calibration, scratch).status == DetectionStatus::InvalidFrame,
        "nonfinite calibration rejected");
  background();
  rectangle(20, 10, 2, 2);
  calibration.a = std::numeric_limits<float>::max();
  found = detect(frame, calibration, scratch);
  check(found.status == DetectionStatus::InvalidFrame && finitePoint(found.error),
        "overflowed transform is rejected without nonfinite diagnostic error");
}

void kinematicsTests() {
  using namespace tracking;
  const Point known = forward(Joints{0.0f, Pi / 2.0f});
  check(near(known.x, 250.0f) && near(known.y, 250.0f), "known orthogonal arm pose");

  Joints joints{0.0f, 0.0f};
  check(inverse(Point{275.0f, 0.0f}, joints), "center-workspace inverse exists");
  check(near(joints.q1 * 180.0f / Pi, -56.63299f, 0.0001f), "known center shoulder angle");
  check(near(joints.q2 * 180.0f / Pi, 113.26598f, 0.0001f), "known center elbow angle");
  check(inWorkspace(Point{150.0f, -125.0f}) && inWorkspace(Point{400.0f, 125.0f}),
        "workspace includes boundary corners");
  check(!inWorkspace(Point{149.9f, 0.0f}) && !inWorkspace(Point{275.0f, 125.1f}),
        "workspace excludes positions outside rectangle");

  for (int x = 150; x <= 400; x += 10) {
    for (int y = -125; y <= 125; y += 10) {
      const Point target{static_cast<float>(x), static_cast<float>(y)};
      const bool solved = inverse(target, joints);
      check(solved && joints.q2 >= 0.0f, "workspace grid uses reachable positive-elbow solution");
      if (!solved) continue;
      const Point actual = forward(joints);
      check(std::hypot(actual.x - target.x, actual.y - target.y) < 0.001f,
            "workspace grid inverse/forward round-trip below 0.001 mm");
      float shoulder = -1.0f;
      float elbow = -1.0f;
      check(servoPulses(joints, shoulder, elbow) && shoulder >= 500.0f &&
            shoulder <= 2500.0f && elbow >= 500.0f && elbow <= 2500.0f,
            "workspace grid nominal pulses within servo travel");
    }
  }

  joints = Joints{0.25f, 0.5f};
  check(!inverse(Point{500.01f, 0.0f}, joints), "beyond full extension rejected");
  check(near(joints.q1, 0.25f) && near(joints.q2, 0.5f), "failed inverse preserves last command");
  check(!inverse(Point{std::numeric_limits<float>::quiet_NaN(), 0.0f}, joints),
        "NaN target rejected");
  check(inverse(Point{0.0f, 0.0f}, joints) &&
        std::hypot(forward(joints).x, forward(joints).y) < 0.001f,
        "fully folded kinematic boundary returns a finite solution");
  check(inverse(Point{500.0f, 0.0f}, joints) && near(joints.q2, 0.0f),
        "kinematic boundary solvable independently of servo bounds");
  float shoulder = -1.0f;
  float elbow = -1.0f;
  check(!servoPulses(joints, shoulder, elbow), "kinematically reachable but servo-limited pose rejected");
  check(near(shoulder, -1.0f) && near(elbow, -1.0f), "failed pulse conversion preserves outputs");

  joints = Joints{0.0f, Pi / 2.0f};
  check(servoPulses(joints, shoulder, elbow), "known pulse-map pose accepted");
  check(near(shoulder, 2166.6667f, 0.001f) && near(elbow, 1277.7778f, 0.001f),
        "assembly offsets and nominal 500-2500 us map");
  check(!servoPulses(Joints{Pi, Pi / 2.0f}, shoulder, elbow), "out-of-range shoulder rejected");
  check(!servoPulses(Joints{0.0f, std::numeric_limits<float>::infinity()}, shoulder, elbow),
        "nonfinite joint angle rejected");
}
}  // namespace

int main() {
  detectionTests();
  kinematicsTests();
  std::printf("tracking_core: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
