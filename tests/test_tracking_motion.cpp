#include "../thermal_cam/tracking_motion.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <limits>

namespace {
int checks = 0;
int failures = 0;
float image[tracking::Pixels];
tracking::DetectionWorkspace workspace;

void check(bool condition, const char* description) {
  ++checks;
  if (!condition) {
    ++failures;
    std::fprintf(stderr, "FAIL: %s\n", description);
  }
}

bool near(float actual, float expected, float tolerance = 0.001f) {
  return std::isfinite(actual) && std::fabs(actual - expected) <= tolerance;
}

bool samePoint(tracking::Point a, tracking::Point b) {
  return near(a.x, b.x, 0.00001f) && near(a.y, b.y, 0.00001f);
}

bool finiteModel(const tracking::MotionController& controller) {
  return tracking::finitePoint(controller.position) &&
         std::isfinite(controller.joints.q1) && std::isfinite(controller.joints.q2);
}

tracking::MotionController armed(uint32_t now = 100) {
  tracking::MotionController controller;
  check(controller.park(tracking::Point{275.0f, 0.0f}), "test fixture parks at workspace center");
  check(controller.start(now, true, true, true), "test fixture explicitly starts");
  return controller;
}

tracking::Point cameraErrorFor(const tracking::MotionController& controller,
                              tracking::Point worldTarget) {
  const tracking::Point benchError{worldTarget.x - controller.position.x,
                                   worldTarget.y - controller.position.y};
  return tracking::rotate(benchError, -controller.cameraHeading());
}

void armingAndStateTests() {
  using namespace tracking;
  MotionController controller;
  check(controller.state == MotionState::Disarmed && !controller.poseConfirmed,
        "boot is disarmed without a confirmed pose");
  check(!controller.start(0, true, true, true), "fresh target alone cannot arm an unparked controller");
  check(!controller.park(Point{100.0f, 0.0f}), "park rejects a point outside required workspace");
  check(!controller.park(Point{std::numeric_limits<float>::quiet_NaN(), 0.0f}),
        "park rejects a nonfinite point");
  check(controller.state == MotionState::Disarmed && !controller.poseConfirmed,
        "invalid park does not establish pose or ready state");
  check(controller.park(Point{275.0f, 0.0f}) && controller.poseConfirmed &&
        controller.state == MotionState::Ready, "valid park establishes ready pose");
  check(!controller.start(100, false, true, true), "arming requires a fresh valid target");
  check(!controller.start(100, true, false, true), "arming requires confirmed calibration");
  check(!controller.start(100, true, true, false), "arming requires a healthy interlock");
  controller.poseConfirmed = false;
  check(!controller.start(100, true, true, true), "arming checks pose confirmation independently");
  controller.poseConfirmed = true;
  check(controller.start(100, true, true, true) && controller.state == MotionState::Track,
        "all arming conditions plus explicit start enter tracking");
  check(!controller.start(101, true, true, true), "start cannot silently restart an active tracking run");
  check(!controller.park(Point{300.0f, 0.0f}), "park cannot overwrite an active pose");

  controller.hold();
  const Point held = controller.position;
  controller.supervise(120, 120, true, true);
  check(controller.state == MotionState::Hold, "returning target does not automatically resume tracking");
  check(!controller.step(Point{10.0f, 0.0f}) && samePoint(held, controller.position),
        "held controller ignores motion steps");
  check(!controller.park(Point{300.0f, 0.0f}), "hold cannot be bypassed with a new park pose");
  check(!controller.start(121, false, true, true), "hold restart still requires target freshness");
  check(controller.start(122, true, true, true), "fresh explicit start resumes held controller");

  controller.stop();
  check(controller.state == MotionState::Disarmed && !controller.poseConfirmed,
        "stop disarms and invalidates commanded pose assumption");
  check(!controller.start(130, true, true, true), "stop requires a new park confirmation");
  check(controller.park(Point{275.0f, 0.0f}), "park is available again after stop");
  controller.fault();
  check(controller.state == MotionState::Fault && !controller.poseConfirmed,
        "fault invalidates pose");
  check(!controller.park(Point{275.0f, 0.0f}) && !controller.start(140, true, true, true),
        "fault blocks park and start until cleared");
  controller.clearFault();
  check(controller.state == MotionState::Disarmed && !controller.poseConfirmed,
        "fault clear returns disarmed, not ready or tracking");
}

void timeoutTests() {
  using namespace tracking;
  MotionController controller = armed(1000);
  controller.supervise(1249, 1000, true, true);
  check(controller.state == MotionState::Track, "249 ms old acquisition remains below stale limit");
  controller.supervise(1250, 1000, true, true);
  check(controller.state == MotionState::Hold, "250 ms acquisition age reaches HOLD deadline");
  controller.supervise(1499, 1000, true, true);
  check(controller.state == MotionState::Hold && controller.poseConfirmed,
        "499 ms outage remains in hold with pose assumption");
  controller.supervise(1500, 1000, true, true);
  check(controller.state == MotionState::Fault && !controller.poseConfirmed,
        "500 ms acquisition age reaches fault deadline");

  controller = armed(1000);
  controller.supervise(1250, 0, false, true);
  check(controller.state == MotionState::Hold, "missing first frame uses start time for HOLD deadline");
  controller.supervise(1500, 0, false, true);
  check(controller.state == MotionState::Fault, "missing first frame reaches fault deadline");

  const uint32_t beforeWrap = (std::numeric_limits<uint32_t>::max)() - 100U;
  controller = armed(beforeWrap);
  controller.supervise(static_cast<uint32_t>(beforeWrap + 249U), beforeWrap, true, true);
  check(controller.state == MotionState::Track, "freshness subtraction works before wrap deadline");
  controller.supervise(static_cast<uint32_t>(beforeWrap + 250U), beforeWrap, true, true);
  check(controller.state == MotionState::Hold, "HOLD deadline survives millis wraparound");
  controller.supervise(static_cast<uint32_t>(beforeWrap + 500U), beforeWrap, true, true);
  check(controller.state == MotionState::Fault, "fault deadline survives millis wraparound");

  controller = armed(beforeWrap);
  controller.supervise(static_cast<uint32_t>(beforeWrap + 250U), 0, false, true);
  check(controller.state == MotionState::Hold, "no-frame fallback time survives millis wraparound");
  controller = armed(200);
  controller.supervise(201, 201, true, false);
  check(controller.state == MotionState::Fault && !controller.poseConfirmed,
        "interlock loss immediately faults even with a fresh frame");
  controller = armed(200);
  controller.hold();
  controller.supervise(201, 201, true, false);
  check(controller.state == MotionState::Fault, "interlock remains effective during hold");

  MotionController disarmed;
  disarmed.supervise(99999, 0, false, false);
  check(disarmed.state == MotionState::Disarmed, "supervisor does not autonomously arm a disarmed unit");
}

void motionValidationTests() {
  using namespace tracking;
  MotionController controller = armed();
  // Independent 90-degree mounting example: camera +x maps to bench +y.
  controller.cameraYawOffset = Pi / 2.0f - controller.joints.q1 - controller.joints.q2;
  const Point target = controller.targetPosition(Point{10.0f, 0.0f});
  check(near(target.x, 275.0f) && near(target.y, 10.0f),
        "camera-frame error rotates into known bench-frame target");

  controller = armed();
  for (int i = 0; i < 20; ++i) {
    const Point camera = rotate(Point{20.0f, 0.0f}, -controller.cameraHeading());
    check(controller.step(camera), "controller develops ordinary motion before deadband test");
  }
  const Point movingPosition = controller.position;
  const Joints movingJoints = controller.joints;
  check(controller.step(Point{0.0f, 0.0f}), "zero error enters deadband without fault");
  check(samePoint(movingPosition, controller.position) &&
        near(movingJoints.q1, controller.joints.q1, 0.000001f) &&
        near(movingJoints.q2, controller.joints.q2, 0.000001f),
        "deadband freezes setpoint immediately rather than coasting");
  check(controller.step(Point{3.0f, 0.0f}) && samePoint(movingPosition, controller.position),
        "exact 3 mm deadband boundary remains frozen");

  const Point badErrors[] = {
    Point{std::numeric_limits<float>::quiet_NaN(), 0.0f},
    Point{0.0f, std::numeric_limits<float>::infinity()},
    Point{std::numeric_limits<float>::max(), std::numeric_limits<float>::max()}
  };
  for (const Point& error : badErrors) {
    controller = armed();
    const Point before = controller.position;
    check(!controller.step(error) && controller.state == MotionState::Hold,
          "nonfinite or overflowing camera error enters hold");
    check(finiteModel(controller) && samePoint(before, controller.position),
          "rejected error cannot commit nonfinite joint or position commands");
  }
  const float invalidTimes[] = {0.0f, -0.02f, 0.051f,
                               std::numeric_limits<float>::quiet_NaN(),
                               std::numeric_limits<float>::infinity()};
  for (float dt : invalidTimes) {
    controller = armed();
    check(!controller.step(Point{10.0f, 0.0f}, dt) && controller.state == MotionState::Hold &&
          finiteModel(controller), "invalid update intervals hold without damaging finite commands");
  }
  controller = armed();
  controller.cameraYawOffset = std::numeric_limits<float>::quiet_NaN();
  check(!controller.step(Point{10.0f, 0.0f}) && controller.state == MotionState::Hold &&
        finiteModel(controller), "nonfinite camera mounting rotation cannot commit motion");

  controller.stop();
  check(controller.park(Point{400.0f, 0.0f}), "outward boundary test starts at reachable edge");
  check(controller.start(100, true, true, true), "outward boundary test starts explicitly");
  const Point boundaryPosition = controller.position;
  const Point outward = rotate(Point{10.0f, 0.0f}, -controller.cameraHeading());
  check(!controller.step(outward) && controller.state == MotionState::Hold,
        "outward step beyond workspace enters hold");
  check(samePoint(boundaryPosition, controller.position), "unreachable next step does not change command");
}

void normalJointLimitTests() {
  using namespace tracking;
  MotionController controller = armed();
  const float dt = 0.020f;
  Joints previousVelocity{0.0f, 0.0f};
  for (int step = 0; step < 100; ++step) {
    const Joints before = controller.joints;
    const Point camera = rotate(Point{20.0f, 0.0f}, -controller.cameraHeading());
    const bool accepted = controller.step(camera, dt);
    check(accepted && controller.state == MotionState::Track, "normal limited step remains tracking");
    const Joints velocity{(controller.joints.q1 - before.q1) / dt,
                          (controller.joints.q2 - before.q2) / dt};
    check(std::fabs(velocity.q1) <= 0.75002f && std::fabs(velocity.q2) <= 0.75002f,
          "normal commanded joint velocities remain within 0.75 rad/s");
    check(std::fabs(velocity.q1 - previousVelocity.q1) / dt <= 1.501f &&
          std::fabs(velocity.q2 - previousVelocity.q2) / dt <= 1.501f,
          "normal commanded joint accelerations remain within 1.5 rad/s^2");
    check(finiteModel(controller) && inWorkspace(controller.position),
          "normal limited step remains finite and inside workspace");
    previousVelocity = velocity;
  }
}

void measuredPoseTests() {
  using namespace tracking;
  MotionController controller = armed();
  const Point commandPosition = controller.position;
  const Joints commandJoints = controller.joints;
  const Joints independentlyMeasured{-Pi / 3.0f, 2.0f * Pi / 3.0f};
  check(controller.observe(independentlyMeasured) && controller.measuredPoseValid,
        "finite measured shoulder and elbow establish an observed pose");
  check(near(controller.measuredPosition.x, 250.0f) && near(controller.measuredPosition.y, 0.0f),
        "known measured minus60 plus120 degree pose gives independent FK at250,0");
  check(near(controller.cameraHeading(), Pi / 3.0f),
        "camera heading uses measured sum of joint angles");
  const Point observedTarget = controller.targetPosition(Point{10.0f, 0.0f});
  check(near(observedTarget.x, 255.0f) && near(observedTarget.y, 8.660254f),
        "target uses measured hood origin and measured 60 degree camera rotation");
  check(samePoint(controller.position, commandPosition) &&
        near(controller.joints.q1, commandJoints.q1) && near(controller.joints.q2, commandJoints.q2) &&
        controller.state == MotionState::Track && controller.poseConfirmed,
        "observing a displaced physical arm does not overwrite command integrator or arming state");

  MotionController reference = armed();
  reference.cameraYawOffset = Pi / 3.0f - reference.joints.q1 - reference.joints.q2;
  check(controller.step(Point{10.0f, 0.0f}) && reference.step(Point{10.0f, 0.0f}) &&
        samePoint(controller.position, reference.position) &&
        near(controller.joints.q1, reference.joints.q1, 0.000001f) &&
        near(controller.joints.q2, reference.joints.q2, 0.000001f),
        "measured heading drives same limited command integration without resetting to measured origin");

  const Point steppedPosition = controller.position;
  const Joints steppedJoints = controller.joints;
  controller.clearObservation();
  check(!controller.measuredPoseValid && samePoint(controller.position, steppedPosition) &&
        near(controller.joints.q1, steppedJoints.q1) && near(controller.joints.q2, steppedJoints.q2),
        "clearing stale observation leaves command integration unchanged");
  check(near(controller.cameraHeading(), controller.joints.q1 + controller.joints.q2) &&
        samePoint(controller.targetPosition(Point{0.0f, 0.0f}), controller.position),
        "cleared observation makes preview geometry fall back to commanded pose");

  const Joints invalid[] = {
    Joints{std::numeric_limits<float>::quiet_NaN(), 0.0f},
    Joints{0.0f, std::numeric_limits<float>::quiet_NaN()},
    Joints{std::numeric_limits<float>::infinity(), 0.0f},
    Joints{0.0f, -std::numeric_limits<float>::infinity()},
    Joints{Pi + 0.001f, 0.0f}, Joints{-Pi - 0.001f, 0.0f},
    Joints{0.0f, Pi + 0.001f}, Joints{0.0f, -Pi - 0.001f}
  };
  for (const Joints& measured : invalid) {
    check(controller.observe(independentlyMeasured), "invalid-observation fixture restores known measured pose");
    check(!controller.observe(measured) && !controller.measuredPoseValid,
          "nonfinite or outside plusminuspi measured angle invalidates observed pose");
    check(samePoint(controller.position, steppedPosition) &&
          near(controller.joints.q1, steppedJoints.q1) && near(controller.joints.q2, steppedJoints.q2),
          "invalid observation cannot corrupt command integrator");
  }
  check(controller.observe(Joints{-Pi, Pi}) && controller.measuredPoseValid,
        "exact physical minuspi and pluspi observation boundaries accepted");
}

void idealClosedLoopTest() {
  using namespace tracking;
  MotionController controller = armed();
  controller.cameraYawOffset = 0.27f;
  const Point stationaryWorldTip{295.0f, 15.0f};
  for (int step = 0; step < 300; ++step) {
    const Point observed = cameraErrorFor(controller, stationaryWorldTip);
    check(controller.step(observed) && controller.state == MotionState::Track,
          "ideal stationary-world-tip closed loop remains tracking");
  }
  const float residual = std::hypot(controller.position.x - stationaryWorldTip.x,
                                    controller.position.y - stationaryWorldTip.y);
  check(residual <= 3.001f, "300 ideal feedback steps converge within 3 mm deadband");
  std::printf("ideal closed loop residual: %.3f mm\n", residual);
}

void syntheticCameraClosedLoopTest() {
  using namespace tracking;
  MotionController controller = armed();
  controller.cameraYawOffset = -0.19f;
  Calibration calibration;
  calibration.confirmed = true;
  const Point stationaryWorldTip{291.0f, 10.0f};
  Detection measured;
  uint32_t lastFrame = 100;
  int acceptedImages = 0;
  for (int step = 0; step < 300; ++step) {
    const uint32_t now = 100U + static_cast<uint32_t>(step) * 20U;
    // 50 Hz motion with a slower thermal measurement every 7 steps (~7.14 Hz).
    // This deliberately exercises sample-and-hold feedback, not a perfect
    // continuously updated sensor. It is not a claim of physical sensor FPS.
    if (step % 7 == 0) {
      const Point error = cameraErrorFor(controller, stationaryWorldTip);
      const float centerU = error.x / calibration.a + 15.5f;
      const float centerV = error.y / calibration.d + 11.5f;
      for (int v = 0; v < Height; ++v) {
        for (int u = 0; u < Width; ++u) {
          const float du = static_cast<float>(u) - centerU;
          const float dv = static_cast<float>(v) - centerV;
          image[v * Width + u] = 25.0f + 230.0f * std::exp(-(du * du + dv * dv) / 2.42f);
        }
      }
      measured = detect(image, calibration, workspace);
      check(measured.valid(), "projected synthetic Gaussian is detected as one usable target");
      if (measured.valid()) ++acceptedImages;
      lastFrame = now;
    }
    controller.supervise(now, lastFrame, true, true);
    check(measured.valid() && controller.step(measured.error) &&
          controller.state == MotionState::Track && finiteModel(controller),
          "synthetic camera plus detector plus motion loop remains finite and tracking");
  }
  const float residual = std::hypot(controller.position.x - stationaryWorldTip.x,
                                    controller.position.y - stationaryWorldTip.y);
  check(acceptedImages == 43, "synthetic closed loop consumes all 43 scheduled thermal images");
  check(residual <= 3.001f, "sampled synthetic thermal loop converges within 3 mm deadband");
  std::printf("synthetic thermal closed loop: %d images, residual %.3f mm\n", acceptedImages, residual);
}
}  // namespace

int main() {
  armingAndStateTests();
  timeoutTests();
  motionValidationTests();
  normalJointLimitTests();
  measuredPoseTests();
  idealClosedLoopTest();
  syntheticCameraClosedLoopTest();
  std::printf("tracking_motion: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
