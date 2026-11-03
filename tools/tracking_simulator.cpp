// Run the actual portable detector/controller without a camera or ESP32.
// stdout is a T/D/# recording accepted by thermal_cam/view.py --replay.
// There is no GPIO/serial output backend and no physical servo connection.
#include "../thermal_cam/tracking_motion.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>

namespace {
float image[tracking::Pixels];
tracking::DetectionWorkspace scratch;
constexpr float Degrees = 180.0f / tracking::Pi;

void blob(float u, float v) {
  for (int y = 0; y < tracking::Height; ++y) {
    for (int x = 0; x < tracking::Width; ++x) {
      const float dx = static_cast<float>(x) - u;
      const float dy = static_cast<float>(y) - v;
      const float value = 25.0f + 240.0f * std::exp(-(dx * dx + dy * dy) / 2.42f);
      if (value > image[y * tracking::Width + x]) image[y * tracking::Width + x] = value;
    }
  }
}

bool render(tracking::Point worldTarget, const tracking::MotionController& motion,
            const tracking::Calibration& calibration, bool secondObject) {
  using namespace tracking;
  for (int i = 0; i < Pixels; ++i) image[i] = 25.0f;
  const Point error = rotate(Point{worldTarget.x - motion.position.x,
                                    worldTarget.y - motion.position.y},
                              -motion.cameraHeading());
  const float x = error.x - calibration.offsetX;
  const float y = error.y - calibration.offsetY;
  const float determinant = calibration.a * calibration.d - calibration.b * calibration.c;
  if (!std::isfinite(determinant) || std::fabs(determinant) < 0.001f) return false;
  const float u = 15.5f + (calibration.d * x - calibration.b * y) / determinant;
  const float v = 11.5f + (-calibration.c * x + calibration.a * y) / determinant;
  if (!std::isfinite(u) || !std::isfinite(v)) return false;
  blob(u, v);
  if (secondObject) blob(4.0f, 4.0f);
  return true;
}

void number(float value, bool present = true) {
  if (present && std::isfinite(value)) std::printf("%.3f", static_cast<double>(value));
  else std::printf("null");
}

void writeDiagnostic(const tracking::Detection& detection,
                     const tracking::MotionController& motion) {
  using namespace tracking;
  const bool valid = detection.valid();
  const Point target = motion.targetPosition(detection.error);
  Joints targetJoints{};
  float u1 = 0.0f;
  float u2 = 0.0f;
  const bool pose = motion.poseConfirmed && servoPulses(motion.joints, u1, u2);
  const bool reachable = valid && inWorkspace(target) && inverse(target, targetJoints);
  std::printf("D,{\"state\":\"%s\",\"source\":\"sim\",\"detection\":\"%s\",\"u\":",
              motionStateName(motion.state), statusName(detection.status));
  number(detection.u, valid);
  std::printf(",\"v\":"); number(detection.v, valid);
  std::printf(",\"ex_mm\":"); number(detection.error.x, valid);
  std::printf(",\"ey_mm\":"); number(detection.error.y, valid);
  std::printf(",\"q1_cmd_deg\":"); number(motion.joints.q1 * Degrees, pose);
  std::printf(",\"q2_cmd_deg\":"); number(motion.joints.q2 * Degrees, pose);
  std::printf(",\"servo1_us\":"); number(u1, pose);
  std::printf(",\"servo2_us\":"); number(u2, pose);
  std::printf(",\"q1_target_deg\":"); number(targetJoints.q1 * Degrees, reachable);
  std::printf(",\"q2_target_deg\":"); number(targetJoints.q2 * Degrees, reachable);
  std::printf(",\"actual_joint_feedback\":false,\"calibrated\":false,"
              "\"pose_confirmed\":%s,\"motor_outputs\":false,\"dryrun\":true,"
              "\"stop_input_ok\":true,\"age_ms\":0,\"complete_fps\":7.143,"
              "\"x_cmd_mm\":", pose ? "true" : "false");
  number(motion.position.x);
  std::printf(",\"y_cmd_mm\":"); number(motion.position.y);
  std::printf("}\n");
}

void writeImage() {
  std::printf("T,25.0");
  for (int i = 0; i < tracking::Pixels; ++i) std::printf(",%.1f", static_cast<double>(image[i]));
  std::printf("\n");
}

void usage() {
  std::fprintf(stderr,
    "tracking_simulator [--frames N] [--static]\n"
    "Writes a thermal T/D protocol recording to stdout. No hardware is used.\n"
    "Default: 100 frames, static convergence then gentle circle, a two-object\n"
    "HOLD at frame65 and explicit virtual START after good frames return.\n"
    "--static keeps the world tip stationary and omits the ambiguity scenario.\n");
}
}  // namespace

int main(int argc, char** argv) {
  using namespace tracking;
  int frames = 100;
  bool staticOnly = false;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--static")) staticOnly = true;
    else if (!std::strcmp(argv[i], "--frames") && i + 1 < argc) {
      char* end = nullptr;
      const long parsed = std::strtol(argv[++i], &end, 10);
      if (*end != '\0' || parsed < 1 || parsed > 10000) { usage(); return EXIT_FAILURE; }
      frames = static_cast<int>(parsed);
    } else if (!std::strcmp(argv[i], "--help")) { usage(); return EXIT_SUCCESS; }
    else { usage(); return EXIT_FAILURE; }
  }

  MotionController motion;
  Calibration calibration;  // nominal virtual geometry, intentionally unconfirmed
  if (!motion.park(Point{275.0f, 0.0f})) {
    std::fprintf(stderr, "simulator: failed to establish virtual park pose\n");
    return EXIT_FAILURE;
  }
  std::printf("# NATIVE SIMULATION: actual C++ detector/IK/controller; all physical servo PWM off\n");
  std::printf("# Virtual park (275,0) mm; nominal camera calibration is NOT physical calibration\n");
  std::printf("# 50 Hz virtual motion, thermal image every 140 ms; replay with --replay-fps 7.142857\n");

  Detection detected;
  Point worldTip{290.0f, 5.0f};
  uint32_t lastFrameAt = 0;
  int stableImages = 0;
  int validImages = 0;
  int ambiguousImages = 0;
  int recorded = 0;
  float staticResidual = -1.0f;

  for (int tick = 0; recorded < frames; ++tick) {
    const uint32_t now = static_cast<uint32_t>(tick) * 20U;
    if (tick % 7 == 0) {
      const int frameIndex = recorded;
      if (!staticOnly && now >= 6000U) {
        // Join the stationary point continuously, then follow a slow 10 mm
        // circle: maximum target speed is 4 mm/s in the virtual bench plane.
        const float angle = static_cast<float>(now - 6000U) * 0.0004f;
        worldTip = Point{280.0f + 10.0f * std::cos(angle),
                          5.0f + 10.0f * std::sin(angle)};
        if (frameIndex == 43) std::printf("# SCENARIO: stationary tip begins a slow 10 mm circle\n");
      }
      const bool twoObjects = !staticOnly && frameIndex >= 65 && frameIndex <= 67;
      if (frameIndex == 65 && !staticOnly) {
        std::printf("# SCENARIO: second hot object; detector must reject ambiguity and HOLD\n");
      }
      if (frameIndex == 68 && !staticOnly) {
        std::printf("# SCENARIO: second object removed; target returns, but HOLD must persist\n");
      }
      if (!render(worldTip, motion, calibration, twoObjects)) {
        std::fprintf(stderr, "simulator: virtual camera projection failed\n");
        return EXIT_FAILURE;
      }
      detected = detect(image, calibration, scratch);
      lastFrameAt = now;
      if (detected.valid()) { ++stableImages; ++validImages; }
      else { stableImages = 0; motion.hold(); }
      if (detected.status == DetectionStatus::Ambiguous) ++ambiguousImages;

      if (frameIndex == 2 || (!staticOnly && frameIndex == 73)) {
        // This explicit simulation action mirrors firmware's dryrun command.
        // Virtual geometry bypasses physical calibration/interlock checks;
        // the recording always says calibrated=false and motor_outputs=false.
        std::printf("# SCENARIO: explicit virtual dryrun START after at least three good images\n");
        if (stableImages < 3 || !motion.start(now, detected.valid(), true, true)) {
          std::fprintf(stderr, "simulator: explicit virtual START was rejected\n");
          return EXIT_FAILURE;
        }
      }
      motion.supervise(now, lastFrameAt, true, true);
      writeImage();
      writeDiagnostic(detected, motion);
      if (frameIndex == 42) {
        staticResidual = std::hypot(motion.position.x - 290.0f, motion.position.y - 5.0f);
      }
      ++recorded;
    }
    motion.supervise(now, lastFrameAt, true, true);
    if (motion.state == MotionState::Track && detected.valid()) motion.step(detected.error, 0.020f);
  }

  const float finalError = std::hypot(motion.position.x - worldTip.x, motion.position.y - worldTip.y);
  std::fprintf(stderr,
    "simulator: %d frames, %d valid, %d ambiguous; static residual %.3f mm; final %.3f mm; state %s\n",
    recorded, validImages, ambiguousImages, static_cast<double>(staticResidual),
    static_cast<double>(finalError), motionStateName(motion.state));
  return EXIT_SUCCESS;
}
