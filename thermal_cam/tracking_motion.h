#pragma once

#include "tracking_core.h"
#include <cmath>
#include <cstdint>

namespace tracking {

enum class MotionState { Disarmed, Ready, Track, Hold, Fault };

inline const char* motionStateName(MotionState state) {
  switch (state) {
    case MotionState::Ready: return "READY";
    case MotionState::Track: return "TRACK";
    case MotionState::Hold: return "HOLD";
    case MotionState::Fault: return "FAULT";
    default: return "DISARMED";
  }
}

inline Point rotate(Point p, float angle) {
  const float c = std::cos(angle), s = std::sin(angle);
  return Point{c * p.x - s * p.y, s * p.x + c * p.y};
}

inline float bounded(float value, float lo, float hi) {
  return value < lo ? lo : (value > hi ? hi : value);
}

// Commanded pose and measured pose are separate. Calibrated FS5115M-FB feedback
// supplies camera geometry; the velocity integrator retains its command state.
class MotionController {
 public:
  MotionState state = MotionState::Disarmed;
  Joints joints{};
  Point position{275.0f, 0.0f};
  bool poseConfirmed = false;
  float cameraYawOffset = 0.0f; // Camera calibration axes relative to link 2.
  Joints measuredJoints{};
  Point measuredPosition{};
  bool measuredPoseValid = false;

  MotionController() { inverse(position, joints); }

  bool park(Point p) {
    if (state == MotionState::Track || state == MotionState::Hold ||
        state == MotionState::Fault || !inWorkspace(p)) return false;
    Joints candidate;
    float u1, u2;
    if (!inverse(p, candidate) || !servoPulses(candidate, u1, u2)) return false;
    position = p;
    joints = candidate;
    poseConfirmed = true;
    resetVelocity();
    state = MotionState::Ready;
    return true;
  }

  bool start(uint32_t now, bool targetFresh, bool calibrationConfirmed,
             bool interlockHealthy) {
    if ((state != MotionState::Ready && state != MotionState::Hold) ||
        !poseConfirmed || !targetFresh || !calibrationConfirmed ||
        !interlockHealthy) return false;
    state = MotionState::Track;
    startedAt_ = now;
    resetVelocity();
    return true;
  }

  void stop() {
    state = MotionState::Disarmed;
    poseConfirmed = false;
    resetVelocity();
  }

  void fault() {
    state = MotionState::Fault;
    poseConfirmed = false;
    resetVelocity();
  }

  void clearFault() {
    if (state == MotionState::Fault) stop();
  }

  void hold() {
    if (state == MotionState::Track) state = MotionState::Hold;
    resetVelocity();
  }

  // Called independently of camera acquisition. Unsigned subtraction also
  // handles millis() wraparound. A missing camera can never block this check.
  void supervise(uint32_t now, uint32_t lastAcquisitionStart,
                 bool haveFrame, bool interlockHealthy) {
    if (state != MotionState::Track && state != MotionState::Hold) return;
    if (!interlockHealthy) { fault(); return; }
    const uint32_t age = haveFrame ? now - lastAcquisitionStart : now - startedAt_;
    if (age >= 500) fault();
    else if (age >= 250) hold();
  }

  bool observe(Joints measured) {
    if (!std::isfinite(measured.q1) || !std::isfinite(measured.q2) ||
        std::fabs(measured.q1) > Pi || std::fabs(measured.q2) > Pi) {
      measuredPoseValid = false;
      return false;
    }
    const Point p = forward(measured);
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      measuredPoseValid = false;
      return false;
    }
    measuredJoints = measured;
    measuredPosition = p;
    measuredPoseValid = true;
    return true;
  }

  void clearObservation() { measuredPoseValid = false; }

  float cameraHeading() const {
    const Joints q = measuredPoseValid ? measuredJoints : joints;
    return q.q1 + q.q2 + cameraYawOffset;
  }

  Point targetPosition(Point cameraError) const {
    const Point e = rotate(cameraError, cameraHeading());
    const Point p = measuredPoseValid ? measuredPosition : position;
    return Point{p.x + e.x, p.y + e.y};
  }

  // 50 Hz commanded-motion prototype. Cartesian *requests* are limited to
  // 60 mm/s and 100 mm/s^2; joint commands to 0.75 rad/s and 1.5 rad/s^2.
  // The physical arm's speed/acceleration still need measurement on the bench.
  bool step(Point cameraError, float dt = 0.020f) {
    if (state != MotionState::Track) return false;
    if (!std::isfinite(cameraError.x) || !std::isfinite(cameraError.y) ||
        !(dt > 0 && dt <= 0.05f)) { hold(); return false; }
    Point e = rotate(cameraError, cameraHeading());
    // Rotation preserves the norm; use the original values so an exactly
    // 3 mm input does not cross the deadband through rotation roundoff.
    const float error = std::hypot(cameraError.x, cameraError.y);
    // Freeze inside the deadband; deliberately do not coast past the target.
    if (error <= 3.0f) { resetVelocity(); return true; }
    Point request{2.0f * e.x, 2.0f * e.y};
    const float speed = std::hypot(request.x, request.y);
    if (speed > 60.0f) { request.x *= 60.0f / speed; request.y *= 60.0f / speed; }
    Point change{request.x - velocity_.x, request.y - velocity_.y};
    const float changeSize = std::hypot(change.x, change.y), maxChange = 100.0f * dt;
    if (changeSize > maxChange) { change.x *= maxChange / changeSize; change.y *= maxChange / changeSize; }
    velocity_.x += change.x;
    velocity_.y += change.y;
    const Point next{position.x + velocity_.x * dt, position.y + velocity_.y * dt};
    Joints desired;
    float u1, u2;
    if (!inWorkspace(next) || !inverse(next, desired) || !servoPulses(desired, u1, u2)) {
      hold();
      return false;
    }
    float w1 = bounded((desired.q1 - joints.q1) / dt, -0.75f, 0.75f);
    float w2 = bounded((desired.q2 - joints.q2) / dt, -0.75f, 0.75f);
    w1 = bounded(w1, jointVelocity_.q1 - 1.5f * dt, jointVelocity_.q1 + 1.5f * dt);
    w2 = bounded(w2, jointVelocity_.q2 - 1.5f * dt, jointVelocity_.q2 + 1.5f * dt);
    Joints candidate{joints.q1 + w1 * dt, joints.q2 + w2 * dt};
    const Point actualCommand = forward(candidate);
    if (!inWorkspace(actualCommand) || !servoPulses(candidate, u1, u2)) {
      hold();
      return false;
    }
    joints = candidate;
    position = actualCommand;
    jointVelocity_ = Joints{w1, w2};
    return true;
  }

 private:
  Point velocity_{};
  Joints jointVelocity_{};
  uint32_t startedAt_ = 0;
  void resetVelocity() { velocity_ = Point{}; jointVelocity_ = Joints{}; }
};

} // namespace tracking
