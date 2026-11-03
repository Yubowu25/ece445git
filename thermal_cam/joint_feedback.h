#ifndef ECE445_JOINT_FEEDBACK_H
#define ECE445_JOINT_FEEDBACK_H

#include "tracking_core.h"

#include <cmath>
#include <cstdint>

namespace tracking {

// Calibration uses voltage MEASURED AT THE ESP32 ADC NODE AFTER THE DIVIDER,
// not the servo feedback lead's undivided voltage or a nominal datasheet value.
// q1deg/q2deg are independently measured physical arm-joint angles, including
// the installed horn/shaft zero and direction. Calibrate each joint separately.
struct FeedbackCalibration {
  float mv1 = 0.0f;
  float q1deg = 0.0f;
  float mv2 = 0.0f;
  float q2deg = 0.0f;
  bool calibrated = false;

  // On rejection leave the previous calibration unchanged. Callers must check
  // the return value; a rejected replacement does not validate its new values.
  bool configure(float firstMv, float firstDegrees, float secondMv, float secondDegrees) {
    if (!validPoints(firstMv, firstDegrees, secondMv, secondDegrees)) return false;
    mv1 = firstMv;
    q1deg = firstDegrees;
    mv2 = secondMv;
    q2deg = secondDegrees;
    calibrated = true;
    return true;
  }

  // A 25 mV endpoint envelope accommodates measurement noise. Readings beyond
  // that envelope, outside the ADC commissioning range, or implying physical
  // angles beyond +/-180 degrees are invalid, not clamped to a plausible pose.
  // A failed conversion leaves the supplied radians value unchanged.
  bool angle(float millivolts, float& radians) const {
    if (!calibrated || !validPoints(mv1, q1deg, mv2, q2deg) ||
        !std::isfinite(millivolts) || millivolts < 50.0f || millivolts > 2200.0f) return false;
    const float lower = mv1 < mv2 ? mv1 : mv2;
    const float upper = mv1 > mv2 ? mv1 : mv2;
    if (millivolts < lower - 25.0f || millivolts > upper + 25.0f) return false;
    const double degrees = static_cast<double>(q1deg) +
      (static_cast<double>(millivolts) - mv1) *
      (static_cast<double>(q2deg) - q1deg) /
      (static_cast<double>(mv2) - mv1);
    if (!std::isfinite(degrees) || degrees < -180.0 || degrees > 180.0) return false;
    const float converted = static_cast<float>(degrees * static_cast<double>(Pi) / 180.0);
    if (!std::isfinite(converted)) return false;
    radians = converted;
    return true;
  }

 private:
  static bool validPoints(float firstMv, float firstDegrees,
                          float secondMv, float secondDegrees) {
    if (!std::isfinite(firstMv) || !std::isfinite(firstDegrees) ||
        !std::isfinite(secondMv) || !std::isfinite(secondDegrees)) return false;
    if (firstMv < 50.0f || firstMv > 2200.0f || secondMv < 50.0f || secondMv > 2200.0f ||
        firstDegrees < -180.0f || firstDegrees > 180.0f ||
        secondDegrees < -180.0f || secondDegrees > 180.0f) return false;
    const double voltageSpan = std::fabs(static_cast<double>(secondMv) - firstMv);
    const double angleSpan = std::fabs(static_cast<double>(secondDegrees) - firstDegrees);
    // Reject close or effectively singular commissioning points. Both voltage
    // directions are valid; a slope above 1 degree/mV is not a usable angle
    // measurement at the ADC node and is rejected as likely bad calibration.
    return voltageSpan >= 50.0 && angleSpan >= 10.0 && angleSpan / voltageSpan <= 1.0;
  }
};

struct FeedbackSample {
  Joints joints{};
  bool valid = false;
  uint32_t sampledAt = 0;
};

inline bool freshFeedback(const FeedbackSample& sample, uint32_t now, uint32_t maxAge = 100U) {
  // Unsigned subtraction makes the age check valid across millis() wrap.
  return sample.valid && std::isfinite(sample.joints.q1) && std::isfinite(sample.joints.q2) &&
         static_cast<uint32_t>(now - sample.sampledAt) <= maxAge;
}

inline bool feedbackMatchesCommand(const FeedbackSample& sample, Joints command,
                                   uint32_t now, float toleranceRad = 5.0f * Pi / 180.0f) {
  if (!freshFeedback(sample, now) || !std::isfinite(command.q1) || !std::isfinite(command.q2) ||
      !std::isfinite(toleranceRad) || toleranceRad < 0.0f) return false;
  // These are travel-limited physical joints, not continuously wrapping yaw.
  // Compare directly; do not hide a near-full-turn mismatch using angle wrap.
  return std::fabs(static_cast<double>(sample.joints.q1) - command.q1) <= toleranceRad &&
         std::fabs(static_cast<double>(sample.joints.q2) - command.q2) <= toleranceRad;
}

}  // namespace tracking

#endif  // ECE445_JOINT_FEEDBACK_H
