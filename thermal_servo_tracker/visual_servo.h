#pragma once

#include <cmath>

namespace visual_servo {

struct Pair {
  float x;
  float y;
};

inline Pair operator+(Pair a, Pair b) { return {a.x + b.x, a.y + b.y}; }
inline Pair operator-(Pair a, Pair b) { return {a.x - b.x, a.y - b.y}; }
inline Pair operator*(Pair a, float scale) { return {a.x * scale, a.y * scale}; }
inline float dot(Pair a, Pair b) { return a.x * b.x + a.y * b.y; }
inline float length(Pair a) { return std::hypot(a.x, a.y); }

struct Jacobian {
  Pair base;   // Change in raw (u,v) per microsecond on servo 2.
  Pair elbow;  // Change in raw (u,v) per microsecond on servo 1.

  bool usable() const {
    const float baseSize = length(base);
    const float elbowSize = length(elbow);
    const float area = std::fabs(base.x * elbow.y - base.y * elbow.x);
    return baseSize >= 0.018f && baseSize <= 1.0f &&
           elbowSize >= 0.018f && elbowSize <= 1.0f &&
           area >= 0.22f * baseSize * elbowSize;
  }

  Pair correction(Pair error, float gain, float maxStep) const {
    // Solve the damped least-squares system (J'J + lambda^2 I) dp = -gain J'e.
    constexpr float damping = 0.012f;
    const float a = dot(base, base) + damping * damping;
    const float b = dot(base, elbow);
    const float d = dot(elbow, elbow) + damping * damping;
    const float rhsBase = -gain * dot(base, error);
    const float rhsElbow = -gain * dot(elbow, error);
    const float det = a * d - b * b;
    Pair step{(d * rhsBase - b * rhsElbow) / det,
              (a * rhsElbow - b * rhsBase) / det};
    const float largest = std::fmax(std::fabs(step.x), std::fabs(step.y));
    return largest > maxStep ? step * (maxStep / largest) : step;
  }

  Pair imageDelta(Pair pulses) const { return base * pulses.x + elbow * pulses.y; }
};

}  // namespace visual_servo
