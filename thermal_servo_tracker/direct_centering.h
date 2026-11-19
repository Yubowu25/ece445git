#pragma once

#include "visual_servo.h"

namespace visual_servo {

// Raw image error is the only positioning feedback needed during tracking.
class DirectCentering {
 public:
  bool limited() const { return phase_ == Phase::Blocked; }

  bool next(Pair error, Pair pulse, Pair low, Pair high, Pair& output) {
    const float distance = length(error);
    const bool centered = distance <= 0.65f;
    if (phase_ == Phase::Trial) {
      if (centered || distance + 0.10f < length(anchorError_)) {
        // Keep an improving move. Try its direction first at the next pose.
        preferred_ = tried_;
        resetSearch();
      } else {
        phase_ = Phase::Return;
        output = anchor_;
        return true;
      }
    }

    if (centered) {
      resetSearch();
      return false;
    }
    if (phase_ == Phase::Blocked || phase_ == Phase::Return) {
      const bool targetShifted = length(error - anchorError_) >= 0.85f;
      if (phase_ == Phase::Blocked && !targetShifted) return false;
      if (targetShifted) resetSearch();
      else anchorError_ = error;
    }

    if (index_ == 0) {
      anchor_ = pulse;
      anchorError_ = error;
      orderDirections(error);
    }
    while (index_ < 2 * DirectionCount) {
      const float scale = index_ < DirectionCount ? 1.0f : 0.5f;
      tried_ = directions_[index_ % DirectionCount];
      ++index_;
      // Each joint gets the same nominal contribution to XY travel. Split the
      // step budget across the two axes for a coupled move.
      const float budget = scale / (std::fabs(tried_.x) + std::fabs(tried_.y));
      const Pair step{tried_.x * BaseStepUs * budget, tried_.y * ElbowStepUs * budget};
      output = {clip(anchor_.x + step.x, low.x, high.x), clip(anchor_.y + step.y, low.y, high.y)};
      if (length(output - anchor_) >= 1.0f) {
        phase_ = Phase::Trial;
        return true;
      }
    }

    anchorError_ = error;
    preferred_ = {};
    phase_ = Phase::Blocked;
    return false;
  }

 private:
  enum class Phase { Baseline, Trial, Return, Blocked };
  static constexpr int DirectionCount = 8;
  static constexpr float LinkMm = 340.0f;
  static constexpr float RadiansPerUs = 3.14159265f / 2000.0f;
  static constexpr float TipStepMm = 8.0f;
  static constexpr float BaseStepUs = TipStepMm / (2.0f * LinkMm * RadiansPerUs);
  static constexpr float ElbowStepUs = TipStepMm / (LinkMm * RadiansPerUs);

  Phase phase_ = Phase::Baseline;
  Pair anchor_{}, anchorError_{}, tried_{}, preferred_{};
  Pair directions_[DirectionCount]{};
  int index_ = 0;

  static float clip(float value, float low, float high) {
    return std::fmax(low, std::fmin(high, value));
  }

  void resetSearch() {
    phase_ = Phase::Baseline;
    index_ = 0;
  }

  void orderDirections(Pair error) {
    // Match the previous Board V4 demo's starting directions: servo 2 uses
    // mirrored u and servo 1 uses raw v. Trial results verify the actual sign.
    const float base = error.x >= 0 ? -1.0f : 1.0f;
    const float elbow = error.y >= 0 ? 1.0f : -1.0f;
    const Pair candidates[DirectionCount] = {{base, elbow}, {base, 0}, {0, elbow},
      {-base, elbow}, {base, -elbow}, {-base, 0}, {0, -elbow}, {-base, -elbow}};
    int count = 0;
    if (preferred_.x || preferred_.y) directions_[count++] = preferred_;
    for (const Pair candidate : candidates) {
      if (candidate.x != preferred_.x || candidate.y != preferred_.y) directions_[count++] = candidate;
    }
  }
};

}  // namespace visual_servo
