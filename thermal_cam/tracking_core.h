#ifndef ECE445_TRACKING_CORE_H
#define ECE445_TRACKING_CORE_H

// Pure C++11: shared by the ESP32 sketch and the desktop tests.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace tracking {

constexpr int Width = 32;
constexpr int Height = 24;
constexpr int Pixels = Width * Height;
constexpr float Link1 = 250.0f;  // joint-center to joint-center, mm
constexpr float Link2 = 250.0f;
constexpr float Pi = 3.14159265358979323846f;

struct Point {
  float x;
  float y;
};

struct Joints {
  float q1;  // physical shoulder angle in radians, relative to bench +x
  float q2;  // physical elbow angle in radians, relative to first link
};

struct Calibration {
  // Maps RAW (unmirrored) image coordinates to hood-relative millimeters:
  // x = a*(u-15.5) + b*(v-11.5) + offsetX; y likewise with c,d,offsetY.
  // Nominal FOV scales are useful for preview only. Camera rotation, mounting
  // offset, actual height, pixel axes and working-tip offset must be measured.
  float a = 104.1f / Width;
  float b = 0.0f;
  float c = 0.0f;
  float d = 63.1f / Height;
  float offsetX = 0.0f;
  float offsetY = 0.0f;
  bool confirmed = false;
};

enum class DetectionStatus {
  Valid,
  NoTarget,
  Ambiguous,
  Clipped,
  InvalidFrame,
  TooLarge
};

struct Detection {
  DetectionStatus status = DetectionStatus::NoTarget;
  float u = 0.0f;
  float v = 0.0f;
  float peak = 0.0f;
  float threshold = 80.0f;
  int pixels = 0;
  Point error = {0.0f, 0.0f};

  // Valid means one usable hot region, NOT calibrated working-tip accuracy.
  // Motion code must independently require Calibration::confirmed.
  bool valid() const { return status == DetectionStatus::Valid; }
};

struct DetectionWorkspace {
  // Keep this object global/static on the microcontroller, not on a small task
  // stack. No heap allocations occur during detection.
  float median[Pixels];
  std::uint8_t visited[Pixels];
  std::uint16_t queue[Pixels];
};

inline const char* statusName(DetectionStatus status) {
  switch (status) {
    case DetectionStatus::Valid: return "valid";
    case DetectionStatus::NoTarget: return "no_target";
    case DetectionStatus::Ambiguous: return "ambiguous";
    case DetectionStatus::Clipped: return "clipped";
    case DetectionStatus::InvalidFrame: return "invalid_frame";
    case DetectionStatus::TooLarge: return "too_large";
  }
  return "invalid_frame";
}

inline bool finitePoint(Point p) {
  return std::isfinite(p.x) && std::isfinite(p.y);
}

inline Detection detect(const float* frame, const Calibration& calibration,
                        DetectionWorkspace& scratch, bool allowClipped = false) {
  Detection result;
  if (frame == nullptr || !std::isfinite(calibration.a) ||
      !std::isfinite(calibration.b) || !std::isfinite(calibration.c) ||
      !std::isfinite(calibration.d) || !std::isfinite(calibration.offsetX) ||
      !std::isfinite(calibration.offsetY)) {
    result.status = DetectionStatus::InvalidFrame;
    return result;
  }

  for (int i = 0; i < Pixels; ++i) {
    // A missing complementary subpage (left as NaN by the acquisition code)
    // must not turn into a partly old/partly new accepted image.
    if (!std::isfinite(frame[i])) {
      result.status = DetectionStatus::InvalidFrame;
      return result;
    }
    scratch.median[i] = frame[i];
    scratch.visited[i] = 0;
    result.peak = i == 0 ? frame[i] : (std::max)(result.peak, frame[i]);
  }
  std::sort(scratch.median, scratch.median + Pixels);
  const float median = scratch.median[Pixels / 2 - 1] * 0.5f +
                       scratch.median[Pixels / 2] * 0.5f;
  result.threshold = (std::max)(80.0f, median + 40.0f);
  if (!std::isfinite(result.threshold)) {
    result.status = DetectionStatus::InvalidFrame;
    result.threshold = 80.0f;
    return result;
  }

  int candidates = 0;
  bool selectedClipped = false;
  double selectedWeight = 0.0;
  double selectedU = 0.0;
  double selectedV = 0.0;

  for (int seed = 0; seed < Pixels; ++seed) {
    if (scratch.visited[seed] || frame[seed] <= result.threshold) continue;

    int head = 0;
    int tail = 0;
    bool clipped = false;
    double weight = 0.0;
    double weightedU = 0.0;
    double weightedV = 0.0;
    scratch.queue[tail++] = static_cast<std::uint16_t>(seed);
    scratch.visited[seed] = 1;

    while (head < tail) {
      const int index = scratch.queue[head++];
      const int u = index % Width;
      const int v = index / Width;
      const double w = static_cast<double>(frame[index]) - result.threshold;
      weight += w;
      weightedU += w * u;
      weightedV += w * v;
      clipped = clipped || u == 0 || u == Width - 1 || v == 0 || v == Height - 1;

      // Eight-connectivity keeps a diagonal thin hot tip in a single region.
      for (int dv = -1; dv <= 1; ++dv) {
        for (int du = -1; du <= 1; ++du) {
          if (du == 0 && dv == 0) continue;
          const int nextU = u + du;
          const int nextV = v + dv;
          if (nextU < 0 || nextU >= Width || nextV < 0 || nextV >= Height) continue;
          const int next = nextV * Width + nextU;
          if (!scratch.visited[next] && frame[next] > result.threshold) {
            // Mark on enqueue, so the fixed queue never exceeds Pixels items.
            scratch.visited[next] = 1;
            scratch.queue[tail++] = static_cast<std::uint16_t>(next);
          }
        }
      }
    }

    // Isolated pixels are rejected as noise rather than steering the arm.
    // A genuinely subpixel tip can therefore require a closer camera or a
    // different threshold; characterize this against the real iron tomorrow.
    if (tail < 2) continue;
    ++candidates;
    if (candidates > 1) {
      result.status = DetectionStatus::Ambiguous;
      return result;
    }
    result.pixels = tail;
    selectedClipped = clipped;
    selectedWeight = weight;
    selectedU = weightedU;
    selectedV = weightedV;
  }

  if (candidates == 0) return result;
  if (result.pixels > 160) {
    result.status = DetectionStatus::TooLarge;
    return result;
  }
  result.u = static_cast<float>(selectedU / selectedWeight);
  result.v = static_cast<float>(selectedV / selectedWeight);
  const float du = result.u - (Width - 1) * 0.5f;
  const float dv = result.v - (Height - 1) * 0.5f;
  result.error.x = calibration.a * du + calibration.b * dv + calibration.offsetX;
  result.error.y = calibration.c * du + calibration.d * dv + calibration.offsetY;
  if (!finitePoint(result.error)) {
    result.status = DetectionStatus::InvalidFrame;
    result.error = Point{0.0f, 0.0f};
    return result;
  }
  // This is the hot-region weighted centroid plus a calibrated fixed endpoint
  // offset. It estimates the working tip only after calibration with the real
  // iron at a fixed orientation. The hottest pixel/centroid alone is not proof
  // of tip location; rotating the iron can invalidate that endpoint offset.
  // Preserve the partial centroid for detached-servo demonstrations/display.
  // Clipped remains invalid for calibrated arm motion via valid().
  result.status = selectedClipped && !allowClipped ? DetectionStatus::Clipped : DetectionStatus::Valid;
  return result;
}

inline bool inWorkspace(Point point) {
  return finitePoint(point) && point.x >= 150.0f && point.x <= 400.0f &&
         point.y >= -125.0f && point.y <= 125.0f;
}

inline Point forward(Joints joints) {
  Point point = {
    Link1 * std::cos(joints.q1) + Link2 * std::cos(joints.q1 + joints.q2),
    Link1 * std::sin(joints.q1) + Link2 * std::sin(joints.q1 + joints.q2)
  };
  return point;
}

inline bool inverse(Point point, Joints& output) {
  if (!finitePoint(point)) return false;
  const double x = point.x;
  const double y = point.y;
  const double c2 = (x * x + y * y - Link1 * Link1 - Link2 * Link2) /
                    (2.0 * Link1 * Link2);
  if (c2 < -1.0 || c2 > 1.0) return false;
  const double q2 = std::acos(c2);  // keep the documented positive-elbow branch
  const double q1 = std::atan2(y, x) -
                    std::atan2(Link2 * std::sin(q2), Link1 + Link2 * c2);
  if (!std::isfinite(q1) || !std::isfinite(q2)) return false;
  output.q1 = static_cast<float>(q1);
  output.q2 = static_cast<float>(q2);
  return true;
}

inline bool servoPulses(Joints joints, float& shoulderUs, float& elbowUs) {
  if (!std::isfinite(joints.q1) || !std::isfinite(joints.q2)) return false;
  const float shoulderDegrees = joints.q1 * (180.0f / Pi) + 150.0f;
  const float elbowDegrees = joints.q2 * (180.0f / Pi) - 20.0f;
  if (shoulderDegrees < 0.0f || shoulderDegrees > 180.0f ||
      elbowDegrees < 0.0f || elbowDegrees > 180.0f) return false;
  // Nominal commissioning map only; measured per-joint calibration must
  // replace/adjust these assembly offsets and pulse endpoints if required.
  shoulderUs = 500.0f + (2000.0f / 180.0f) * shoulderDegrees;
  elbowUs = 500.0f + (2000.0f / 180.0f) * elbowDegrees;
  return true;
}

}  // namespace tracking

#endif  // ECE445_TRACKING_CORE_H
