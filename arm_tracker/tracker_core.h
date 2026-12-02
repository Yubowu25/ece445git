#ifndef ARM_TRACKER_CORE_H
#define ARM_TRACKER_CORE_H

// Board V4 fume-hood arm: all decision logic, with no Arduino dependencies.
// arm_tracker.ino feeds it pin states, feedback voltages and camera frames and
// applies its outputs. tests/test_arm_tracker.cpp runs this same code against a
// simulated arm. Plain C++11 so both builds accept it.
//
// Joint order everywhere is [Base, Elbow]:
//   Base  = servo 2 (J9, upright, on the base pole)
//   Elbow = servo 1 (J8, mounted upside down)
// Positions are servo pulse widths in microseconds ("us"). Nothing here assumes
// link lengths, servo direction or camera orientation: the probe measures how
// each joint moves the hot spot in the image, and tracking inverts that.

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace armtracker {

const int ImgW = 32;
const int ImgH = 24;
const int ImgN = ImgW * ImgH;
const int Base = 0;
const int Elbow = 1;
const float HardMinUs = 500.0f;
const float HardMaxUs = 2500.0f;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline bool isNum(float v) { return std::isfinite(v); }
// Elapsed milliseconds that stays correct across millis() rollover and when
// the two timestamps come from different tasks (may be slightly negative).
inline int32_t msSince(uint32_t now, uint32_t then) { return static_cast<int32_t>(now - then); }

struct V2 {
  float x;  // base pulse, or image u
  float y;  // elbow pulse, or image v
};
inline V2 v2(float x, float y) { V2 r; r.x = x; r.y = y; return r; }
inline V2 operator+(V2 a, V2 b) { return v2(a.x + b.x, a.y + b.y); }
inline V2 operator-(V2 a, V2 b) { return v2(a.x - b.x, a.y - b.y); }
inline V2 operator*(V2 a, float s) { return v2(a.x * s, a.y * s); }
inline float norm(V2 a) { return std::sqrt(a.x * a.x + a.y * a.y); }
inline float axis(V2 a, int joint) { return joint == Base ? a.x : a.y; }
inline V2 withAxis(V2 a, int joint, float value) {
  if (joint == Base) a.x = value; else a.y = value;
  return a;
}

// Image Jacobian in pixels per microsecond:
//   [du]   [a b] [dBase ]
//   [dv] = [c d] [dElbow]
struct Mat2 {
  float a, b, c, d;
};
inline Mat2 mat2(float a, float b, float c, float d) { Mat2 m; m.a = a; m.b = b; m.c = c; m.d = d; return m; }
inline V2 column(const Mat2& m, int joint) { return joint == Base ? v2(m.a, m.c) : v2(m.b, m.d); }
inline Mat2 lerp(const Mat2& p, const Mat2& q, float t) {
  return mat2(p.a + (q.a - p.a) * t, p.b + (q.b - p.b) * t, p.c + (q.c - p.c) * t, p.d + (q.d - p.d) * t);
}
// Damped least squares solve of J*dq = e. The damping keeps the answer bounded
// when the two joints move the spot along nearly the same line (arm straight).
inline V2 solveDamped(const Mat2& J, V2 e, float damping) {
  const float a = J.a * J.a + J.c * J.c + damping * damping;
  const float b = J.a * J.b + J.c * J.d;
  const float d = J.b * J.b + J.d * J.d + damping * damping;
  const float r0 = J.a * e.x + J.c * e.y;
  const float r1 = J.b * e.x + J.d * e.y;
  const float det = a * d - b * b;
  return v2((d * r0 - b * r1) / det, (a * r1 - b * r0) / det);
}

// ------------------------------------------------------------ hot-spot detector

struct Blob {
  bool frameOk;    // enough finite pixels to trust this frame
  bool valid;      // a hot spot was found
  bool clipped;    // spot touches the image border, so its centroid is biased inward
  float u, v;      // centroid in pixels (0..31, 0..23)
  float peak;      // hottest accepted pixel, deg C
  float ambient;   // frame median, deg C
  float threshold; // region membership threshold, deg C
  int pixels;      // region size
};
inline Blob emptyBlob() {
  Blob b;
  b.frameOk = b.valid = b.clipped = false;
  b.u = b.v = b.peak = b.ambient = b.threshold = 0.0f;
  b.pixels = 0;
  return b;
}

struct DetectScratch {  // keep static: too large for a task stack
  float sorted[ImgN];
  uint8_t mark[ImgN];
  uint16_t queue[ImgN];
};

// Finds the hottest connected region. The threshold rides between the frame
// median and the peak, so it localises the hottest part of the iron whatever
// its apparent temperature, and warm hands or parts never qualify unless the
// peak itself clears minTempC.
inline Blob detectHotSpot(const float* frame, float minTempC, float blobFrac, int maxPixels,
                          DetectScratch& s) {
  Blob out = emptyBlob();
  if (frame == nullptr) return out;
  int finiteCount = 0;
  for (int i = 0; i < ImgN; ++i) {
    if (isNum(frame[i])) s.sorted[finiteCount++] = frame[i];
  }
  if (finiteCount < ImgN * 9 / 10) return out;
  std::nth_element(s.sorted, s.sorted + finiteCount / 2, s.sorted + finiteCount);
  out.ambient = s.sorted[finiteCount / 2];
  out.frameOk = true;
  std::memset(s.mark, 0, sizeof s.mark);  // 0 untouched, 1 region, 2 rejected glitch, 3 rim
  blobFrac = clampf(blobFrac, 0.05f, 0.95f);

  for (int attempt = 0; attempt < 6; ++attempt) {
    int best = -1;
    float peak = 0.0f;
    for (int i = 0; i < ImgN; ++i) {
      if (s.mark[i] == 2 || !isNum(frame[i])) continue;
      if (best < 0 || frame[i] > peak) { peak = frame[i]; best = i; }
    }
    if (best < 0) return out;
    out.peak = peak;
    const float rise = peak - out.ambient;
    if (peak < minTempC || rise < 5.0f) return out;

    // The lens blurs a real source into its neighbours. A hot pixel whose
    // neighbours are all at ambient is a sensor glitch, not the iron.
    const int bu = best % ImgW, bv = best / ImgW;
    bool warmNeighbour = false;
    for (int dv = -1; dv <= 1; ++dv) {
      for (int du = -1; du <= 1; ++du) {
        const int nu = bu + du, nv = bv + dv;
        if ((du == 0 && dv == 0) || nu < 0 || nu >= ImgW || nv < 0 || nv >= ImgH) continue;
        const float t = frame[nv * ImgW + nu];
        if (isNum(t) && t >= out.ambient + 0.2f * rise) warmNeighbour = true;
      }
    }
    if (!warmNeighbour) { s.mark[best] = 2; continue; }

    const float threshold = out.ambient + blobFrac * rise;
    int head = 0, tail = 0;
    bool clipped = false;
    s.queue[tail++] = static_cast<uint16_t>(best);
    s.mark[best] = 1;
    while (head < tail) {
      const int index = s.queue[head++];
      const int u = index % ImgW, v = index / ImgW;
      if (u == 0 || u == ImgW - 1 || v == 0 || v == ImgH - 1) clipped = true;
      for (int dv = -1; dv <= 1; ++dv) {
        for (int du = -1; du <= 1; ++du) {
          const int nu = u + du, nv = v + dv;
          if ((du == 0 && dv == 0) || nu < 0 || nu >= ImgW || nv < 0 || nv >= ImgH) continue;
          const int next = nv * ImgW + nu;
          if (s.mark[next] == 0 && isNum(frame[next]) && frame[next] >= threshold) {
            s.mark[next] = 1;
            s.queue[tail++] = static_cast<uint16_t>(next);
          }
        }
      }
    }
    out.threshold = threshold;
    out.pixels = tail;
    if (tail > maxPixels) return out;

    // Centroid over the region plus a one-pixel rim, weighted by temperature
    // above a low floor. The rim gives sub-pixel resolution for a small spot,
    // which is what keeps the arm from twitching between whole pixels.
    const float floorTemp = out.ambient + 0.15f * rise;
    double sw = 0.0, su = 0.0, sv = 0.0;
    for (int k = 0; k < tail; ++k) {
      const int index = s.queue[k];
      const int u = index % ImgW, v = index / ImgW;
      for (int dv = -1; dv <= 1; ++dv) {
        for (int du = -1; du <= 1; ++du) {
          const int nu = u + du, nv = v + dv;
          if (nu < 0 || nu >= ImgW || nv < 0 || nv >= ImgH) continue;
          const int next = nv * ImgW + nu;
          const bool self = du == 0 && dv == 0;
          // Region pixels are counted on their own visit, rim pixels once,
          // rejected glitch pixels never.
          if (!self && s.mark[next] != 0) continue;
          if (!self) s.mark[next] = 3;
          if (!isNum(frame[next])) continue;
          const double w = static_cast<double>(frame[next]) - floorTemp;
          if (w <= 0.0) continue;
          sw += w;
          su += w * nu;
          sv += w * nv;
        }
      }
    }
    if (sw <= 0.0) return out;
    out.u = static_cast<float>(su / sw);
    out.v = static_cast<float>(sv / sw);
    out.clipped = clipped;
    out.valid = true;
    return out;
  }
  return out;
}

// ------------------------------------------------------------------ parameters

const int MaxProbes = 4;

struct ProbePoint {
  float baseUs;   // pose the probe was taken at
  float elbowUs;
  Mat2 J;         // measured px/us at that pose
};

// Everything tunable or learned. Only 4-byte fields, so the struct has no
// padding and can be checksummed and stored in flash as one blob.
struct Params {
  // detection
  float minTempC, blobFrac, maxPixels;
  // aim point and rest zone, pixels
  float aimU, aimV, zoneIn, zoneOut;
  // motion
  float speed, accel, response, smooth, lostMs;
  // behaviour
  float autoTrack;
  // feedback use
  float stallUs, stallMs, servoLagMs, frameLagMs, poseFromFb;
  // probe
  float probeShiftPx, probeMaxUs;
  // workaround for a damaged elbow servo (0 = off)
  float elbowStepUs;
  // learned / set from the page rather than by slider
  float minUs[2], maxUs[2], parkUs[2];
  float fbSlope[2], fbOffset[2];  // feedback mV = slope * us + offset
  float fbValid;
  int32_t probeCount;
  ProbePoint probes[MaxProbes];
};

struct ParamInfo {
  const char* key;
  const char* label;
  const char* unit;
  const char* group;
  const char* help;
  float Params::* field;
  float lo, hi, step, def;
};

inline const ParamInfo* paramTable(int* count) {
  static const ParamInfo table[] = {
    {"minTempC", "Hot-spot minimum", "C", "Detection",
     "Hottest pixel must exceed this to count as the iron. Lower if the iron is not picked up; raise if other warm things are.",
     &Params::minTempC, 35.0f, 250.0f, 1.0f, 70.0f},
    {"blobFrac", "Spot tightness", "", "Detection",
     "How close to the peak a pixel must be to join the spot. Higher follows only the hottest part of the iron.",
     &Params::blobFrac, 0.2f, 0.9f, 0.05f, 0.5f},
    {"maxPixels", "Largest spot", "px", "Detection",
     "Bigger hot regions are ignored (something large and hot filling the view).",
     &Params::maxPixels, 10.0f, 400.0f, 5.0f, 150.0f},
    {"zoneOut", "Rest zone radius", "px", "Centre zone",
     "The arm stays still while the spot is within this distance of the aim point. Bigger = calmer arm.",
     &Params::zoneOut, 1.0f, 10.0f, 0.1f, 3.0f},
    {"zoneIn", "Re-centre to within", "px", "Centre zone",
     "Once the spot leaves the rest zone the arm brings it back to within this distance. Below about 1 px the servos start to hunt.",
     &Params::zoneIn, 0.3f, 6.0f, 0.1f, 1.2f},
    {"speed", "Max speed", "us/s", "Motion",
     "Top joint speed. 100 us/s is 9 deg/s, roughly 5 cm/s at the hood for the elbow and up to 10 cm/s for the base.",
     &Params::speed, 20.0f, 3000.0f, 10.0f, 140.0f},
    {"accel", "Acceleration", "us/s2", "Motion",
     "How quickly the arm speeds up and slows down. Lower = gentler starts and stops, less wobble.",
     &Params::accel, 50.0f, 20000.0f, 50.0f, 350.0f},
    {"response", "Approach gain", "1/s", "Motion",
     "How hard the last part of a move is driven. Lower = softer landing; higher = quicker but may overshoot.",
     &Params::response, 1.0f, 10.0f, 0.5f, 4.0f},
    {"smooth", "Frame weight", "", "Motion",
     "How much each new camera frame moves the target estimate. Lower = smoother and slower to react to the iron.",
     &Params::smooth, 0.1f, 1.0f, 0.05f, 0.4f},
    {"lostMs", "Lost-target hold", "ms", "Motion",
     "How long the spot may vanish before the arm stops where it is.",
     &Params::lostMs, 200.0f, 3000.0f, 100.0f, 700.0f},
    {"autoTrack", "Track on START", "", "Behaviour",
     "After a probe is saved, pressing the physical START button begins tracking with no web page needed.",
     &Params::autoTrack, 0.0f, 1.0f, 1.0f, 1.0f},
    {"stallUs", "Stall threshold", "us", "Feedback",
     "Servo power is cut if a joint stays this far from its command (arm forced or blocked). 0 disables.",
     &Params::stallUs, 0.0f, 400.0f, 10.0f, 60.0f},
    {"stallMs", "Stall time", "ms", "Feedback",
     "How long the stall threshold must be exceeded before servo power is cut.",
     &Params::stallMs, 200.0f, 3000.0f, 100.0f, 800.0f},
    {"servoLagMs", "Servo lag", "ms", "Feedback",
     "How far the joints trail their command. Measured automatically by the feedback calibration.",
     &Params::servoLagMs, 0.0f, 300.0f, 5.0f, 70.0f},
    {"frameLagMs", "Camera lag", "ms", "Feedback",
     "Age of a thermal frame when it arrives. Raise if the arm overshoots on fast moves, lower if it stops short.",
     &Params::frameLagMs, 0.0f, 300.0f, 5.0f, 90.0f},
    {"poseFromFb", "Pose from feedback", "", "Feedback",
     "Use measured joint feedback instead of the delayed command to place each camera frame. Try it only if the feedback trace is clean.",
     &Params::poseFromFb, 0.0f, 1.0f, 1.0f, 0.0f},
    {"probeShiftPx", "Probe shift", "px", "Probe",
     "How far each probe move should push the spot across the image.",
     &Params::probeShiftPx, 2.0f, 8.0f, 0.5f, 3.5f},
    {"probeMaxUs", "Probe max step", "us", "Probe",
     "Largest joint step the probe may use.",
     &Params::probeMaxUs, 15.0f, 120.0f, 5.0f, 60.0f},
    {"elbowStepUs", "Elbow coarse step", "us", "Damaged elbow servo",
     "For an elbow servo that ignores small commands: its pulse then changes only in jumps of at least this size. 0 = normal smooth motion. Use the smallest value the servo reliably answers, and keep the rest zone big enough to cover one jump.",
     &Params::elbowStepUs, 0.0f, 150.0f, 5.0f, 0.0f},
  };
  *count = static_cast<int>(sizeof table / sizeof table[0]);
  return table;
}

inline Params defaultParams() {
  Params p;
  std::memset(&p, 0, sizeof p);
  int count = 0;
  const ParamInfo* table = paramTable(&count);
  for (int i = 0; i < count; ++i) p.*(table[i].field) = table[i].def;
  p.aimU = (ImgW - 1) * 0.5f;
  p.aimV = (ImgH - 1) * 0.5f;
  for (int j = 0; j < 2; ++j) {
    // Deliberately narrow until the real travel is set by jogging.
    p.minUs[j] = 1300.0f;
    p.maxUs[j] = 1700.0f;
    p.parkUs[j] = 1500.0f;
  }
  return p;
}

// Forces anything loaded from flash or typed into the page into a usable range.
inline void sanitize(Params& p) {
  const Params fallback = defaultParams();
  int count = 0;
  const ParamInfo* table = paramTable(&count);
  for (int i = 0; i < count; ++i) {
    float& value = p.*(table[i].field);
    value = isNum(value) ? clampf(value, table[i].lo, table[i].hi) : table[i].def;
  }
  if (p.zoneIn > p.zoneOut - 0.3f) p.zoneIn = maxf(0.3f, p.zoneOut - 0.3f);
  p.aimU = isNum(p.aimU) ? clampf(p.aimU, 3.0f, ImgW - 4.0f) : fallback.aimU;
  p.aimV = isNum(p.aimV) ? clampf(p.aimV, 3.0f, ImgH - 4.0f) : fallback.aimV;
  for (int j = 0; j < 2; ++j) {
    if (!isNum(p.minUs[j]) || !isNum(p.maxUs[j]) || p.minUs[j] < HardMinUs || p.maxUs[j] > HardMaxUs ||
        p.maxUs[j] - p.minUs[j] < 40.0f) {
      p.minUs[j] = fallback.minUs[j];
      p.maxUs[j] = fallback.maxUs[j];
    }
    p.parkUs[j] = isNum(p.parkUs[j]) ? clampf(p.parkUs[j], HardMinUs, HardMaxUs) : fallback.parkUs[j];
    if (!isNum(p.fbSlope[j]) || !isNum(p.fbOffset[j]) || std::fabs(p.fbSlope[j]) < 0.02f) p.fbValid = 0.0f;
  }
  p.fbValid = p.fbValid >= 0.5f ? 1.0f : 0.0f;
  if (p.probeCount < 0 || p.probeCount > MaxProbes) p.probeCount = 0;
  for (int i = 0; i < p.probeCount; ++i) {
    const ProbePoint& q = p.probes[i];
    if (!isNum(q.baseUs) || !isNum(q.elbowUs) || !isNum(q.J.a) || !isNum(q.J.b) || !isNum(q.J.c) ||
        !isNum(q.J.d)) {
      p.probeCount = 0;
    }
  }
}

inline uint32_t checksum(const Params& p) {
  const unsigned char* bytes = reinterpret_cast<const unsigned char*>(&p);
  uint32_t hash = 2166136261u;  // FNV-1a
  for (size_t i = 0; i < sizeof p; ++i) { hash ^= bytes[i]; hash *= 16777619u; }
  return hash;
}

// A probe taken close to an existing one replaces it; otherwise it is added,
// keeping the table ordered by elbow pulse for interpolation.
inline void storeProbe(Params& p, const ProbePoint& point) {
  int nearest = -1;
  float best = 1.0e9f;
  for (int i = 0; i < p.probeCount; ++i) {
    const float gap = std::fabs(p.probes[i].elbowUs - point.elbowUs);
    if (gap < best) { best = gap; nearest = i; }
  }
  if (nearest >= 0 && (best < 40.0f || p.probeCount >= MaxProbes)) p.probes[nearest] = point;
  else p.probes[p.probeCount++] = point;
  for (int i = 1; i < p.probeCount; ++i) {
    const ProbePoint moving = p.probes[i];
    int k = i - 1;
    while (k >= 0 && p.probes[k].elbowUs > moving.elbowUs) { p.probes[k + 1] = p.probes[k]; --k; }
    p.probes[k + 1] = moving;
  }
}

// The base joint's effect on the image depends on how bent the elbow is; the
// elbow's own effect does not. So the Jacobian is looked up by elbow pulse,
// interpolating between probes and holding the end values outside them.
inline bool jacobianAt(const Params& p, float elbowUs, Mat2* out) {
  if (p.probeCount <= 0) return false;
  if (p.probeCount == 1 || elbowUs <= p.probes[0].elbowUs) { *out = p.probes[0].J; return true; }
  const int last = p.probeCount - 1;
  if (elbowUs >= p.probes[last].elbowUs) { *out = p.probes[last].J; return true; }
  for (int i = 0; i < last; ++i) {
    const float lo = p.probes[i].elbowUs, hi = p.probes[i + 1].elbowUs;
    if (elbowUs <= hi) {
      const float t = hi - lo > 1.0f ? (elbowUs - lo) / (hi - lo) : 0.0f;
      *out = lerp(p.probes[i].J, p.probes[i + 1].J, t);
      return true;
    }
  }
  *out = p.probes[last].J;
  return true;
}

// ----------------------------------------------------------------- JSON output

class JsonOut {
 public:
  JsonOut(char* buffer, size_t capacity) : b_(buffer), cap_(capacity), n_(0), ok_(capacity > 0) {
    if (capacity > 0) b_[0] = '\0';
  }
  void raw(const char* text) {
    const size_t length = std::strlen(text);
    if (!ok_ || n_ + length + 1 > cap_) { ok_ = false; return; }
    std::memcpy(b_ + n_, text, length + 1);
    n_ += length;
  }
  void num(float value, int decimals) {
    if (!isNum(value)) { raw("null"); return; }
    char text[32];
    std::snprintf(text, sizeof text, "%.*f", decimals, static_cast<double>(value));
    raw(text);
  }
  void integer(long value) {
    char text[24];
    std::snprintf(text, sizeof text, "%ld", value);
    raw(text);
  }
  void str(const char* text) {
    raw("\"");
    char one[2] = {0, 0};
    for (const char* c = text; *c; ++c) {
      if (*c == '"' || *c == '\\') raw("\\");
      one[0] = static_cast<unsigned char>(*c) < 0x20 ? ' ' : *c;
      raw(one);
    }
    raw("\"");
  }
  void key(const char* name) { str(name); raw(":"); }
  void pair(float x, float y, int decimals) { raw("["); num(x, decimals); raw(","); num(y, decimals); raw("]"); }
  bool ok() const { return ok_; }
  size_t size() const { return n_; }

 private:
  char* b_;
  size_t cap_, n_;
  bool ok_;
};

inline size_t paramsJson(const Params& p, char* buffer, size_t capacity) {
  JsonOut out(buffer, capacity);
  int count = 0;
  const ParamInfo* table = paramTable(&count);
  out.raw("[");
  for (int i = 0; i < count; ++i) {
    const ParamInfo& info = table[i];
    if (i) out.raw(",");
    out.raw("{"); out.key("k"); out.str(info.key);
    out.raw(","); out.key("l"); out.str(info.label);
    out.raw(","); out.key("u"); out.str(info.unit);
    out.raw(","); out.key("g"); out.str(info.group);
    out.raw(","); out.key("h"); out.str(info.help);
    out.raw(","); out.key("lo"); out.num(info.lo, 2);
    out.raw(","); out.key("hi"); out.num(info.hi, 2);
    out.raw(","); out.key("st"); out.num(info.step, 2);
    out.raw(","); out.key("df"); out.num(info.def, 2);
    out.raw(","); out.key("v"); out.num(p.*(info.field), 2);
    out.raw("}");
  }
  out.raw("]");
  return out.ok() ? out.size() : 0;
}

// ------------------------------------------------------------------ controller

struct Inputs {
  bool estopOk;       // ESTOP_OK_N low: E-stop loop closed and 6 V present
  bool powerGood;     // motor converter power-good
  bool relayLatched;  // ARMED_SENSE_N low: K1 coil energised, servo rail live
  bool startPressed;  // physical START contact
  float fbMv[2];      // [Base, Elbow] feedback at the ADC pins, mV (about 0 with the rail off)
};

// Fixed timing and thresholds (milliseconds unless named otherwise).
const int32_t DebounceMs = 30;
const int32_t RelayTimeoutMs = 1000;
const int32_t SyncMs = 400;          // servo electronics settle after the rail comes up
const int32_t CameraStaleMs = 500;
const int HistN = 128;               // 1.28 s of pose history at 10 ms ticks
const uint32_t FrameSpanMs = 160;    // a frame mixes two sub-pages exposed over about this long
const uint32_t ProbeSettleMs = 350;
const int ProbeFrames = 3;
const float ProbeScoutUs = 15.0f;
const float ProbeMinUs = 8.0f;
const float ProbeLeadUs = 20.0f;     // undershoot before each measured pose, to take up joint play
const float ProbeRoomUs = 40.0f;     // free travel the probe insists on each side of the pose
const int FbCalPoints = 5;
const int32_t FbSettleMs = 500;
const int FbAvgTicks = 30;
const float LagStepUs = 40.0f;
const float StuckUs = 30.0f;         // command travel with no feedback change that means "against a stop"
const int32_t StuckMs = 300;         // ... with this long since the command set off, for the servo to answer
const float RefLagS = 0.15f;         // how far apart in time a command and its feedback reading may be
const float SlowUsPerS = 180.0f;     // below this command speed that time difference does not matter
const float RestShortUs = 10.0f;     // at rest, a joint this far short of its command is being held off it
const float StuckBackoffUs = 40.0f;  // how far to retreat from where the joint stopped following

enum Mode { ModeIdle, ModeSync, ModeRelaxed, ModeHold, ModeTrack, ModeFbCal, ModeProbe, ModeFault };
enum Gate { GateRelease, GateWaitStart, GateWaitRelay, GateArmed };
enum Spot { SpotWaiting, SpotCentred, SpotMoving };

inline const char* modeName(Mode mode) {
  switch (mode) {
    case ModeSync: return "SYNC";
    case ModeRelaxed: return "RELAXED";
    case ModeHold: return "HOLD";
    case ModeTrack: return "TRACK";
    case ModeFbCal: return "FEEDBACK CAL";
    case ModeProbe: return "PROBE";
    case ModeFault: return "FAULT";
    default: return "IDLE";
  }
}

class Controller {
 public:
  Params P;

  Controller() { P = baseline_ = defaultParams(); resetState(); }
  virtual ~Controller() {}

  // A sketch variant can start from (and factory-reset to) its own defaults.
  void setDefaults(const Params& params) {
    baseline_ = params;
    sanitize(baseline_);
    P = baseline_;
    ++paramVersion_;
    dirty_ = false;
  }

  void loadParams(const Params& params) {
    P = params;
    sanitize(P);
    ++paramVersion_;
    dirty_ = false;
  }

  // ---- outputs for the sketch to apply every tick
  bool relayPermit() const { return gate_ != GateRelease; }
  bool pwmOn() const { return engaged_; }
  float pulseUs(int joint) const { return axis(out_, joint); }

  // ---- state for the page, the LED and the tests
  Mode mode() const { return mode_; }
  Gate gate() const { return gate_; }
  Spot spot() const { return spot_; }
  bool armed() const { return gate_ == GateArmed; }
  bool busy() const { return mode_ == ModeFbCal || mode_ == ModeProbe || mode_ == ModeSync; }
  bool atRest() const { return !engaged_ || (norm(vel_) < 0.01f && norm(goal_ - cmd_) < 0.01f); }
  bool dirty() const { return dirty_; }
  uint32_t dirtySince() const { return dirtyAt_; }
  void clearDirty() { dirty_ = false; }
  uint32_t paramVersion() const { return paramVersion_; }
  const char* message() const { return msg_; }
  uint32_t messageCount() const { return msgSeq_; }
  V2 command() const { return cmd_; }
  V2 goal() const { return goal_; }
  V2 velocity() const { return vel_; }
  float feedbackUs(int joint) const { return fbUs_[joint]; }
  bool syncedFromFeedback() const { return synced_; }
  float errorPx() const { return errPx_; }
  int stopCode() const { return stopCode_; }
  bool cameraFresh() const { return cameraFresh_; }

  bool feedbackUsable() const {
    if (P.fbValid < 0.5f) return false;
    for (int j = 0; j < 2; ++j) {
      if (!isNum(in_.fbMv[j]) || in_.fbMv[j] < 40.0f || !isNum(fbUs_[j]) ||
          fbUs_[j] < HardMinUs - 150.0f || fbUs_[j] > HardMaxUs + 150.0f) return false;
    }
    return true;
  }

  // Call every 10 ms.
  void tick(uint32_t now, const Inputs& in) {
    float dt = haveTick_ ? static_cast<float>(msSince(now, lastTick_)) * 0.001f : 0.01f;
    dt = clampf(dt, 0.001f, 0.05f);
    lastTick_ = now;
    haveTick_ = true;
    now_ = now;
    in_ = in;
    for (int j = 0; j < 2; ++j) {
      fbUs_[j] = (P.fbValid >= 0.5f && isNum(in.fbMv[j])) ? (in.fbMv[j] - P.fbOffset[j]) / P.fbSlope[j]
                                                           : NAN;
    }
    cameraFresh_ = haveFrame_ && msSince(now, lastFrameAt_) <= CameraStaleMs;

    stepGate(now, in);
    if (gate_ != GateArmed) return;

    if (mode_ == ModeIdle) {
      mode_ = ModeSync;
      modeSince_ = now;
      startReleased_ = false;
      buttonTiming_ = false;
      say("Relay latched: reading joint feedback");
    }
    stepStartButton(now, in.startPressed);

    switch (mode_) {
      case ModeSync:
        if (msSince(now, modeSince_) >= SyncMs) {
          if (P.autoTrack >= 0.5f && calibrated()) {
            engage();
            mode_ = ModeTrack;
            resetTracking();
            say(synced_ ? "Tracking: started from the measured arm pose"
                        : "Tracking: no usable feedback, started from the park pose");
          } else {
            mode_ = ModeRelaxed;
            say("%s", calibrated() ? "Armed, servos relaxed: press Track or Hold" : notCalibratedText(true));
          }
        }
        break;
      case ModeTrack: trackTick(now); break;
      case ModeFbCal: fbCalTick(now); break;
      case ModeProbe: probeTick(now); break;
      default: break;
    }

    if (engaged_) {
      stepProfile(dt);
      updateOutput();
      updateRestOffset();
      pushHistory(now);
      checkFollowing(now);
      if (engaged_) checkStall(now);
    }
  }

  // Call once per camera frame. tEnd is millis() when the frame read finished.
  void onFrame(uint32_t tEnd, const Blob& blob) {
    // An unreadable frame says nothing about the iron: skip it without
    // treating the target as gone. A run of them trips the stale-camera timer.
    if (!blob.frameOk) return;
    lastBlob_ = blob;
    haveFrame_ = true;
    lastFrameAt_ = tEnd;
    if (blob.valid) {
      if (seenStreak_ < 1000) ++seenStreak_;
      lastSeenAt_ = tEnd;
      errPx_ = norm(v2(blob.u - P.aimU, blob.v - P.aimV));
    } else {
      seenStreak_ = 0;
      errPx_ = NAN;
    }
    if (mode_ == ModeTrack) trackFrame(tEnd, blob);
    else if (mode_ == ModeProbe) probeFrame(tEnd, blob);
  }

  // ---- commands from the page (each explains a refusal through message())
  bool track() {
    if (!armed()) return refuse("Not armed: close the E-stop and press the physical START button");
    if (mode_ == ModeFault) return refuse("Clear the fault first");
    if (busy()) return refuse("Busy: wait for the current step to finish");
    if (!calibrated()) return refuse(notCalibratedText(false));
    engage();
    mode_ = ModeTrack;
    resetTracking();
    say("Tracking");
    return true;
  }

  bool hold() {
    if (!armed()) return refuse("Not armed: close the E-stop and press the physical START button");
    if (mode_ == ModeFault) return refuse("Clear the fault first");
    if (mode_ == ModeSync) return refuse("Busy: wait for the current step to finish");
    const bool wasEngaged = engaged_;
    const bool aborted = mode_ == ModeFbCal || mode_ == ModeProbe;
    engage();
    goal_ = aborted ? sequenceHome_ : stopPoint();
    mode_ = ModeHold;
    if (aborted) say("Cancelled: returning to where the step started");
    else if (!wasEngaged) say(synced_ ? "Holding at the measured arm pose" : "Holding at the park pose (no usable feedback)");
    else say("Holding");
    return true;
  }

  bool relax() {
    if (!armed()) return refuse("Not armed");
    engaged_ = false;
    vel_ = v2(0.0f, 0.0f);
    mode_ = ModeRelaxed;
    say("Servo signal off");
    return true;
  }

  bool clearFault() {
    if (mode_ != ModeFault) return true;
    mode_ = armed() ? ModeRelaxed : ModeIdle;
    say("Fault cleared");
    return true;
  }

  bool jog(int joint, float deltaUs) {
    if (joint != Base && joint != Elbow) return false;
    if (!engaged_) return refuse("Press Hold first so the servos are driven");
    if (mode_ == ModeFbCal || mode_ == ModeProbe) return refuse("Busy: wait for the current step to finish");
    if (mode_ != ModeHold) { goal_ = stopPoint(); mode_ = ModeHold; }
    // Jogging may leave the tracking limits (that is how they get widened) but
    // never the absolute servo range.
    goal_ = withAxis(goal_, joint, clampf(axis(goal_, joint) + deltaUs, HardMinUs, HardMaxUs));
    return true;
  }

  bool setLimitHere(int joint, bool isMax) {
    if (joint != Base && joint != Elbow) return false;
    if (!engaged_) return refuse("Press Hold and jog to the limit first");
    const float here = std::floor(axis(out_, joint) + 0.5f);
    const float lo = isMax ? P.minUs[joint] : here;
    const float hi = isMax ? here : P.maxUs[joint];
    if (hi - lo < 40.0f) return refuse("Limits must be at least 40 us apart: set the other limit first");
    P.minUs[joint] = lo;
    P.maxUs[joint] = hi;
    markDirty();
    say("%s %s limit = %d us", joint == Base ? "Base" : "Elbow", isMax ? "max" : "min", static_cast<int>(here));
    return true;
  }

  bool setParkHere() {
    if (!engaged_) return refuse("Press Hold and jog to the park pose first");
    P.parkUs[Base] = std::floor(out_.x + 0.5f);
    P.parkUs[Elbow] = std::floor(out_.y + 0.5f);
    markDirty();
    say("Park pose = %d / %d us", static_cast<int>(P.parkUs[Base]), static_cast<int>(P.parkUs[Elbow]));
    return true;
  }

  bool setAim(float u, float v) {
    if (!isNum(u) || !isNum(v)) return false;
    P.aimU = clampf(u, 3.0f, ImgW - 4.0f);
    P.aimV = clampf(v, 3.0f, ImgH - 4.0f);
    markDirty();
    return true;
  }

  bool aimAtSpot() {
    if (!lastBlob_.valid || !cameraFresh_) return refuse("No hot spot in view to aim at");
    setAim(lastBlob_.u, lastBlob_.v);
    say("Aim point = %.1f, %.1f", static_cast<double>(P.aimU), static_cast<double>(P.aimV));
    return true;
  }

  bool clearProbes() {
    if (mode_ == ModeTrack || mode_ == ModeProbe) return refuse("Hold first, then clear the probes");
    P.probeCount = 0;
    markDirty();
    say("Probes cleared");
    return true;
  }

  bool setParam(const char* key, float value) {
    int count = 0;
    const ParamInfo* table = paramTable(&count);
    for (int i = 0; i < count; ++i) {
      if (std::strcmp(table[i].key, key) != 0) continue;
      if (!isNum(value)) return false;
      P.*(table[i].field) = value;
      sanitize(P);
      markDirty();
      return true;
    }
    return false;
  }

  bool factoryReset() {
    if (engaged_) return refuse("Stop servo signal first, then reset");
    P = baseline_;
    markDirty();
    say("All settings and calibration reset to defaults");
    return true;
  }

  void reportPwmFailure() { fault("PWM output could not be started"); }

  bool startFeedbackCal() {
    if (!engaged_ || (mode_ != ModeHold && mode_ != ModeTrack)) return refuse("Press Hold first");
    for (int j = 0; j < 2; ++j) {
      if (P.maxUs[j] - P.minUs[j] < 150.0f) return refuse("Set both travel limits first (at least 150 us of range per joint)");
      if (!isNum(in_.fbMv[j]) || in_.fbMv[j] < 40.0f)
        return refuse("Feedback reads about 0 mV: check the green feedback wires on J11 and J12");
    }
    std::memset(&cal_, 0, sizeof cal_);
    sequenceHome_ = stopPoint();
    cal_.joint = Base;
    mode_ = ModeFbCal;
    calGoto();
    say("Feedback calibration: the arm sweeps each joint across its limits");
    return true;
  }

  bool startProbe() {
    if (!engaged_ || (mode_ != ModeHold && mode_ != ModeTrack)) return refuse("Press Hold or Track first");
    // The probe steps each joint both ways. Without room it could only make
    // steps too small to see, which looks exactly like a joint that is not
    // moving, so a cramped pose is refused up front with the numbers.
    const V2 pose = stopPoint();
    for (int j = 0; j < 2; ++j) {
      const float here = axis(pose, j);
      const float above = maxf(ProbeRoomUs, 1.25f * stepFor(j));  // a coarse joint needs room for a whole jump
      const float below = above + probeLead(j);
      if (here - P.minUs[j] < below || P.maxUs[j] - here < above) {
        say("%s is at %d us with limits %d-%d: the probe needs %d us of room below and %d above. Jog it further inside, or widen the limits",
            j == Base ? "Base" : "Elbow", static_cast<int>(here + 0.5f), static_cast<int>(P.minUs[j]),
            static_cast<int>(P.maxUs[j]), static_cast<int>(below), static_cast<int>(above));
        return false;
      }
    }
    if (!cameraFresh_ || !lastBlob_.valid || seenStreak_ < 3) return refuse("No steady hot spot in view");
    if (lastBlob_.clipped || lastBlob_.u < 5.0f || lastBlob_.u > ImgW - 6.0f || lastBlob_.v < 4.0f ||
        lastBlob_.v > ImgH - 5.0f)
      return refuse("Bring the hot spot nearer the middle of the image before probing");
    std::memset(&probe_, 0, sizeof probe_);
    sequenceHome_ = pose;
    probe_.phase = ProbeBaseline;
    probe_.startedAt = now_;
    mode_ = ModeProbe;
    probeGoto(sequenceHome_, v2(probeLead(Base), probeLead(Elbow)));
    say("Probe: keep the iron still while the arm makes small moves");
    return true;
  }

  // Blink pattern for the single STATUS LED.
  bool ledOn(uint32_t now) const {
    int code = 0;
    if (mode_ == ModeFault) code = 6;
    else if (gate_ == GateArmed && !cameraFresh_) code = 5;
    else if (gate_ != GateArmed) code = stopCode_;
    if (code) {
      const uint32_t flashes = static_cast<uint32_t>(code) * 400u;
      const uint32_t phase = now % (flashes + 1800u);
      return phase < flashes && phase % 400u < 200u;
    }
    if (gate_ == GateArmed) {
      if (mode_ == ModeTrack) return spot_ != SpotWaiting || now % 2000u < 1800u;
      if (busy()) return now % 200u < 100u;
      return now % 1000u < 800u;
    }
    const uint32_t phase = now % 1000u;
    if (gate_ == GateWaitStart) return phase < 100u || (phase >= 250u && phase < 350u);
    return now % 2000u < 100u;
  }

  size_t statusJson(char* buffer, size_t capacity) const {
    JsonOut out(buffer, capacity);
    const char* gate = gate_ == GateArmed ? "ARMED" : gate_ == GateWaitStart ? "READY" :
                       gate_ == GateWaitRelay ? "LATCHING" : "BLOCKED";
    const char* spot = spot_ == SpotMoving ? "MOVING" : spot_ == SpotCentred ? "CENTRED" : "WAITING";
    char progress[64];
    busyText(progress, sizeof progress);
    out.raw("{"); out.key("up"); out.integer(static_cast<long>(now_));
    out.raw(","); out.key("mode"); out.str(modeName(mode_));
    out.raw(","); out.key("spot"); out.str(spot);
    out.raw(","); out.key("gate"); out.str(gate);
    out.raw(","); out.key("msg"); out.str(msg_);
    out.raw(","); out.key("mseq"); out.integer(static_cast<long>(msgSeq_));
    out.raw(","); out.key("pver"); out.integer(static_cast<long>(paramVersion_));
    out.raw(","); out.key("busy"); out.str(progress);
    out.raw(","); out.key("es"); out.integer(in_.estopOk);
    out.raw(","); out.key("pg"); out.integer(in_.powerGood);
    out.raw(","); out.key("rl"); out.integer(in_.relayLatched);
    out.raw(","); out.key("sb"); out.integer(in_.startPressed);
    out.raw(","); out.key("eng"); out.integer(engaged_);
    out.raw(","); out.key("cam"); out.integer(cameraFresh_);
    out.raw(","); out.key("stop"); out.integer(mode_ == ModeFault ? 6 : stopCode_);
    out.raw(","); out.key("tv"); out.integer(lastBlob_.valid && cameraFresh_);
    out.raw(","); out.key("tc"); out.integer(lastBlob_.clipped);
    out.raw(","); out.key("uv"); out.pair(lastBlob_.u, lastBlob_.v, 2);
    out.raw(","); out.key("pk"); out.num(lastBlob_.peak, 1);
    out.raw(","); out.key("amb"); out.num(lastBlob_.ambient, 1);
    out.raw(","); out.key("npx"); out.integer(lastBlob_.pixels);
    out.raw(","); out.key("err"); out.num(cameraFresh_ ? errPx_ : NAN, 2);
    out.raw(","); out.key("aim"); out.pair(P.aimU, P.aimV, 2);
    out.raw(","); out.key("zone"); out.pair(P.zoneIn, P.zoneOut, 2);
    out.raw(","); out.key("cmd"); out.pair(out_.x, out_.y, 1);
    out.raw(","); out.key("estep"); out.num(P.elbowStepUs, 0);
    out.raw(","); out.key("goal"); out.pair(goal_.x, goal_.y, 1);
    out.raw(","); out.key("fbmv"); out.pair(in_.fbMv[Base], in_.fbMv[Elbow], 0);
    out.raw(","); out.key("fbus"); out.pair(fbUs_[Base], fbUs_[Elbow], 1);
    out.raw(","); out.key("fbok"); out.integer(P.fbValid >= 0.5f);
    out.raw(","); out.key("fbuse"); out.integer(feedbackUsable());
    out.raw(","); out.key("lim"); out.raw("[");
    out.num(P.minUs[Base], 0); out.raw(","); out.num(P.maxUs[Base], 0); out.raw(",");
    out.num(P.minUs[Elbow], 0); out.raw(","); out.num(P.maxUs[Elbow], 0); out.raw("]");
    out.raw(","); out.key("atlim"); out.integer(limited_);
    out.raw(","); out.key("park"); out.pair(P.parkUs[Base], P.parkUs[Elbow], 0);
    out.raw(","); out.key("fbfit"); out.raw("[");
    out.num(P.fbSlope[Base], 3); out.raw(","); out.num(P.fbOffset[Base], 0); out.raw(",");
    out.num(P.fbSlope[Elbow], 3); out.raw(","); out.num(P.fbOffset[Elbow], 0); out.raw("]");
    out.raw(","); out.key("probes"); out.raw("[");
    for (int i = 0; i < P.probeCount; ++i) {
      const ProbePoint& q = P.probes[i];
      if (i) out.raw(",");
      out.raw("["); out.num(q.baseUs, 0); out.raw(","); out.num(q.elbowUs, 0); out.raw(",");
      out.num(q.J.a, 4); out.raw(","); out.num(q.J.b, 4); out.raw(",");
      out.num(q.J.c, 4); out.raw(","); out.num(q.J.d, 4); out.raw("]");
    }
    out.raw("]");
    out.raw(","); out.key("saved"); out.integer(!dirty_);
    extraStatus(out);
    out.raw("}");
    return out.ok() ? out.size() : 0;
  }

 protected:
  // ---- hooks for a sketch variant built on this controller (see
  // arm_tracker_pretuned/pretuned_core.h). The defaults are the probe-based
  // behaviour of the normal sketch.
  // True once the controller knows how the joints move the hot spot.
  virtual bool calibrated() const { return P.probeCount > 0; }
  virtual const char* notCalibratedText(bool atStart) const {
    return atStart ? "Armed, not calibrated yet: follow setup steps 1 to 3" : "No probe saved yet: run step 3 first";
  }
  // Image Jacobian (px per us) with the elbow at this pulse.
  virtual bool jacobianFor(float elbowUs, Mat2* out) const { return jacobianAt(P, elbowUs, out); }
  // A joint stopped following its command. The command has already been
  // backed off and the arm is at rest. Return true if that was dealt with;
  // otherwise the controller drops to Hold and reports it.
  virtual bool stuckHandled(int joint, float stoppedAtUs, float direction) {
    (void)joint; (void)stoppedAtUs; (void)direction;
    return false;
  }
  // Extra fields for the status JSON, each starting with a comma.
  virtual void extraStatus(JsonOut& out) const { (void)out; }

  enum ProbePhase { ProbeBaseline, ProbeScout, ProbeMinus, ProbePlus, ProbeReturn };

  struct Sample {
    uint32_t t;
    V2 cmd;
    V2 fb;
  };
  struct Follow {        // per-joint state for checkFollowing()
    float mv;            // lightly smoothed feedback, NAN until first sample
    float refCmd, refMv; // command and feedback when the feedback last moved
    uint32_t refAt;      // and when that was
    float refSpeed;      // how fast the command was changing then, us/s
    float lastAt;        // command on the previous tick
    float peak;          // fastest the command has gone since the anchor was set, us/s
    bool departed;       // the command has moved on from the reference ...
    uint32_t departAt;   // ... since then
    float anchorCmd, anchorMv, slope;  // mV per us learned from motion
    float noiseSq;       // running variance of the raw reading about f.mv
    float sum, sumSq;    // at-rest feedback statistics, relative to refMv
    int n;
  };
  struct FbCalRun {
    int phase;  // 0 sweep, 1 return to start, 2 lag test
    int joint, index;
    bool moving;
    uint32_t arrivedAt;
    float sum;
    int count;
    float us[FbCalPoints], mv[FbCalPoints];
    float slope[2], offset[2], residualUs[2];
    int lagStep;
    bool lagWaiting;
    uint32_t lagAt;
    float lagFrom, lagStepSigned, lagSum;
    int lagCount, lagHits;
    int32_t lagFirstMs;
  };
  struct ProbeRun {
    int phase, joint;
    V2 p0, plus, minus, sum, first, pending;
    float d, room, atMinus, fbMinus;
    Mat2 J;
    bool moving, leading;
    uint32_t settleAt, startedAt;
    int count, retries, misses;
    float shiftPx[2], stepUs[2];
  };

  void resetState() {
    gate_ = GateRelease;
    mode_ = ModeIdle;
    spot_ = SpotWaiting;
    gateTiming_ = buttonTiming_ = startReleased_ = false;
    gateSince_ = buttonSince_ = modeSince_ = 0;
    haveTick_ = false;
    lastTick_ = now_ = 0;
    std::memset(&in_, 0, sizeof in_);
    in_.fbMv[0] = in_.fbMv[1] = NAN;
    fbUs_[0] = fbUs_[1] = NAN;
    engaged_ = synced_ = false;
    cmd_ = goal_ = v2(1500.0f, 1500.0f);
    vel_ = restOffset_ = sequenceHome_ = v2(0.0f, 0.0f);
    restTicks_ = 0;
    histHead_ = histCount_ = 0;
    haveFrame_ = cameraFresh_ = false;
    lastFrameAt_ = lastSeenAt_ = 0;
    lastBlob_ = emptyBlob();
    seenStreak_ = inCount_ = outCount_ = 0;
    nearSince_ = 0;
    nearTiming_ = false;
    limited_ = false;
    errPx_ = NAN;
    stalling_ = false;
    stallSince_ = 0;
    std::memset(follow_, 0, sizeof follow_);
    follow_[Base].mv = follow_[Elbow].mv = NAN;
    follow_[Base].slope = follow_[Elbow].slope = NAN;
    followRestTicks_ = 0;
    followWait_ = false;
    followSince_ = engagedAt_ = 0;
    settleMv_[Base] = settleMv_[Elbow] = NAN;
    stopCode_ = 0;
    dirty_ = false;
    dirtyAt_ = 0;
    paramVersion_ = 1;
    msgSeq_ = 0;
    std::snprintf(msg_, sizeof msg_, "Boot: outputs off");
    std::memset(&cal_, 0, sizeof cal_);
    std::memset(&probe_, 0, sizeof probe_);
  }

  void say(const char* format, ...) {
    std::va_list args;
    va_start(args, format);
    std::vsnprintf(msg_, sizeof msg_, format, args);
    va_end(args);
    ++msgSeq_;
  }
  bool refuse(const char* why) { say("%s", why); return false; }
  void markDirty() { dirty_ = true; dirtyAt_ = now_; ++paramVersion_; }

  // A fault withdraws the relay permit as well as the servo signal. Some
  // servos keep pushing at their last position after the pulses stop, so only
  // removing power guarantees a stalled one stops heating. START re-arms.
  void fault(const char* why) {
    disarm();
    stopCode_ = 6;
    mode_ = ModeFault;
    say("FAULT: %s. Servo power cut: press START to go on", why);
  }

  void disarm() {
    gate_ = GateRelease;
    gateTiming_ = false;
    engaged_ = false;
    vel_ = v2(0.0f, 0.0f);
    spot_ = SpotWaiting;
    // A latched fault stays visible; it has to be cleared deliberately.
    if (mode_ != ModeFault) mode_ = ModeIdle;
  }

  // Same sequence the proven pcb_board_test uses: START must be seen released
  // before a press counts, the relay must confirm within a second, and losing
  // E-stop, power-good or the relay always needs a fresh physical press.
  void stepGate(uint32_t now, const Inputs& in) {
    if (!in.estopOk || !in.powerGood) {
      if (gate_ == GateArmed || gate_ == GateWaitRelay) {
        stopCode_ = !in.estopOk ? 2 : 3;
        say(!in.estopOk ? "STOP: E-stop open" : "STOP: motor power not good");
      }
      disarm();
      return;
    }
    switch (gate_) {
      case GateRelease:
        if (in.startPressed) gateTiming_ = false;
        else if (!gateTiming_) { gateTiming_ = true; gateSince_ = now; }
        else if (msSince(now, gateSince_) >= DebounceMs) { gate_ = GateWaitStart; gateTiming_ = false; }
        break;
      case GateWaitStart:
        if (!in.startPressed) gateTiming_ = false;
        else if (!gateTiming_) { gateTiming_ = true; gateSince_ = now; }
        else if (msSince(now, gateSince_) >= DebounceMs) {
          gate_ = GateWaitRelay;
          gateSince_ = now;
          gateTiming_ = false;
          stopCode_ = 0;
          if (mode_ == ModeFault) mode_ = ModeIdle;  // a fresh START acknowledges the fault
        }
        break;
      case GateWaitRelay:
        if (in.relayLatched) gate_ = GateArmed;
        else if (msSince(now, gateSince_) >= RelayTimeoutMs) {
          stopCode_ = 4;
          say("STOP: relay did not latch");
          disarm();
        }
        break;
      case GateArmed:
        if (!in.relayLatched) {
          stopCode_ = 4;
          say("STOP: relay dropped out");
          disarm();
        }
        break;
    }
  }

  // Once armed, a second press of START pauses or resumes tracking, so the arm
  // can be run with no web page open.
  void stepStartButton(uint32_t now, bool pressed) {
    const bool want = startReleased_ ? pressed : !pressed;
    if (!want) { buttonTiming_ = false; return; }
    if (!buttonTiming_) { buttonTiming_ = true; buttonSince_ = now; return; }
    if (msSince(now, buttonSince_) < DebounceMs) return;
    buttonTiming_ = false;
    if (!startReleased_) { startReleased_ = true; return; }
    startReleased_ = false;
    if (mode_ == ModeTrack) hold();
    // Before the first probe there is nothing to resume, so a stray second
    // press stays silent instead of putting a refusal on the page.
    else if ((mode_ == ModeHold || mode_ == ModeRelaxed) && calibrated()) track();
    else if (mode_ == ModeFault) clearFault();
  }

  // Start driving the servos from where the arm actually is, so nothing jumps.
  // Without calibrated feedback the only option is the park pose.
  void engage() {
    if (engaged_) return;
    V2 start = v2(P.parkUs[Base], P.parkUs[Elbow]);
    synced_ = feedbackUsable();
    if (synced_) {
      start = v2(clampf(fbUs_[Base], HardMinUs, HardMaxUs), clampf(fbUs_[Elbow], HardMinUs, HardMaxUs));
    }
    cmd_ = goal_ = out_ = start;
    vel_ = restOffset_ = v2(0.0f, 0.0f);
    restTicks_ = 0;
    histHead_ = histCount_ = 0;
    pushHistory(now_);
    stalling_ = false;
    follow_[Base].mv = follow_[Elbow].mv = NAN;
    followRestTicks_ = 0;
    // Started from the park pose rather than the measured one: the arm may be
    // swinging there right now. See followSettling().
    followWait_ = !synced_;
    followSince_ = engagedAt_ = now_;
    settleMv_[Base] = settleMv_[Elbow] = NAN;
    engaged_ = true;
  }

  // After an engage that made the arm jump to the park pose, the feedback
  // voltage is still travelling while the command stands still. Taking that as
  // the reference would teach the follow check a nonsense mV-per-us figure and
  // later make it call a healthy joint stuck. So it waits for the voltage to
  // stop changing first.
  bool followSettling(uint32_t now) {
    if (!followWait_) return false;
    bool steady = true;
    for (int j = 0; j < 2; ++j) {
      const float raw = in_.fbMv[j];
      if (!isNum(raw) || raw < 40.0f) continue;
      if (!isNum(settleMv_[j]) || std::fabs(raw - settleMv_[j]) > 6.0f) { settleMv_[j] = raw; steady = false; }
    }
    if (!steady) followSince_ = now;
    if (msSince(now, followSince_) >= 300 || msSince(now, engagedAt_) >= 4000) followWait_ = false;
    return followWait_;
  }

  virtual V2 clampSoft(V2 q, bool* hit) const {
    const V2 r = v2(clampf(q.x, P.minUs[Base], P.maxUs[Base]), clampf(q.y, P.minUs[Elbow], P.maxUs[Elbow]));
    if (hit) *hit = std::fabs(r.x - q.x) > 0.5f || std::fabs(r.y - q.y) > 0.5f;
    return r;
  }

  // Where the arm comes to rest if it starts braking now.
  virtual V2 stopPoint() const {
    const float speed = norm(vel_);
    if (speed < 0.01f) return cmd_;
    return cmd_ + vel_ * (speed / maxf(P.accel, 1.0f));
  }

  bool arrived() const { return norm(goal_ - cmd_) < 0.3f && norm(vel_) < 1.0f; }

  // Both joints follow one straight line to the goal with a shared speed that
  // ramps up at `accel`, cruises at `speed`, and eases in at half `accel` and
  // then exponentially. This is what makes the motion smooth: the servos never
  // see a step, only a pulse that changes a little every 10 ms.
  virtual void stepProfile(float dt) {
    const V2 delta = goal_ - cmd_;
    const float dist = norm(delta);
    if (dist < 0.25f && norm(vel_) < 3.0f) {
      cmd_ = goal_;
      vel_ = v2(0.0f, 0.0f);
      return;
    }
    float speed = minf(P.speed, P.response * dist);
    speed = minf(speed, std::sqrt(P.accel * dist));
    const V2 want = dist > 1.0e-4f ? delta * (speed / dist) : v2(0.0f, 0.0f);
    V2 change = want - vel_;
    const float size = norm(change), most = P.accel * dt;
    if (size > most) change = change * (most / size);
    vel_ = vel_ + change;
    cmd_ = cmd_ + vel_ * dt;
    cmd_ = v2(clampf(cmd_.x, HardMinUs, HardMaxUs), clampf(cmd_.y, HardMinUs, HardMaxUs));
  }

  // Coarse step of a joint, 0 for a healthy one. Only the elbow has the option.
  float stepFor(int joint) const { return joint == Elbow ? P.elbowStepUs : 0.0f; }

  // What is actually sent to the servos: normally the smooth command itself.
  // A coarse joint (a damaged servo that ignores small commands) is only ever
  // sent jumps of at least its step. The output waits until the smooth command
  // has moved a full step away, and when the goal is within two steps it jumps
  // straight there, so the last move is never a too-small one.
  virtual void updateOutput() {
    out_.x = cmd_.x;
    const float step = P.elbowStepUs;
    if (step <= 0.0f) { out_.y = cmd_.y; return; }
    const float lead = cmd_.y - out_.y;
    if (std::fabs(lead) < step) return;
    const float remaining = goal_.y - out_.y;
    const float target = (remaining * lead > 0.0f && std::fabs(remaining) < 2.0f * step) ? goal_.y : cmd_.y;
    if (std::fabs(target - out_.y) >= step) out_.y = target;
  }

  // ---- pose history: what the joints were told when a frame was exposed
  void pushHistory(uint32_t now) {
    Sample s;
    s.t = now;
    s.cmd = out_;
    s.fb = (isNum(fbUs_[Base]) && isNum(fbUs_[Elbow])) ? v2(fbUs_[Base], fbUs_[Elbow]) + restOffset_ : out_;
    hist_[histHead_] = s;
    histHead_ = (histHead_ + 1) % HistN;
    if (histCount_ < HistN) ++histCount_;
  }

  V2 historyAt(uint32_t t, bool feedback) const {
    if (histCount_ == 0) return cmd_;
    int index = (histHead_ + HistN - 1) % HistN;
    Sample newer = hist_[index];
    if (msSince(t, newer.t) >= 0) return feedback ? newer.fb : newer.cmd;
    for (int k = 1; k < histCount_; ++k) {
      index = (index + HistN - 1) % HistN;
      const Sample older = hist_[index];
      if (msSince(t, older.t) >= 0) {
        const float span = static_cast<float>(msSince(newer.t, older.t));
        const float f = span > 0.0f ? static_cast<float>(msSince(t, older.t)) / span : 0.0f;
        const V2 a = feedback ? older.fb : older.cmd, b = feedback ? newer.fb : newer.cmd;
        return a + (b - a) * f;
      }
      newer = older;
    }
    return feedback ? newer.fb : newer.cmd;
  }

  // The steady difference between command and feedback (calibration error,
  // servo deadband) is learned only at rest, so that feedback can be compared
  // with commands without that offset leaking into the aim.
  void updateRestOffset() {
    if (!isNum(fbUs_[Base]) || !isNum(fbUs_[Elbow]) || !atRest()) { restTicks_ = 0; return; }
    if (restTicks_ < 40) { ++restTicks_; return; }
    const V2 gap = cmd_ - v2(fbUs_[Base], fbUs_[Elbow]);
    restOffset_ = restOffset_ + (gap - restOffset_) * 0.05f;
  }

  // First line of servo protection, and the only one before the feedback is
  // calibrated, because it works on the raw feedback voltage. A servo pushing
  // against an end stop or an obstacle is stalled: it draws full current and
  // overheats within a minute or two. Two signs give it away:
  //   moving: the command has travelled StuckUs and the voltage has not budged
  //   at rest: the voltage shows the joint stopped short of the last bit of
  //            command travel (using mV-per-us learned from its own motion)
  // Either way: stop pushing, step back off the obstruction, hold, and say so.
  void checkFollowing(uint32_t now) {
    if (mode_ == ModeFbCal && cal_.phase == 2) return;  // the lag test steps the command on purpose
    if (followSettling(now)) return;
    const V2 expected = historyAt(now - static_cast<uint32_t>(P.servoLagMs), false);
    // Where the command stood a little earlier still: a coarse joint's command
    // arrives as a jump, which must be given time to be answered.
    const V2 earlier = historyAt(now - static_cast<uint32_t>(P.servoLagMs) - 300u, false);
    followRestTicks_ = atRest() ? (followRestTicks_ < 30000 ? followRestTicks_ + 1 : followRestTicks_) : 0;
    for (int j = 0; j < 2; ++j) {
      Follow& f = follow_[j];
      const float raw = in_.fbMv[j];
      const float at = axis(expected, j);
      if (!isNum(raw) || raw < 40.0f) { f.mv = NAN; continue; }  // no feedback on this joint: nothing to go on
      if (!isNum(f.mv)) {
        f.mv = f.refMv = f.anchorMv = raw;
        f.refCmd = f.anchorCmd = f.lastAt = at;
        f.refAt = now;
        f.refSpeed = f.peak = 0.0f;
        f.departed = false;
        f.sum = f.sumSq = 0.0f;
        f.n = 0;
      }
      const float atSpeed = std::fabs(at - f.lastAt) * 100.0f;  // ticks are 10 ms
      f.lastAt = at;
      if (atSpeed > f.peak) f.peak = atSpeed;
      // Running estimate of the reading's own noise. Every threshold below is
      // scaled by it: a noisy ADC makes the check slower, never trigger-happy.
      f.noiseSq += 0.05f * ((raw - f.mv) * (raw - f.mv) - f.noiseSq);
      f.mv += 0.25f * (raw - f.mv);
      const float jitter = 0.4f * std::sqrt(f.noiseSq);  // what is left of the noise in f.mv
      const float k = P.fbValid >= 0.5f ? P.fbSlope[j] : f.slope;
      const bool haveSlope = isNum(k) && std::fabs(k) >= 0.05f;
      // mV per us, from how far the reading moved over a stretch of command.
      // In mid-move the command and the reading are not from the same instant,
      // and at speed that difference is a good part of a short move: a stretch
      // driven fast only counts once the arm has come to rest at its end.
      const bool settled = followRestTicks_ >= 30;
      if (std::fabs(at - f.anchorCmd) >= 40.0f && (settled || f.peak < SlowUsPerS)) {
        // Learn only from a change that stands clear of the noise; with a
        // noisy reading that simply takes a longer stretch of travel.
        const bool clear = std::fabs(f.mv - f.anchorMv) >= 8.0f + 4.0f * jitter;
        if (clear) {
          const float seen = (f.mv - f.anchorMv) / (at - f.anchorCmd);
          f.slope = isNum(f.slope) ? f.slope + 0.3f * (seen - f.slope) : seen;
        }
        if (clear || settled || std::fabs(at - f.anchorCmd) >= 150.0f) {
          f.anchorCmd = at;
          f.anchorMv = f.mv;
          f.peak = 0.0f;
        }
      }
      if (std::fabs(f.mv - f.refMv) >= maxf(4.0f, 3.0f * jitter)) {  // joint is moving: this is the new reference
        f.refCmd = at;
        f.refMv = f.mv;
        f.refAt = now;
        f.refSpeed = atSpeed;
        f.departed = false;
        f.sum = f.sumSq = 0.0f;
        f.n = 0;
        continue;
      }
      const float run = at - f.refCmd;  // command travel since the feedback last changed
      if (!f.departed && std::fabs(run) > 5.0f) {
        f.departed = true;
        f.departAt = now;
      }
      float missing = 0.0f;             // how much of that the joint did not make
      const float step = stepFor(j);
      // For a coarse joint only travel that is already 300 ms old counts.
      const float proven = step > 0.0f ? axis(earlier, j) - f.refCmd : run;
      // Far enough that a moving joint would have changed the voltage well
      // beyond the noise: 30 us with a clean signal, more with a noisy one.
      // Until this joint's own mV-per-us is known, assume a low one.
      // A damaged servo may ignore a single jump, so a coarse joint is only
      // declared stuck after ignoring two.
      const float farEnough = maxf(maxf(StuckUs, 2.0f * step), (8.0f + 6.0f * jitter) / (haveSlope ? std::fabs(k) : 0.3f));
      // ... and given long enough: a fast move covers that distance before a
      // loaded servo has had time to get going.
      if (std::fabs(proven) >= farEnough && proven * run > 0.0f && f.departed && msSince(now, f.departAt) >= StuckMs) {
        missing = run;
      } else if (followRestTicks_ >= 40) {
        const float offset = raw - f.refMv;
        f.sum += offset;
        f.sumSq += offset * offset;
        if (++f.n >= 30) {
          if (haveSlope) {
            const float mean = f.sum / static_cast<float>(f.n);
            const float noiseUs = std::sqrt(maxf(0.0f, f.sumSq / static_cast<float>(f.n) - mean * mean)) / std::fabs(k);
            const float gap = run - mean / k;
            // The reference was taken on the move, where command and reading
            // are a few tens of milliseconds apart: the faster the command
            // was going, the less the comparison can be trusted.
            const float slack = RefLagS * f.refSpeed;
            // A damaged servo stops short of its jumps and may ignore one outright.
            if (std::fabs(gap) >= maxf(maxf(RestShortUs, 2.0f * step), 2.0f * noiseUs) + slack && gap * run > 0.0f) missing = gap;
          }
          f.sum = f.sumSq = 0.0f;
          f.n = 0;
        }
      } else {
        f.sum = f.sumSq = 0.0f;
        f.n = 0;
      }
      if (missing == 0.0f) continue;

      const float direction = missing > 0.0f ? 1.0f : -1.0f;
      const float stoppedAt = at - missing;
      cmd_ = withAxis(cmd_, j, clampf(stoppedAt - direction * maxf(StuckBackoffUs, step), HardMinUs, HardMaxUs));
      goal_ = out_ = cmd_;
      vel_ = v2(0.0f, 0.0f);
      histHead_ = histCount_ = 0;
      pushHistory(now);
      follow_[Base].mv = follow_[Elbow].mv = NAN;
      followRestTicks_ = 0;
      stalling_ = false;
      if (stuckHandled(j, stoppedAt, direction)) return;
      mode_ = ModeHold;
      say("%s stopped following near %d us: end of its travel, or blocked. Backed off and holding. Set its %s limit before that point",
          j == Base ? "Base" : "Elbow", static_cast<int>(stoppedAt + 0.5f), direction > 0.0f ? "max" : "min");
      return;
    }
  }

  // Second line, once feedback is calibrated: the joint is far from where it
  // was told to be (forced by hand, or driven and not arriving).
  void checkStall(uint32_t now) {
    if (P.fbValid < 0.5f || P.stallUs <= 0.0f || mode_ == ModeFbCal || !isNum(fbUs_[Base]) ||
        !isNum(fbUs_[Elbow])) {
      stalling_ = false;
      return;
    }
    const V2 expected = historyAt(now - static_cast<uint32_t>(P.servoLagMs), false);
    const float worst = maxf(std::fabs(expected.x - fbUs_[Base]) - stepFor(Base),
                             std::fabs(expected.y - fbUs_[Elbow]) - stepFor(Elbow));
    if (worst <= P.stallUs) { stalling_ = false; return; }
    if (!stalling_) { stalling_ = true; stallSince_ = now; return; }
    if (msSince(now, stallSince_) >= static_cast<int32_t>(P.stallMs))
      fault("a joint is far from its commanded position (arm forced or blocked, or feedback wiring)");
  }

  // ---- tracking
  void resetTracking() {
    spot_ = SpotWaiting;
    seenStreak_ = inCount_ = outCount_ = 0;
    nearTiming_ = false;
    limited_ = false;
    goal_ = stopPoint();
  }

  virtual void trackTick(uint32_t now) {
    if (spot_ == SpotWaiting) return;
    const bool lost = !cameraFresh_ || msSince(now, lastSeenAt_) > static_cast<int32_t>(P.lostMs);
    if (!lost) return;
    spot_ = SpotWaiting;
    seenStreak_ = 0;
    goal_ = stopPoint();
    say(cameraFresh_ ? "Hot spot lost: holding position" : "Camera frames stopped: holding position");
  }

  virtual void trackFrame(uint32_t tEnd, const Blob& blob) {
    if (!blob.valid) { inCount_ = outCount_ = 0; return; }
    const V2 error = v2(blob.u - P.aimU, blob.v - P.aimV);
    const float radius = norm(error);

    // Convert "spot is this far off in the image" into "the joints should be
    // here". Because the frame is old, the correction is applied to the pose
    // the arm had when the frame was exposed, not to where it is now. For a
    // stationary iron that estimate does not move while the arm travels, so
    // camera delay cannot make the loop overshoot or oscillate.
    const bool useFeedback = P.poseFromFb >= 0.5f && P.fbValid >= 0.5f;
    const float lag = P.frameLagMs + (useFeedback ? 0.0f : P.servoLagMs);
    const V2 pose = historyAt(tEnd - static_cast<uint32_t>(lag), useFeedback);
    Mat2 J;
    if (!jacobianFor(pose.y, &J)) return;
    V2 move = solveDamped(J, error, 0.02f) * -1.0f;
    const float moveSize = norm(move);
    if (moveSize > 600.0f) move = move * (600.0f / moveSize);
    bool hit = false;
    const V2 estimate = clampSoft(pose + move, &hit);
    const float speed = norm(vel_);

    switch (spot_) {
      case SpotWaiting:
        if (seenStreak_ < 3) break;  // ignore a one-frame flash
        nearTiming_ = false;
        inCount_ = outCount_ = 0;
        if (radius > P.zoneIn) { spot_ = SpotMoving; goal_ = estimate; limited_ = hit; }
        else spot_ = SpotCentred;
        break;
      case SpotCentred:
        if (radius <= P.zoneOut) { outCount_ = 0; break; }
        if (++outCount_ < 2) break;  // two frames outside before leaving rest
        spot_ = SpotMoving;
        goal_ = estimate;
        limited_ = hit;
        inCount_ = 0;
        nearTiming_ = false;
        break;
      case SpotMoving:
        goal_ = goal_ + (estimate - goal_) * P.smooth;
        limited_ = hit;
        if (radius < P.zoneIn && speed < 25.0f) ++inCount_; else inCount_ = 0;
        // Servo deadband can leave the spot just outside zoneIn. Rather than
        // creep back and forth forever, accept "inside the rest zone and no
        // longer really moving" after a moment.
        if (radius < P.zoneOut && speed < 25.0f) {
          if (!nearTiming_) { nearTiming_ = true; nearSince_ = tEnd; }
        } else {
          nearTiming_ = false;
        }
        if (inCount_ >= 2 || (nearTiming_ && msSince(tEnd, nearSince_) > 1500)) {
          spot_ = SpotCentred;
          goal_ = stopPoint();
          outCount_ = 0;
          limited_ = false;
        }
        break;
    }
  }

  // ---- feedback calibration: sweep each joint, fit mV against pulse, then
  // time a small step to learn how far the servo trails its command.
  void calGoto() {
    const float lo = P.minUs[cal_.joint] + 8.0f, hi = P.maxUs[cal_.joint] - 8.0f;
    const float target = lo + (hi - lo) * static_cast<float>(cal_.index) / static_cast<float>(FbCalPoints - 1);
    goal_ = withAxis(sequenceHome_, cal_.joint, target);
    cal_.moving = true;
  }

  void abortSequence(const char* why) {
    goal_ = sequenceHome_;
    mode_ = ModeHold;
    say("%s", why);
  }

  bool fitFeedback(int joint) {
    float meanUs = 0.0f, meanMv = 0.0f;
    for (int i = 0; i < FbCalPoints; ++i) { meanUs += cal_.us[i]; meanMv += cal_.mv[i]; }
    meanUs /= static_cast<float>(FbCalPoints);
    meanMv /= static_cast<float>(FbCalPoints);
    float sxx = 0.0f, sxy = 0.0f;
    for (int i = 0; i < FbCalPoints; ++i) {
      sxx += (cal_.us[i] - meanUs) * (cal_.us[i] - meanUs);
      sxy += (cal_.us[i] - meanUs) * (cal_.mv[i] - meanMv);
    }
    const float slope = sxx > 0.0f ? sxy / sxx : 0.0f;
    const char* name = joint == Base ? "Base" : "Elbow";
    if (std::fabs(slope) < 0.03f) {
      char why[120];
      std::snprintf(why, sizeof why, "%s feedback did not follow the joint: check its wire (J%d), or J11/J12 swapped",
                    name, joint == Base ? 12 : 11);
      abortSequence(why);
      return false;
    }
    const float offset = meanMv - slope * meanUs;
    float worst = 0.0f;
    for (int i = 0; i < FbCalPoints; ++i) {
      worst = maxf(worst, std::fabs(cal_.mv[i] - (slope * cal_.us[i] + offset)) / std::fabs(slope));
    }
    if (worst > 25.0f + stepFor(joint)) {
      char why[120];
      std::snprintf(why, sizeof why, "%s feedback is not a straight line (off by %d us): calibration not saved",
                    name, static_cast<int>(worst));
      abortSequence(why);
      return false;
    }
    cal_.slope[joint] = slope;
    cal_.offset[joint] = offset;
    cal_.residualUs[joint] = worst;
    return true;
  }

  void fbCalTick(uint32_t now) {
    if (cal_.phase == 0) {
      if (cal_.moving) {
        if (!arrived()) return;
        cal_.moving = false;
        cal_.arrivedAt = now;
        cal_.sum = 0.0f;
        cal_.count = 0;
        return;
      }
      if (msSince(now, cal_.arrivedAt) < FbSettleMs) return;
      const float mv = in_.fbMv[cal_.joint];
      if (!isNum(mv) || mv < 40.0f) { abortSequence("Feedback dropped to 0 mV during the sweep: check the feedback wire"); return; }
      cal_.sum += mv;
      if (++cal_.count < FbAvgTicks) return;
      cal_.us[cal_.index] = axis(out_, cal_.joint);
      cal_.mv[cal_.index] = cal_.sum / static_cast<float>(cal_.count);
      if (++cal_.index < FbCalPoints) { calGoto(); return; }
      if (!fitFeedback(cal_.joint)) return;
      if (cal_.joint == Base) {
        cal_.joint = Elbow;
        cal_.index = 0;
        calGoto();
      } else {
        cal_.phase = 1;
        goal_ = sequenceHome_;
      }
      return;
    }
    if (cal_.phase == 1) {
      if (!arrived()) return;
      cal_.phase = 2;
      cal_.lagStep = 0;
      cal_.lagWaiting = false;
      cal_.lagAt = now;
      return;
    }
    // Lag test: jump the command a little and time the feedback reaching
    // halfway. The start level is averaged and the crossing must hold for two
    // ticks, so ADC noise cannot fake an early arrival.
    const int joint = cal_.lagStep / 2;
    const float us = (in_.fbMv[joint] - cal_.offset[joint]) / cal_.slope[joint];
    if (!cal_.lagWaiting) {
      const int32_t rested = msSince(now, cal_.lagAt);
      if (rested < 300) { cal_.sum = 0.0f; cal_.count = 0; return; }
      cal_.sum += us;
      ++cal_.count;
      if (rested < 500) return;
      const float home = axis(sequenceHome_, joint);
      const float size = maxf(LagStepUs, 1.5f * stepFor(joint));
      const float outward = home + size <= P.maxUs[joint] ? size : -size;
      cal_.lagStepSigned = cal_.lagStep % 2 == 0 ? outward : -outward;
      cal_.lagFrom = cal_.sum / static_cast<float>(cal_.count);
      cmd_ = goal_ = out_ = withAxis(cmd_, joint, axis(cmd_, joint) + cal_.lagStepSigned);
      vel_ = v2(0.0f, 0.0f);
      cal_.lagAt = now;
      cal_.lagWaiting = true;
      cal_.lagHits = 0;
      return;
    }
    const int32_t elapsed = msSince(now, cal_.lagAt);
    if ((us - cal_.lagFrom) / cal_.lagStepSigned >= 0.5f) {
      if (++cal_.lagHits == 1) cal_.lagFirstMs = elapsed;
    } else {
      cal_.lagHits = 0;
    }
    const bool reached = cal_.lagHits >= 2;
    if (!reached && elapsed < 500) return;
    if (reached) { cal_.lagSum += static_cast<float>(cal_.lagFirstMs); ++cal_.lagCount; }
    cal_.lagWaiting = false;
    cal_.lagAt = now;
    if (++cal_.lagStep < 4) return;

    for (int j = 0; j < 2; ++j) { P.fbSlope[j] = cal_.slope[j]; P.fbOffset[j] = cal_.offset[j]; }
    P.fbValid = 1.0f;
    const bool timed = cal_.lagCount >= 2;
    if (timed) P.servoLagMs = clampf(cal_.lagSum / static_cast<float>(cal_.lagCount), 20.0f, 250.0f);
    restOffset_ = v2(0.0f, 0.0f);
    markDirty();
    goal_ = sequenceHome_;
    mode_ = ModeHold;
    say("Feedback OK: base %.2f mV/us (fit +-%d us), elbow %.2f mV/us (+-%d us), servo lag %d ms%s",
        static_cast<double>(cal_.slope[Base]), static_cast<int>(cal_.residualUs[Base] + 0.5f),
        static_cast<double>(cal_.slope[Elbow]), static_cast<int>(cal_.residualUs[Elbow] + 0.5f),
        static_cast<int>(P.servoLagMs), timed ? "" : " (not measured, kept)");
  }

  // ---- probe: nudge each joint both ways around the current pose and measure
  // how the hot spot moves. That one measurement captures servo direction,
  // inverted mounting, link leverage, camera rotation/mirroring and height.
  //
  // Every pose that gets measured is approached from the same side (from
  // lower pulse). Printed joints and servo gears have free play; arriving the
  // same way each time takes it up identically, so it cancels out of the
  // differences instead of shrinking the measured response.
  void probeGoto(V2 target, V2 lead) {
    probe_.pending = target;
    probe_.leading = lead.x != 0.0f || lead.y != 0.0f;
    goal_ = target - lead;
    probe_.moving = true;
  }

  V2 probeTarget(float offsetUs) const {
    return withAxis(sequenceHome_, probe_.joint, axis(sequenceHome_, probe_.joint) + offsetUs);
  }

  // The undershoot is a small move, which a coarse joint could not make.
  float probeLead(int joint) const { return stepFor(joint) > 0.0f ? 0.0f : ProbeLeadUs; }
  V2 jointLead() const { return withAxis(v2(0.0f, 0.0f), probe_.joint, probeLead(probe_.joint)); }

  static bool insideFrame(V2 p) {
    return p.x >= 2.5f && p.x <= ImgW - 3.5f && p.y >= 2.5f && p.y <= ImgH - 3.5f;
  }

  void probeStartJoint(int joint) {
    probe_.joint = joint;
    const float here = axis(sequenceHome_, joint);
    const float step = stepFor(joint);
    probe_.room = minf(minf(here - P.minUs[joint] - probeLead(joint), P.maxUs[joint] - here), maxf(P.probeMaxUs, 1.5f * step));
    probe_.d = minf(maxf(ProbeScoutUs, step), probe_.room);
    probe_.phase = ProbeScout;
    probeGoto(probeTarget(probe_.d), v2(0.0f, 0.0f));  // already rising from home
  }

  void probeTick(uint32_t now) {
    if (msSince(now, probe_.startedAt) > 90000) { abortSequence("Probe timed out"); return; }
    if (!cameraFresh_) { abortSequence("Probe stopped: camera frames stalled"); return; }
    if (probe_.moving && arrived()) {
      if (probe_.leading) {  // undershoot reached: now rise onto the real pose
        probe_.leading = false;
        goal_ = probe_.pending;
        return;
      }
      probe_.moving = false;
      probe_.settleAt = now + ProbeSettleMs + static_cast<uint32_t>(P.servoLagMs);
      probe_.count = probe_.misses = 0;
      probe_.sum = v2(0.0f, 0.0f);
    }
  }

  void probeFrame(uint32_t tEnd, const Blob& blob) {
    if (probe_.moving) return;
    // Only frames exposed entirely after the arm settled.
    if (msSince(tEnd - FrameSpanMs, probe_.settleAt) < 0) return;
    if (!blob.valid) {
      if (++probe_.misses > 10) abortSequence("Probe stopped: hot spot lost");
      return;
    }
    if (blob.clipped) { abortSequence("Probe stopped: hot spot reached the image edge, start nearer the middle"); return; }
    const V2 p = v2(blob.u, blob.v);
    if (probe_.count > 0 && norm(p - probe_.first) > 0.7f) {
      probe_.count = 0;
      probe_.sum = v2(0.0f, 0.0f);
      if (++probe_.retries > 8) { abortSequence("Probe stopped: hot spot not steady, keep the iron still"); return; }
    }
    if (probe_.count == 0) probe_.first = p;
    probe_.sum = probe_.sum + p;
    if (++probe_.count < ProbeFrames) return;
    const V2 mean = probe_.sum * (1.0f / static_cast<float>(ProbeFrames));
    probe_.count = 0;
    probe_.sum = v2(0.0f, 0.0f);
    probeAdvance(mean);
  }

  void probeAdvance(V2 mean) {
    switch (probe_.phase) {
      case ProbeBaseline:
        probe_.p0 = mean;
        probeStartJoint(Base);
        break;
      case ProbeScout: {
        // A small first step sizes the real one, so the spot moves far enough
        // to measure well but stays inside the picture.
        const V2 shift = mean - probe_.p0;
        const float size = norm(shift);
        if (size < 0.3f) {
          if (probe_.d >= probe_.room - 0.5f) {
            char why[168];
            std::snprintf(why, sizeof why,
                          "Probe failed: %s stepped %d us but the spot moved only %.1f px. Check servo %d (J%d) turns its link and the iron is not moving with the arm",
                          probe_.joint == Base ? "base" : "elbow", static_cast<int>(probe_.d + 0.5f),
                          static_cast<double>(size), probe_.joint == Base ? 2 : 1, probe_.joint == Base ? 9 : 8);
            abortSequence(why);
            return;
          }
          // Try a bigger step. A coarse joint already starts at a full jump,
          // so it grows gently to keep the spot inside the picture.
          probe_.d = minf(probe_.d * (stepFor(probe_.joint) > 0.0f ? 1.5f : 3.0f), probe_.room);
          probeGoto(probeTarget(probe_.d), v2(0.0f, 0.0f));
          return;
        }
        const V2 perUs = shift * (1.0f / probe_.d);
        float d = clampf(probe_.d * P.probeShiftPx / size, ProbeMinUs, P.probeMaxUs);
        d = minf(d, probe_.room);
        while (d > ProbeMinUs && (!insideFrame(probe_.p0 + perUs * d) || !insideFrame(probe_.p0 - perUs * d))) d *= 0.85f;
        probe_.d = maxf(d, minf(maxf(ProbeMinUs, stepFor(probe_.joint)), probe_.room));
        probe_.phase = ProbeMinus;
        probeGoto(probeTarget(-probe_.d), jointLead());
        break;
      }
      case ProbeMinus:
        probe_.minus = mean;
        probe_.atMinus = axis(out_, probe_.joint);
        probe_.fbMinus = fbUs_[probe_.joint];
        probe_.phase = ProbePlus;
        probeGoto(probeTarget(probe_.d), v2(0.0f, 0.0f));  // rising all the way from the low pose
        break;
      case ProbePlus: {
        probe_.plus = mean;
        // Divide by the pulses actually sent at the two poses, not the ones asked for.
        float span = axis(out_, probe_.joint) - probe_.atMinus;
        if (std::fabs(span) < 1.0f) { abortSequence("Probe failed: the joint was never moved"); return; }
        // A damaged servo travels less than it is told. With calibrated
        // feedback, use the travel it actually made.
        const float measured = fbUs_[probe_.joint] - probe_.fbMinus;
        if (stepFor(probe_.joint) > 0.0f && P.fbValid >= 0.5f && isNum(measured) && measured * span > 0.0f &&
            std::fabs(measured) >= 0.3f * std::fabs(span)) {
          span = measured;
        }
        const V2 col = (probe_.plus - probe_.minus) * (1.0f / span);
        if (probe_.joint == Base) { probe_.J.a = col.x; probe_.J.c = col.y; }
        else { probe_.J.b = col.x; probe_.J.d = col.y; }
        probe_.shiftPx[probe_.joint] = norm(probe_.plus - probe_.minus) * 0.5f;
        probe_.stepUs[probe_.joint] = probe_.d;
        probe_.phase = ProbeReturn;
        probeGoto(sequenceHome_, jointLead());
        break;
      }
      case ProbeReturn: {
        const float drift = norm(mean - probe_.p0);
        // A coarse joint cannot be put back exactly: allow it one jump's worth of image shift.
        const float allowed = 0.9f + stepFor(probe_.joint) * norm(column(probe_.J, probe_.joint));
        if (drift > allowed) {
          char why[112];
          std::snprintf(why, sizeof why, "Probe failed: spot ended %.1f px from where it began (iron or arm shifted)",
                        static_cast<double>(drift));
          abortSequence(why);
          return;
        }
        if (probe_.joint == Base) {
          probe_.p0 = mean;
          probeStartJoint(Elbow);
        } else {
          probeFinish();
        }
        break;
      }
    }
  }

  void probeFinish() {
    const V2 base = column(probe_.J, Base), elbow = column(probe_.J, Elbow);
    const float nb = norm(base), ne = norm(elbow);
    const float cross = std::fabs(probe_.J.a * probe_.J.d - probe_.J.b * probe_.J.c);
    if (nb < 0.008f || ne < 0.008f) { abortSequence("Probe failed: response too small to use"); return; }
    if (cross < 0.15f * nb * ne) {
      abortSequence("Probe failed: both joints move the spot along the same line. Bend the elbow more and retry");
      return;
    }
    ProbePoint point;
    point.baseUs = sequenceHome_.x;
    point.elbowUs = sequenceHome_.y;
    point.J = probe_.J;
    storeProbe(P, point);
    markDirty();
    goal_ = sequenceHome_;
    mode_ = ModeHold;
    const float angle = std::asin(clampf(cross / (nb * ne), 0.0f, 1.0f)) * 57.29578f;
    say("Probe saved (%d total): base %.3f px/us, elbow %.3f px/us, %d deg apart. Press Track",
        static_cast<int>(P.probeCount), static_cast<double>(nb), static_cast<double>(ne),
        static_cast<int>(angle + 0.5f));
  }

  void busyText(char* out, size_t size) const {
    out[0] = '\0';
    if (mode_ == ModeFbCal) {
      if (cal_.phase == 0)
        std::snprintf(out, size, "%s sweep %d/%d", cal_.joint == Base ? "base" : "elbow", cal_.index + 1,
                      static_cast<int>(FbCalPoints));
      else std::snprintf(out, size, "timing servo response");
    } else if (mode_ == ModeProbe) {
      static const char* const names[] = {"reading start", "test step", "step -", "step +", "returning"};
      std::snprintf(out, size, "%s: %s", probe_.phase == ProbeBaseline ? "start" : probe_.joint == Base ? "base" : "elbow",
                    names[probe_.phase]);
    }
  }

  Gate gate_;
  Mode mode_;
  Spot spot_;
  bool gateTiming_, buttonTiming_, startReleased_;
  uint32_t gateSince_, buttonSince_, modeSince_;
  bool haveTick_;
  uint32_t lastTick_, now_;
  Inputs in_;
  float fbUs_[2];
  bool engaged_, synced_;
  V2 cmd_, goal_, vel_, restOffset_, sequenceHome_;
  V2 out_;          // pulses actually sent (differs from cmd_ only for a coarse joint)
  Params baseline_; // defaults of this sketch variant
  int restTicks_;
  Sample hist_[HistN];
  int histHead_, histCount_;
  bool haveFrame_, cameraFresh_;
  uint32_t lastFrameAt_, lastSeenAt_;
  Blob lastBlob_;
  int seenStreak_, inCount_, outCount_;
  uint32_t nearSince_;
  bool nearTiming_, limited_;
  float errPx_;
  bool stalling_;
  uint32_t stallSince_;
  Follow follow_[2];
  int followRestTicks_;
  bool followWait_;
  uint32_t followSince_, engagedAt_;
  float settleMv_[2];
  int stopCode_;
  bool dirty_;
  uint32_t dirtyAt_, paramVersion_, msgSeq_;
  char msg_[176];
  FbCalRun cal_;
  ProbeRun probe_;
};

}  // namespace armtracker

#endif  // ARM_TRACKER_CORE_H
