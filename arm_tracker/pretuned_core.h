#ifndef ARM_TRACKER_PRETUNED_CORE_H
#define ARM_TRACKER_PRETUNED_CORE_H

// Pre-tuned variant of the arm tracker: no limits to jog, no sweep, no probe.
// The image Jacobian (how each joint moves the hot spot) comes from the arm's
// geometry instead of being measured:
//
//   top view                       camera (looks straight down)
//                                    o
//                   forearm  L2     /
//                                  /   elbow angle: 0 = arm dead straight
//   base o-----------------------o
//          upper arm  L1       elbow
//
// Both joints turn about vertical axes, so the camera only moves in the bench
// plane. Turning the elbow carries the camera sideways to the forearm by L2 per
// radian. Turning the base carries it by [L1 sin(elbow), L1 cos(elbow) + L2] in
// the forearm's own frame (along it, to its left). The camera is fixed to the
// forearm, so in the image those two directions never change; only the base's
// share depends on how bent the elbow is.
//
// What geometry cannot tell is which way round things were bolted on: camera
// rotation and mirroring, and the turning sense of each servo. A wrong guess
// there makes the arm run away from the iron instead of towards it. So before
// it tracks for the first time the controller checks its guess: it hops one
// joint at a time by a degree or two, watches which way the spot goes, and
// picks the one of the 16 possible mountings that explains what it saw. The
// answer is kept in flash. Plain C++11, no Arduino dependencies: exercised by
// tests/test_arm_tracker_pretuned.cpp against the simulated arm.

#include "tracker_core.h"

namespace armtracker {

const float RadPerUs = 3.14159265f / 2000.0f;  // 180 degrees over 500..2500 us

// Only 4-byte fields: hashed as raw bytes to notice when the sketch's constants change.
struct ArmModel {
  float link1Mm;          // base axis to elbow axis
  float link2Mm;          // elbow axis to the camera
  float baseDir;          // +1: a longer pulse turns the upper arm counter-clockwise seen from above
  float elbowDir;         // the same for the forearm relative to the upper arm
  float elbowStraightUs;  // elbow pulse at which the arm is dead straight
  float mmPerPx;          // bench millimetres seen by one camera pixel
  float camRotDeg;        // 0, 90, 180 or 270: see cameraMatrix()
  float camMirror;        // 1 = image handedness flipped
};

struct PretunedConfig {
  ArmModel model;
  float minUs[2], maxUs[2], parkUs[2];  // [Base, Elbow]
  float selfCheck;                      // 1 = verify the mounting guess before tracking
  float requireFeedback;                // 1 = never drive the servos without a feedback voltage
  float elbowSide;                      // +1: the elbow works at pulses above the straight-arm pulse
  float elbowNearUs, elbowFarUs;        // its travel, measured from straight: nearest and most folded
};

// A servo told to go to the very end of its range can sit pressed against its
// own internal stop, which is how one gets cooked. Nothing here ever commands
// closer to either end than this (about 5 degrees).
const float EndMarginUs = 60.0f;

// Elbow travel for a given straight-arm pulse, kept off the servo's own end stops.
inline void elbowRange(const PretunedConfig& c, float straightUs, float* lo, float* hi) {
  const float lowest = HardMinUs + EndMarginUs, highest = HardMaxUs - EndMarginUs;
  const float nearStraight = clampf(straightUs + c.elbowSide * c.elbowNearUs, lowest, highest);
  const float folded = clampf(straightUs + c.elbowSide * c.elbowFarUs, lowest, highest);
  *lo = minf(nearStraight, folded);
  *hi = maxf(nearStraight, folded);
}

// What the self-check found, relative to the sketch's constants.
struct Orientation {
  int32_t d;          // 0..7: image correction, dihedral(d)
  int32_t r;          // -1 = the elbow servo turns the other way relative to the base servo
  float scale;        // spot travel seen / spot travel the constants predict
  int32_t confirmed;  // 1 = checked (or set by hand): track with it
};
inline Orientation defaultOrientation() {
  Orientation o;
  o.d = 0;
  o.r = 1;
  o.scale = 1.0f;
  o.confirmed = 0;
  return o;
}

inline Mat2 mul(const Mat2& p, const Mat2& q) {
  return mat2(p.a * q.a + p.b * q.c, p.a * q.b + p.b * q.d, p.c * q.a + p.d * q.c, p.c * q.b + p.d * q.d);
}
inline V2 mul(const Mat2& m, V2 v) { return v2(m.a * v.x + m.b * v.y, m.c * v.x + m.d * v.y); }
inline float dot(V2 a, V2 b) { return a.x * b.x + a.y * b.y; }

// The eight ways a square image can sit: bits 0-1 are quarter turns, bit 2 a
// mirror applied before the turn.
inline Mat2 dihedral(int index) {
  static const float turn[4][4] = {{1, 0, 0, 1}, {0, -1, 1, 0}, {-1, 0, 0, -1}, {0, 1, -1, 0}};
  const float* q = turn[index & 3];
  const float flip = (index & 4) ? -1.0f : 1.0f;
  return mat2(q[0], q[1] * flip, q[2], q[3] * flip);
}
inline int dihedralIndex(const Mat2& m) {
  for (int i = 0; i < 8; ++i) {
    const Mat2 c = dihedral(i);
    if (std::fabs(c.a - m.a) + std::fabs(c.b - m.b) + std::fabs(c.c - m.c) + std::fabs(c.d - m.d) < 0.1f) return i;
  }
  return 0;
}

// Image offset (columns, rows) of something that lies [along the forearm away
// from the elbow, to the forearm's left seen from above] of the camera axis.
//   rotation   0: far end of the forearm is at the image's right edge
//   rotation  90: far end at the bottom edge (highest row)
//   rotation 180: far end at the left edge
//   rotation 270: far end at the top edge
// These are raw sensor frames (what the page draws). An MLX90640 looking
// straight down gives mirror = 0.
inline int cameraIndex(const ArmModel& m) {
  const int turns = static_cast<int>(std::floor(m.camRotDeg / 90.0f + 0.5f));
  return (((turns % 4) + 4) % 4) | (m.camMirror >= 0.5f ? 4 : 0);
}

// Pixels the hot spot moves per microsecond of each joint, for a stationary
// iron near the aim point, with the elbow at this pulse.
inline Mat2 modelJacobian(const ArmModel& m, float elbowUs) {
  const float elbow = m.elbowDir * RadPerUs * (elbowUs - m.elbowStraightUs);  // signed, 0 = straight
  // Camera travel per radian of each joint, in the forearm's frame.
  const float baseAlong = m.link1Mm * std::sin(elbow);
  const float baseAcross = m.link1Mm * std::cos(elbow) + m.link2Mm;
  const float elbowAcross = m.link2Mm;
  // The spot moves opposite to the camera. Convert to pixels per microsecond.
  const float kb = -m.baseDir * RadPerUs / m.mmPerPx;
  const float ke = -m.elbowDir * RadPerUs / m.mmPerPx;
  const Mat2 inForearm = mat2(baseAlong * kb, 0.0f, baseAcross * kb, elbowAcross * ke);
  return mul(dihedral(cameraIndex(m)), inForearm);
}

// The constants that would have given this orientation directly. Its Jacobian
// is scale * dihedral(d) * J(constants) * diag(1, r) at every elbow pulse.
// (Reversing the elbow servo also swaps which side it bends to, which looks
// like a mirror image along the forearm; hence the extra flip.)
inline ArmModel applyOrientation(const ArmModel& m, const Orientation& o) {
  ArmModel out = m;
  Mat2 camera = mul(dihedral(o.d), dihedral(cameraIndex(m)));
  if (o.r < 0) {
    camera = mul(camera, mat2(-1.0f, 0.0f, 0.0f, 1.0f));
    out.elbowDir = -m.elbowDir;
  }
  const int index = dihedralIndex(camera);
  out.camRotDeg = 90.0f * static_cast<float>(index & 3);
  out.camMirror = (index & 4) ? 1.0f : 0.0f;
  out.mmPerPx = m.mmPerPx / o.scale;
  return out;
}

// Turns the sketch's plain-language constants into limits, park pose and model.
// Angles in degrees; bendSide +1 means the elbow works at pulses above the
// straight-arm pulse, -1 below it.
inline PretunedConfig makePretunedConfig(float upperArmMm, float forearmMm, float baseCentreUs, float baseSwingDeg,
                                         int baseDirection, float elbowStraightUs, int elbowBendSide,
                                         float elbowMinBendDeg, float elbowMaxBendDeg, int elbowDirection,
                                         float cameraHeightMm, float cameraFovDeg, int cameraRotationDeg,
                                         bool cameraMirror, bool selfCheck, bool requireFeedback) {
  const float usPerDeg = 2000.0f / 180.0f;
  const float lowest = HardMinUs + EndMarginUs, highest = HardMaxUs - EndMarginUs;
  PretunedConfig c;
  std::memset(&c, 0, sizeof c);
  c.model.link1Mm = upperArmMm;
  c.model.link2Mm = forearmMm;
  c.model.baseDir = baseDirection >= 0 ? 1.0f : -1.0f;
  c.model.elbowDir = elbowDirection >= 0 ? 1.0f : -1.0f;
  c.model.elbowStraightUs = elbowStraightUs;
  c.model.mmPerPx = 2.0f * cameraHeightMm * std::tan(cameraFovDeg * 0.5f * 3.14159265f / 180.0f) / static_cast<float>(ImgW);
  c.model.camRotDeg = static_cast<float>(cameraRotationDeg);
  c.model.camMirror = cameraMirror ? 1.0f : 0.0f;
  c.minUs[Base] = clampf(baseCentreUs - baseSwingDeg * usPerDeg, lowest, highest);
  c.maxUs[Base] = clampf(baseCentreUs + baseSwingDeg * usPerDeg, lowest, highest);
  c.elbowSide = elbowBendSide >= 0 ? 1.0f : -1.0f;
  c.elbowNearUs = elbowMinBendDeg * usPerDeg;
  c.elbowFarUs = elbowMaxBendDeg * usPerDeg;
  elbowRange(c, elbowStraightUs, &c.minUs[Elbow], &c.maxUs[Elbow]);
  for (int j = 0; j < 2; ++j) c.parkUs[j] = std::floor(0.5f * (c.minUs[j] + c.maxUs[j]) + 0.5f);
  c.selfCheck = selfCheck ? 1.0f : 0.0f;
  c.requireFeedback = requireFeedback ? 1.0f : 0.0f;
  return c;
}

// Starting (and factory-reset) parameters for the pre-tuned build.
inline Params pretunedParams(const PretunedConfig& c, const Params& tuning) {
  Params p = tuning;
  for (int j = 0; j < 2; ++j) {
    p.minUs[j] = c.minUs[j];
    p.maxUs[j] = c.maxUs[j];
    p.parkUs[j] = c.parkUs[j];
  }
  p.autoTrack = 1.0f;
  p.probeCount = 0;
  return p;
}

inline uint32_t hashBytes(const void* data, size_t size, uint32_t hash) {
  const unsigned char* bytes = static_cast<const unsigned char*>(data);
  for (size_t i = 0; i < size; ++i) { hash ^= bytes[i]; hash *= 16777619u; }
  return hash;
}

// What to keep from flash at power-up. "Geometry" is the arm as built (links,
// travel, camera, the two safety switches); "tuning" is the behaviour numbers.
// Things taught on the arm itself (limits and park pose set on the page, the
// checked mounting, the straight-arm pulse) survive a change of behaviour
// numbers. Nothing survives a change to the geometry.
struct RestorePlan {
  bool keepTaught;     // limits, park pose, mounting, straight-arm pulse
  bool keepBehaviour;  // and the behaviour sliders as last set on the page
};
inline RestorePlan planRestore(bool haveHashes, uint32_t storedGeometry, uint32_t storedTuning, uint32_t geometry,
                               uint32_t tuning) {
  RestorePlan plan;
  plan.keepTaught = haveHashes && storedGeometry == geometry;
  plan.keepBehaviour = plan.keepTaught && storedTuning == tuning;
  return plan;
}

// Self-check constants.
const int CheckFrames = 2;            // steady frames averaged for each reading
const float CheckSteadyPx = 0.7f;     // those frames must agree this closely
const int CheckLostFrames = 6;        // frames with no spot after a hop before going back
const float CheckHopPx = 3.5f;        // spot travel a hop aims for
const float CheckHopMinPx = 1.5f, CheckHopMaxPx = 10.0f;
const float CheckHopMinUs = 8.0f, CheckHopMaxUs = 70.0f;
const float CheckEdgePx = 2.0f;       // keep the spot this far inside the image whichever way it goes
const float CheckSeenPx = 0.6f;       // a shift smaller than this says nothing about direction
const int CheckSamples = 4;           // hops kept
const float CheckScaleMin = 0.3f, CheckScaleMax = 3.0f;
const float CheckFitGood = 0.12f;     // unexplained share of the spot's travel, best mounting
const float CheckFitRival = 0.15f;    // every other mounting must be worse than this
const uint32_t CheckStartMs = 1200;   // let the arm stop swinging after the servos engage
const float RunawayPx = 2.5f;         // spot ended this much further out than where a move began
const int RunawayStrikes = 3;
const int32_t LongPressMs = 2500;
const int MaxStuckPerStart = 6;
const int32_t FenceMs = 30000;        // travel fenced off after meeting something is tried again after this long
const float StartTestUs = 50.0f;      // how far each joint is moved to prove it is free after START
const float MinTravelUs = 60.0f;      // never squeeze a joint's travel below this

// Motion and tracking constants.
const int MaxSmoothTicks = 30;        // longest output smoothing: 300 ms
const float SolveDamping = 0.004f;    // px/us: only bites when the arm is nearly straight
const int32_t SettleMarginMs = 30;    // beyond the servo lag, before a frame counts as taken at rest
const int TrackFrames = 10;           // frames at rest used to judge whether the iron is moving
const float TravelPx = 2.0f;          // it must have covered this much in a straight line to count as going somewhere
const float StillPxPerS = 1.5f;       // slower than this the iron counts as standing still
const float LeadFrac = 0.6f;          // land this share of the rest zone ahead of a moving iron ...
const float LeadSec = 0.6f;           // ... but no more than it covers in this time
const float MaxPredictSec = 0.9f;     // never extrapolate the iron's path further than this
const float JumpPx = 3.5f;            // a change this sudden is the iron being put down elsewhere
const float FarPx = 1.5f;             // this far outside the rest zone, react on the first frame
const float ReactSec = 0.35f;         // an iron that will have left the rest zone by then is not waited for
const float MinMoveUs = 6.0f;         // a correction smaller than this is lost in the servo's deadband anyway
const float TrimMinUs = 25.0f;        // moves at least this long refine the image scale

class PretunedController : public Controller {
 public:
  PretunedController() {
    std::memset(&model_, 0, sizeof model_);
    haveModel_ = selfCheck_ = needFeedback_ = false;
    orient_ = defaultOrientation();
    orientVersion_ = 1;
    effective_ = model_;
    resetSession();
    resetCheck();
    clearSamples();
    strikes_ = 0;
    std::memset(&config_, 0, sizeof config_);
    extrasVersion_ = 1;
    savedScale_ = 1.0f;
    ringN_ = ringAt_ = 0;
    ringLast_ = prevOut_ = v2(0.0f, 0.0f);
    lastMoveAt_ = fbMovedAt_ = 0;
    fbRef_[Base] = fbRef_[Elbow] = NAN;
    seenN_ = 0;
    seenPose_ = carryV_ = landSum_ = v2(0.0f, 0.0f);
    carryCovered_ = 0.0f;
    carryAt_ = 0;
    haveCarry_ = false;
    sacStartErr_ = sacLastErr_ = sacLeadPx_ = 0.0f;
    sacFrom_ = sacSeen_ = v2(0.0f, 0.0f);
    sacLed_ = sacStill_ = false;
    sacCount_ = landN_ = 0;
    trimN_ = 0;
    learning_ = true;
    smoothTicks_ = 15;
    moves_ = 0;
    prevPressed_ = pressCounts_ = pressUsed_ = false;
    pressSince_ = 0;
    restTiming_ = false;
    restSince_ = lastParkAt_ = 0;
    wasArmed_ = false;
    noFeedback_ = false;
    lastFit_ = lastRival_ = NAN;
    test_ = TestIdle;
    testSince_ = 0;
    testTiming_ = testPassed_ = false;
  }

  void setModel(const ArmModel& model, bool selfCheck, bool requireFeedback) {
    model_ = model;
    haveModel_ = true;
    selfCheck_ = selfCheck;
    needFeedback_ = requireFeedback;
    refreshEffective();
  }

  void configure(const PretunedConfig& c, const Params& tuning) {
    config_ = c;
    setDefaults(pretunedParams(c, tuning));
    setModel(c.model, c.selfCheck >= 0.5f, c.requireFeedback >= 0.5f);
  }

  // Flash holds behaviour numbers saved under an older sketch: take the
  // sketch's again, keeping everything that was taught on the arm.
  void adoptSketchTuning(const Params& tuning) {
    int count = 0;
    const ParamInfo* table = paramTable(&count);
    for (int i = 0; i < count; ++i) P.*(table[i].field) = tuning.*(table[i].field);
    sanitize(P);
    markDirty();
  }

  // ---- the elbow pulse at which the arm is dead straight. The sketch's value
  // is a starting point: jog the elbow straight on the page and press the
  // button, and the travel limits move with it.
  float elbowStraightUs() const { return model_.elbowStraightUs; }
  uint32_t extrasVersion() const { return extrasVersion_; }
  void loadElbowStraight(float us) {
    if (!isNum(us) || us < HardMinUs || us > HardMaxUs) return;
    model_.elbowStraightUs = us;
    refreshEffective();
  }
  bool setStraightHere() {
    if (!haveModel_) return refuse("This build has no pre-tuned model");
    if (!engaged_ || mode_ != ModeHold) return refuse("Press Hold, jog the elbow until the arm is dead straight, then press this");
    if (!atRest()) return refuse("Wait for the arm to stop first");
    const float straight = std::floor(out_.y + 0.5f);
    float lo = 0.0f, hi = 0.0f;
    elbowRange(config_, straight, &lo, &hi);
    if (hi - lo < MinTravelUs)
      return refuse("With the arm straight here the elbow has no travel left on this side: set ELBOW_BEND_SIDE the other way in the sketch");
    model_.elbowStraightUs = straight;
    refreshEffective();
    P.minUs[Elbow] = lo;
    P.maxUs[Elbow] = hi;
    P.parkUs[Elbow] = std::floor(0.5f * (lo + hi) + 0.5f);
    sessMin_[Elbow] = HardMinUs;
    sessMax_[Elbow] = HardMaxUs;
    fenced_[Elbow] = false;
    markDirty();
    ++extrasVersion_;
    goal_ = withAxis(cmd_, Elbow, P.parkUs[Elbow]);  // off the straight line, into the travel it may use
    say("Arm is straight at elbow %d us. Elbow travel is now %d-%d us: moving to the middle of it",
        static_cast<int>(straight), static_cast<int>(lo), static_cast<int>(hi));
    return true;
  }

  // Shadows Controller::atRest(): also waits for the smoothed output to catch up.
  bool atRest() const { return Controller::atRest() && (!engaged_ || norm(out_ - cmd_) < 0.05f); }
  // Moves started since tracking began (for the tests and the page).
  int moves() const { return moves_; }
  // Refining the image scale from full moves can be switched off (tests).
  void setScaleLearning(bool on) { learning_ = on; }
  // How long each change of pulse is spread over: this is what rounds the
  // corners of a move. Longer is softer on a springy arm and adds the same
  // time to every move.
  void setSmoothingMs(float ms) {
    smoothTicks_ = static_cast<int>(clampf(ms, 10.0f, 10.0f * MaxSmoothTicks) / 10.0f + 0.5f);
    ringN_ = 0;
  }
  int smoothingMs() const { return 10 * smoothTicks_; }

  bool hasModel() const { return haveModel_; }
  const ArmModel& effectiveModel() const { return effective_; }
  const Orientation& orientation() const { return orient_; }
  uint32_t orientationVersion() const { return orientVersion_; }
  int hops() const { return hops_; }
  int strikes() const { return strikes_; }
  float sessionMin(int joint) const { return sessMin_[joint]; }
  float sessionMax(int joint) const { return sessMax_[joint]; }
  bool feedbackMissing() const { return noFeedback_; }
  // True for the second or so after START while the joints are proved free.
  bool startTesting() const { return test_ == TestSettle || test_ == TestMove; }

  // True while the mounting guess is still being checked (short single-joint hops).
  bool checking() const { return mode_ == ModeTrack && checkNeeded() && !startTesting(); }

  // The Jacobian tracking uses right now (probes saved from the page win over the model).
  bool jacobianNow(float elbowUs, Mat2* out) const { return jacobianFor(elbowUs, out); }

  // From flash. Anything implausible is ignored.
  void loadOrientation(const Orientation& o) {
    if (o.d < 0 || o.d > 7 || (o.r != 1 && o.r != -1) || !isNum(o.scale)) return;
    orient_ = o;
    orient_.scale = clampf(o.scale, CheckScaleMin, CheckScaleMax);
    orient_.confirmed = o.confirmed ? 1 : 0;
    savedScale_ = orient_.scale;
    refreshEffective();
  }

  // Forget the checked orientation and check again (page button, or START held down).
  bool recheck() {
    if (!haveModel_) return refuse("This build has no pre-tuned model");
    if (!selfCheck_) return refuse("The self-check is switched off in the sketch (SELF_CHECK)");
    orient_.confirmed = 0;
    orientChanged();
    clearSamples();
    resetCheck();
    strikes_ = 0;
    if (mode_ == ModeTrack) { goal_ = stopPoint(); spot_ = SpotWaiting; }
    say("Self-check will run again: hold the hot iron still in view");
    return true;
  }

  // Back to the sketch's own values, unchecked (factory reset).
  void forgetOrientation() {
    orient_ = defaultOrientation();
    orientChanged();
    clearSamples();
    resetCheck();
    strikes_ = 0;
  }

  // Set the mounting by hand from the page, relative to what is in use now.
  //   0 camera a quarter turn, 1 camera mirrored, 2 elbow servo reversed, 3 base servo reversed
  bool adjustOrientation(int what) {
    if (!haveModel_) return refuse("This build has no pre-tuned model");
    Mat2 d = dihedral(orient_.d);
    int r = orient_.r;
    if (what == 0) d = mul(dihedral(1), d);
    else if (what == 1) d = mul(mat2(-1.0f, 0.0f, 0.0f, 1.0f), d);
    else if (what == 2) r = -r;
    else if (what == 3) { d = mul(dihedral(2), d); r = -r; }  // both columns reversed, then the elbow's back
    else return false;
    orient_.d = dihedralIndex(d);
    orient_.r = r;
    orient_.confirmed = 1;
    orientChanged();
    clearSamples();
    resetCheck();
    strikes_ = 0;
    if (mode_ == ModeTrack) resetTracking();
    describe("Mounting set by hand");
    return true;
  }

  // Call every 10 ms (replaces Controller::tick).
  void tick(uint32_t now, const Inputs& in) {
    const Mode modeBefore = mode_;
    Controller::tick(now, in);

    const bool armedNow = gate_ == GateArmed;
    if (armedNow && !wasArmed_) resetSession();  // each START gets the full travel back
    wasArmed_ = armedNow;
    if (!armedNow) noFeedback_ = false;
    if (mode_ != ModeTrack) { resetCheck(); resetEstimate(); }
    noteMotion(now);
    expireFences(now);

    // Refused to drive because the feedback voltage is missing: say exactly that.
    if (haveModel_ && modeBefore == ModeSync && mode_ == ModeRelaxed && !feedbackPresent()) noFeedback_ = true;
    if (noFeedback_ && feedbackPresent() && mode_ != ModeRelaxed) noFeedback_ = false;

    runStartTest(now);
    watchStartButton(now, in.startPressed);
    rememberRestPose(now);
  }

  // Replaces Controller::ledOn: adds the self-check and the no-feedback code.
  bool ledOn(uint32_t now) const {
    if (noFeedback_ && gate_ == GateArmed && mode_ == ModeRelaxed) {
      const uint32_t phase = now % (7u * 400u + 1800u);
      return phase < 7u * 400u && phase % 400u < 200u;
    }
    if (startTesting() || (checking() && cameraFresh_)) return now % 200u < 100u;
    return Controller::ledOn(now);
  }

 protected:
  bool calibrated() const override { return P.probeCount > 0 || (haveModel_ && feedbackPresent()); }

  const char* notCalibratedText(bool atStart) const override {
    if (haveModel_ && !feedbackPresent())
      return "No joint feedback voltage, so the servos are not driven: that voltage is what catches a stalled servo. "
             "Check the green wires (J11, J12), or set REQUIRE_FEEDBACK to false in the sketch";
    return Controller::notCalibratedText(atStart);
  }

  bool jacobianFor(float elbowUs, Mat2* out) const override {
    if (P.probeCount > 0 || !haveModel_) return jacobianAt(P, elbowUs, out);
    *out = modelJacobian(effective_, elbowUs);
    return true;
  }

  // Limits from the sketch, narrowed by anything the arm ran into since START.
  V2 clampSoft(V2 q, bool* hit) const override {
    V2 r = q;
    for (int j = 0; j < 2; ++j) r = withAxis(r, j, clampf(axis(q, j), lowLimit(j), highLimit(j)));
    if (hit) *hit = std::fabs(r.x - q.x) > 0.5f || std::fabs(r.y - q.y) > 0.5f;
    return r;
  }

  // A joint met the end of its real travel (or an obstacle) inside the limits
  // the sketch assumed. Rather than stop tracking, stay out of that region
  // until the next START.
  bool stuckHandled(int joint, float stoppedAtUs, float direction) override {
    if (startTesting()) {
      // It never answered its very first move: it was not following to begin
      // with, so "back off the way it came" means nothing. Cut the power.
      test_ = TestDone;
      char why[128];
      std::snprintf(why, sizeof why, "%s servo did not move when driven at start-up (near %d us): pressed against something, or feedback wires swapped (J11/J12)",
                    joint == Base ? "base" : "elbow", static_cast<int>(stoppedAtUs + 0.5f));
      fault(why);
      return true;
    }
    if (!haveModel_ || mode_ != ModeTrack) return false;
    if (++stuckCount_ > MaxStuckPerStart) return false;
    const float here = axis(cmd_, joint);  // already backed off
    if (direction > 0.0f) sessMax_[joint] = minf(sessMax_[joint], here);
    else sessMin_[joint] = maxf(sessMin_[joint], here);
    fenceAt_[joint] = now_;
    fenced_[joint] = true;
    resetTracking();
    resetCheck();
    resetEstimate();
    say("%s could not get past %d us (end of its travel, or blocked): staying %s %d us for half a minute. "
        "If that is its real end of travel, narrow %s in the sketch",
        joint == Base ? "Base" : "Elbow", static_cast<int>(stoppedAtUs + 0.5f), direction > 0.0f ? "below" : "above",
        static_cast<int>(here + 0.5f), joint == Base ? "BASE_SWING_DEG" : "the ELBOW bend range");
    (void)direction;
    return true;
  }

  void extraStatus(JsonOut& out) const override {
    if (!haveModel_) return;
    out.raw(","); out.key("pt"); out.raw("{");
    out.key("chk"); out.integer(checking());
    out.raw(","); out.key("st"); out.integer(startTesting());
    out.raw(","); out.key("auto"); out.integer(selfCheck_);
    out.raw(","); out.key("ok"); out.integer(orient_.confirmed);
    out.raw(","); out.key("hops"); out.integer(hops_);
    out.raw(","); out.key("fit"); out.num(lastFit_, 2);
    out.raw(","); out.key("alt"); out.num(lastRival_, 2);
    out.raw(","); out.key("rot"); out.num(effective_.camRotDeg, 0);
    out.raw(","); out.key("mir"); out.integer(effective_.camMirror >= 0.5f);
    out.raw(","); out.key("bdir"); out.integer(effective_.baseDir >= 0.0f ? 1 : -1);
    out.raw(","); out.key("edir"); out.integer(effective_.elbowDir >= 0.0f ? 1 : -1);
    out.raw(","); out.key("mm"); out.num(effective_.mmPerPx, 2);
    out.raw(","); out.key("str"); out.num(model_.elbowStraightUs, 0);
    out.raw(","); out.key("nofb"); out.integer(noFeedback_);
    out.raw(","); out.key("strikes"); out.integer(strikes_);
    out.raw(","); out.key("spd"); out.pair(baseline_.speed, baseline_.accel, 0);
    out.raw(","); out.key("slim"); out.raw("[");
    out.num(lowLimit(Base), 0); out.raw(","); out.num(highLimit(Base), 0); out.raw(",");
    out.num(lowLimit(Elbow), 0); out.raw(","); out.num(highLimit(Elbow), 0); out.raw("]");
    out.raw("}");
  }

  // ---- motion. These servos ignore command changes smaller than their
  // deadband, so a slowly changing pulse does not give slow motion: it gives a
  // string of small jerks. Smooth here therefore means decisive: every move is
  // one clean ramp up, cruise and ramp down at a rate the servo follows
  // continuously, ending exactly on its target with no slow creep at the end.
  void stepProfile(float dt) override {
    if (!haveModel_) { Controller::stepProfile(dt); return; }
    const V2 delta = goal_ - cmd_;
    const float dist = norm(delta);
    const float accel = maxf(P.accel, 50.0f);
    if (dist < 0.3f && norm(vel_) <= 1.01f * accel * dt) {
      cmd_ = goal_;
      vel_ = v2(0.0f, 0.0f);
      return;
    }
    // Fastest speed from which braking at `accel` still stops on the target
    // (exact for this tick length, so the speed falls in equal steps to zero).
    const float half = 0.5f * accel * dt;
    const float want = minf(P.speed, std::sqrt(half * half + 2.0f * accel * dist) - half);
    V2 change = (dist > 1.0e-4f ? delta * (want / dist) : v2(0.0f, 0.0f)) - vel_;
    const float size = norm(change), most = accel * dt;
    if (size > most) change = change * (most / size);
    vel_ = vel_ + change;
    cmd_ = cmd_ + vel_ * dt;
    cmd_ = v2(clampf(cmd_.x, HardMinUs, HardMaxUs), clampf(cmd_.y, HardMinUs, HardMaxUs));
  }

  // The ramps above have sharp corners (acceleration switches on and off at
  // once), which is what sets a long arm ringing. Averaging the pulse over a
  // few ticks turns each corner into a short curve.
  void updateOutput() override {
    if (!haveModel_ || P.elbowStepUs > 0.0f || mode_ == ModeFbCal) {
      Controller::updateOutput();
      ringN_ = 0;
      return;
    }
    // A jump in the command (first pulse after START, backing off a stop) is
    // meant as a jump and goes straight out.
    if (ringN_ == 0 || norm(cmd_ - ringLast_) > 0.03f * P.speed + 6.0f) {
      for (int i = 0; i < smoothTicks_; ++i) ring_[i] = cmd_;
      ringN_ = smoothTicks_;
      ringAt_ = 0;
    } else {
      ring_[ringAt_] = cmd_;
      ringAt_ = (ringAt_ + 1) % smoothTicks_;
    }
    ringLast_ = cmd_;
    V2 sum = v2(0.0f, 0.0f);
    for (int i = 0; i < smoothTicks_; ++i) sum = sum + ring_[i];
    out_ = sum * (1.0f / static_cast<float>(smoothTicks_));
  }

  V2 stopPoint() const override {
    if (!haveModel_) return Controller::stopPoint();
    const float speed = norm(vel_);
    if (speed < 0.01f) return cmd_;
    return cmd_ + vel_ * (0.5f * speed / maxf(P.accel, 50.0f) + 0.005f);
  }

  // ---- tracking: look, then move. A frame taken while the arm is moving is
  // smeared and badly timed, so it is not steered by: each move is planned
  // from frames taken at rest, flown in one piece, and checked on landing.
  void trackTick(uint32_t now) override {
    if (startTesting()) return;  // runStartTest() is moving the arm
    if (checkNeeded()) { checkTick(now); return; }
    if (!haveModel_) { Controller::trackTick(now); return; }
    if (spot_ == SpotWaiting) return;
    const bool lost = !cameraFresh_ || msSince(now, lastSeenAt_) > static_cast<int32_t>(P.lostMs);
    if (!lost) return;
    // The spot left the picture during a move that was already taking it further out.
    if (spot_ == SpotMoving && !sacLed_ && sacLastErr_ > sacStartErr_ + RunawayPx) {
      strike();
      if (checkNeeded()) return;
    }
    spot_ = SpotWaiting;
    seenStreak_ = 0;
    resetEstimate();
    // A move already under way was planned from good frames and is finished.
    // With no frames at all the arm stops where it is.
    if (!cameraFresh_) goal_ = stopPoint();
    say(cameraFresh_ ? "Hot spot lost: holding position" : "Camera frames stopped: holding position");
  }

  void trackFrame(uint32_t tEnd, const Blob& blob) override {
    if (startTesting()) return;
    if (checkNeeded()) { checkFrame(tEnd, blob); return; }
    if (!haveModel_) { Controller::trackFrame(tEnd, blob); return; }
    if (!blob.valid) { outCount_ = 0; return; }
    const V2 error = v2(blob.u - P.aimU, blob.v - P.aimV);
    const float radius = norm(error);
    if (spot_ == SpotMoving) sacLastErr_ = radius;
    if (!frameAtRest(tEnd)) return;
    Mat2 J;
    if (!jacobianFor(out_.y, &J)) return;
    const V2 centred = out_ + reachFor(error);  // where the joints would have to be to centre this spot
    noteTarget(tEnd, centred, J);

    switch (spot_) {
      case SpotWaiting:
        if (seenStreak_ < 2) break;  // ignore a one-frame flash
        outCount_ = sacCount_ = 0;
        if (radius > P.zoneIn) beginMove(J, radius, false);
        else spot_ = SpotCentred;
        break;
      case SpotCentred: {
        // Just outside the rest zone could be a noisy frame: wait for a second
        // one. Well outside it, go now.
        bool go = false;
        if (radius > P.zoneOut) go = ++outCount_ >= 2 || radius > P.zoneOut + FarPx;
        else outCount_ = 0;
        // An iron known to be travelling outwards is not waited for either:
        // go as soon as it is about to leave the rest zone.
        if (!go && radius > P.zoneIn) {
          const Iron now = iron(J);
          const V2 drift = mul(J, now.v) * -1.0f;  // how the spot is moving across the image
          go = now.travelling && dot(error, drift) > 0.0f && norm(error + drift * ReactSec) > P.zoneOut;
        }
        if (!go) break;
        sacCount_ = 0;
        beginMove(J, radius, false);
        break;
      }
      case SpotMoving: {
        // The first frame after a hard stop can catch the arm still ringing.
        // Unless the spot is plainly well off, look twice and judge the mean.
        if (++landN_ < 2 && radius <= P.zoneOut + FarPx) { landSum_ = error; break; }
        const bool twice = landN_ >= 2 && seenN_ >= 2;
        const V2 seenError = twice ? (landSum_ + error) * 0.5f : error;
        landed(J, twice ? (seen_[seenN_ - 1].m + seen_[seenN_ - 2].m) * 0.5f : centred, norm(seenError), twice);
        break;
      }
    }
  }

 private:
  enum Check { CheckWait, CheckBefore, CheckHop, CheckAfter, CheckReturn };
  struct HopSample {
    V2 dz;     // how the spot moved
    V2 base;   // what the sketch's constants predicted from the base's part of the hop
    V2 elbow;  // and from the elbow's part
  };

  bool checkNeeded() const { return haveModel_ && selfCheck_ && !orient_.confirmed && P.probeCount == 0; }

  bool feedbackPresent() const {
    if (!needFeedback_) return true;
    return isNum(in_.fbMv[Base]) && in_.fbMv[Base] >= 40.0f && isNum(in_.fbMv[Elbow]) && in_.fbMv[Elbow] >= 40.0f;
  }

  float lowLimit(int joint) const { return minf(maxf(P.minUs[joint], sessMin_[joint]), highLimit(joint)); }
  float highLimit(int joint) const { return minf(P.maxUs[joint], sessMax_[joint]); }

  void refreshEffective() { effective_ = applyOrientation(model_, orient_); }
  void orientChanged() { refreshEffective(); savedScale_ = orient_.scale; ++orientVersion_; }

  void resetSession() {
    sessMin_[Base] = sessMin_[Elbow] = HardMinUs;
    sessMax_[Base] = sessMax_[Elbow] = HardMaxUs;
    fenced_[Base] = fenced_[Elbow] = false;
    fenceAt_[Base] = fenceAt_[Elbow] = 0;
    stuckCount_ = 0;
  }

  // Whatever the arm met may have been a hand, or the check may have been
  // wrong. After a while the fenced-off travel is opened again; if the stop is
  // real the arm finds it again, gently, and steps back as before.
  void expireFences(uint32_t now) {
    for (int j = 0; j < 2; ++j) {
      if (!fenced_[j] || msSince(now, fenceAt_[j]) < FenceMs) continue;
      fenced_[j] = false;
      sessMin_[j] = HardMinUs;
      sessMax_[j] = HardMaxUs;
    }
  }

  void resetCheck() {
    check_ = CheckWait;
    checkFresh_ = true;
    steadyCount_ = missCount_ = 0;
    steadyFirst_ = steadySum_ = before_ = hopFrom_ = v2(0.0f, 0.0f);
    settleAt_ = 0;
    hopJoint_ = Base;
    hopUs_ = 0.0f;
  }

  void clearSamples() {
    sampleCount_ = 0;
    hops_ = 0;
    nextJoint_ = Base;
    hopPx_[Base] = hopPx_[Elbow] = CheckHopPx;
    hopFlip_[Base] = hopFlip_[Elbow] = false;
    weak_[Base] = weak_[Elbow] = 0;
    lastFit_ = lastRival_ = NAN;
  }

  void describe(const char* lead) {
    say("%s: camera rotation %d%s, base servo %s, elbow servo %s, %.1f mm per pixel",
        lead, static_cast<int>(effective_.camRotDeg), effective_.camMirror >= 0.5f ? " mirrored" : "",
        effective_.baseDir >= 0.0f ? "+1" : "-1", effective_.elbowDir >= 0.0f ? "+1" : "-1",
        static_cast<double>(effective_.mmPerPx));
  }

  void strike() {
    if (!selfCheck_ || ++strikes_ < RunawayStrikes) return;
    strikes_ = 0;
    orient_.confirmed = 0;
    orientChanged();
    clearSamples();
    resetCheck();
    resetEstimate();
    goal_ = stopPoint();
    spot_ = SpotWaiting;
    say("Tracking kept taking the spot the wrong way: checking again which way the camera and servos face");
  }

  // The joint move that would bring a spot at this image offset to the aim
  // point. The arm lands on the result in one move, so this is worked out
  // properly rather than as a cautious step: with the response the joints
  // have half way there (the base's leverage changes as the elbow bends), and
  // allowing for the picture turning about its centre as the forearm swings.
  V2 reachFor(V2 error) const {
    V2 move = v2(0.0f, 0.0f);
    for (int pass = 0; pass < 2; ++pass) {
      Mat2 J;
      if (!jacobianFor(out_.y + 0.5f * move.y, &J)) return move;
      if (haveModel_ && P.probeCount == 0) {
        // Both joints turn the camera, at RadPerUs per microsecond each. A spot
        // off-centre goes round with it; half the offset is its mean over the move.
        const float turn = effective_.camMirror >= 0.5f ? 1.0f : -1.0f;
        const V2 round = v2(-error.y, error.x) * (0.5f * turn * RadPerUs);
        J.a += round.x * effective_.baseDir;
        J.c += round.y * effective_.baseDir;
        J.b += round.x * effective_.elbowDir;
        J.d += round.y * effective_.elbowDir;
      }
      move = solveDamped(J, error, SolveDamping) * -1.0f;
      const float size = norm(move);
      if (size > 600.0f) move = move * (600.0f / size);
    }
    return move;
  }

  // ---- when is the arm really still? The command stopping is not enough: the
  // output is smoothed, the servo trails it, and a servo that could not keep
  // up is still catching up (its feedback voltage shows that, calibrated or not).
  void noteMotion(uint32_t now) {
    if (!engaged_) {
      ringN_ = 0;
      lastMoveAt_ = now;
      prevOut_ = out_;
      fbRef_[Base] = fbRef_[Elbow] = NAN;
      return;
    }
    if (norm(out_ - prevOut_) > 0.02f) lastMoveAt_ = now;
    prevOut_ = out_;
    for (int j = 0; j < 2; ++j) {
      const float raw = in_.fbMv[j];
      if (!isNum(raw) || raw < 40.0f) continue;
      if (!isNum(fbRef_[j]) || std::fabs(raw - fbRef_[j]) > 4.0f) {
        fbRef_[j] = raw;
        fbMovedAt_ = now;
      }
    }
  }

  uint32_t stillFrom() const {
    uint32_t t = lastMoveAt_ + static_cast<uint32_t>(P.servoLagMs) + static_cast<uint32_t>(SettleMarginMs);
    // Only for half a second after the command stopped, so that a noisy
    // feedback reading can never keep the arm waiting for ever.
    const int32_t after = msSince(fbMovedAt_, lastMoveAt_);
    if (after > 0 && after < 500 && msSince(fbMovedAt_ + 40u, t) > 0) t = fbMovedAt_ + 40u;
    return t;
  }

  // Was this frame exposed entirely with the arm at rest?
  bool frameAtRest(uint32_t tEnd) const { return atRest() && msSince(tEnd - FrameSpanMs, stillFrom()) >= 0; }

  // ---- where the iron is and how it is moving. Only frames taken at rest at
  // one pose are compared with each other: then nothing about the arm (timing,
  // image scale, joint play) can pass for motion of the iron.
  void resetEstimate() {
    seenN_ = 0;
    haveCarry_ = false;
  }

  void noteTarget(uint32_t tEnd, V2 centred, const Mat2& J) {
    const uint32_t t = tEnd - static_cast<uint32_t>(P.frameLagMs);
    if (seenN_ > 0) {
      const Seen& last = seen_[seenN_ - 1];
      const bool stale = msSince(t, last.t) > 600;
      if (norm(out_ - seenPose_) > 1.0f) {
        // The arm has made a move since. Start afresh at the new pose, but
        // keep the iron's speed: it was measured at rest, the best time to.
        const Iron before = iron(J);
        if (seenN_ >= 3) {
          haveCarry_ = !stale && before.travelling;
          carryV_ = before.v;
          carryCovered_ = before.covered;
          carryAt_ = last.t;
        }
        seenN_ = 0;
      } else if (stale || norm(mul(J, centred - last.m)) > JumpPx) {
        resetEstimate();  // frames missing, or the iron was put down somewhere else
      }
    }
    if (seenN_ == TrackFrames) {
      for (int i = 1; i < TrackFrames; ++i) seen_[i - 1] = seen_[i];
      --seenN_;
    }
    seen_[seenN_].t = t;
    seen_[seenN_].m = centred;
    ++seenN_;
    seenPose_ = out_;
  }

  // What the frames at rest say about the iron. A hand holding it is never
  // quite still, so "travelling" needs it to have covered real ground along a
  // straight line, well clear of the scatter of the frames about that line;
  // tremor alone must not be read as going somewhere.
  struct Iron {
    V2 x;             // joint pulses that would centre it, at the latest frame
    V2 v;             // how fast that is changing, us/s (zero unless travelling)
    bool travelling;  // it is going somewhere, and v says where
    bool steady;      // it is standing still
    float covered;    // pixels it has been seen to travel in a straight line
  };
  Iron iron(const Mat2& J) const {
    Iron out;
    const Seen& last = seen_[seenN_ - 1];
    out.x = last.m;
    out.v = v2(0.0f, 0.0f);
    out.travelling = out.steady = false;
    out.covered = 0.0f;
    // Longest recent run of frames first: a slow iron needs the long look, and
    // one that has just set off shows in the last few frames only.
    for (int n = seenN_; n >= 3; --n) {
      V2 x, v;
      float covered = 0.0f, scatter = 0.0f, speedPx = 0.0f;
      if (!fitLine(J, n, &x, &v, &covered, &scatter, &speedPx)) break;
      if (speedPx >= StillPxPerS && covered >= TravelPx && covered >= 3.0f * scatter) {
        out.travelling = true;
        out.v = v;
        out.x = x;
        out.covered = covered;
        return out;
      }
      if (n == seenN_ && covered <= 0.5f && scatter <= 0.4f) {
        out.steady = true;
        V2 mean = v2(0.0f, 0.0f);
        for (int i = 0; i < seenN_; ++i) mean = mean + seen_[i].m;
        out.x = mean * (1.0f / static_cast<float>(seenN_));
        return out;
      }
    }
    if (seenN_ < 3 && haveCarry_ && msSince(last.t, carryAt_) < 1200) {
      out.travelling = true;
      out.v = carryV_;
      out.covered = carryCovered_;
    }
    return out;
  }

  // Straight line through the latest n frames at this pose: where it puts the
  // iron now, its speed, the pixels covered and the scatter about the line.
  bool fitLine(const Mat2& J, int n, V2* x, V2* v, float* covered, float* scatter, float* speedPx) const {
    const Seen* f = seen_ + (seenN_ - n);
    const Seen& last = f[n - 1];
    float meanT = 0.0f;
    V2 meanM = v2(0.0f, 0.0f);
    for (int i = 0; i < n; ++i) {
      meanT += static_cast<float>(msSince(f[i].t, last.t)) * 0.001f;
      meanM = meanM + f[i].m;
    }
    meanT /= static_cast<float>(n);
    meanM = meanM * (1.0f / static_cast<float>(n));
    float spread = 0.0f;
    V2 slope = v2(0.0f, 0.0f);
    for (int i = 0; i < n; ++i) {
      const float dt = static_cast<float>(msSince(f[i].t, last.t)) * 0.001f - meanT;
      spread += dt * dt;
      slope = slope + (f[i].m - meanM) * dt;
    }
    if (spread < 0.01f) return false;
    slope = slope * (1.0f / spread);
    float sum = 0.0f;
    for (int i = 0; i < n; ++i) {
      const float dt = static_cast<float>(msSince(f[i].t, last.t)) * 0.001f - meanT;
      const V2 miss = mul(J, f[i].m - meanM - slope * dt);
      sum += dot(miss, miss);
    }
    *scatter = std::sqrt(sum / static_cast<float>(n));
    *speedPx = norm(mul(J, slope));
    *covered = *speedPx * static_cast<float>(msSince(last.t, f[0].t)) * 0.001f;
    *v = slope;
    *x = meanM - slope * meanT;
    return true;
  }

  float flightTime(float dist) const {
    const float accel = maxf(P.accel, 50.0f), top = maxf(P.speed, 20.0f);
    return dist < top * top / accel ? 2.0f * std::sqrt(dist / accel) : dist / top + top / accel;
  }

  // Plans one move from what the frames at rest have shown. For an iron that
  // is travelling, the move goes to where the iron will be when the arm gets
  // there, plus a little further: the camera lands ahead of it, and the iron
  // then crosses the whole rest zone before another move is needed. That is
  // what turns a string of small catch-up steps into fewer, longer moves.
  void beginMove(const Mat2& J, float radius, bool corrective) {
    const Iron now = iron(J);
    const V2 x = now.x, v = now.v;
    const float speedPx = norm(mul(J, v));
    V2 end = x;
    bool led = false;
    float leadPx = 0.0f;
    if (now.travelling && speedPx > 0.01f) {
      const float age = clampf(static_cast<float>(msSince(now_, seen_[seenN_ - 1].t)) * 0.001f, 0.0f, 0.5f);
      const float landing = (P.servoLagMs + 5.0f * static_cast<float>(smoothTicks_)) * 0.001f;
      // A hand swaying on the spot also has a speed. So the iron is never
      // assumed to go further than it has already been seen to go.
      const float reach = now.covered / speedPx;
      for (int pass = 0; pass < 2; ++pass) {
        const float t = minf(minf(age + flightTime(norm(end - cmd_)) + landing, MaxPredictSec), reach);
        leadPx = clampf(now.covered - speedPx * t, 0.0f, minf(LeadFrac * P.zoneOut, speedPx * LeadSec));
        end = x + v * (t + leadPx / speedPx);
      }
      led = true;
    }
    bool hit = false;
    end = clampSoft(end, &hit);
    limited_ = hit;
    if (norm(end - cmd_) < MinMoveUs) {  // nothing worth a move, or already against a limit
      spot_ = SpotCentred;
      outCount_ = 0;
      return;
    }
    if (!corrective) sacStartErr_ = radius;
    sacLastErr_ = radius;
    sacFrom_ = cmd_;
    sacSeen_ = x;
    sacLed_ = led;
    sacLeadPx_ = leadPx;
    // Usable for refining the image scale: the iron was standing still, or
    // has only just been put down (then the frames on landing must agree).
    sacStill_ = !led && !hit && (now.steady || seenN_ < 3);
    goal_ = end;
    spot_ = SpotMoving;
    landN_ = 0;
    if (moves_ < 1000000) ++moves_;
  }

  // The arm has landed and been seen at rest (twice, unless plainly well off).
  void landed(const Mat2& J, V2 centred, float radius, bool twice) {
    const V2 travelled = cmd_ - sacFrom_;
    // The two frames since landing roughly agree: the iron is not on the move.
    const bool agree = twice && norm(mul(J, seen_[seenN_ - 1].m - seen_[seenN_ - 2].m)) <= 1.0f;
    const bool measure = learning_ && P.probeCount == 0 && sacStill_ && agree && norm(travelled) >= TrimMinUs;
    const float gain = measure ? dot(centred - sacSeen_, travelled) / dot(travelled, travelled) : 0.0f;

    // Went the wrong way with an iron that was standing still: the mounting is in doubt.
    if (P.probeCount == 0 && !sacLed_ && radius > sacStartErr_ + RunawayPx) {
      strike();
      if (checkNeeded()) return;
    }
    const float rest = sacLed_ ? clampf(P.zoneIn + sacLeadPx_, P.zoneIn, P.zoneOut - 0.4f) : P.zoneIn;
    if (radius <= rest || (sacCount_ >= 2 && radius <= P.zoneOut)) {
      spot_ = SpotCentred;
      outCount_ = sacCount_ = 0;
      strikes_ = 0;
    } else {
      ++sacCount_;
      beginMove(J, radius, true);
    }
    if (measure) learnScale(gain);
  }

  // The self-check measures the image scale from hops of a degree or two,
  // where joint play eats a good part of the travel. A full move between two
  // rests is a much better ruler: if the scale were right, the estimate of
  // where the iron is would not change at all as the arm moved towards it.
  void learnScale(float gain) {
    if (!isNum(gain) || std::fabs(gain) > 0.7f) return;  // the iron moved meanwhile
    if (trimN_ == 5) {
      for (int i = 1; i < 5; ++i) trims_[i - 1] = trims_[i];
      --trimN_;
    }
    trims_[trimN_++] = gain;
    if (trimN_ < 3) return;
    float sorted[5];
    for (int i = 0; i < trimN_; ++i) sorted[i] = trims_[i];
    std::sort(sorted, sorted + trimN_);
    const float typical = sorted[trimN_ / 2];
    // An iron that drifted on during the move looks like a scale that is too
    // large, and acting on that makes moves overshoot: ask for more before
    // going that way.
    if (typical < 0.12f && typical > -0.07f) return;
    orient_.scale = clampf(orient_.scale * clampf(1.0f - 0.7f * typical, 0.75f, 1.3f), CheckScaleMin, CheckScaleMax);
    trimN_ = 0;
    // Saved to flash only when it has moved appreciably.
    if (std::fabs(orient_.scale / savedScale_ - 1.0f) > 0.1f) orientChanged();
    else refreshEffective();
    seenN_ = 0;  // earlier frames were converted with the old scale
  }

  // ---- self-check: hop one joint, see where the spot went, repeat.
  uint32_t settleTime() const { return ProbeSettleMs + static_cast<uint32_t>(P.servoLagMs) + 10u * static_cast<uint32_t>(smoothTicks_); }

  void beginReading(uint32_t now, Check next, uint32_t extraMs) {
    settleAt_ = now + settleTime() + extraMs;
    steadyCount_ = missCount_ = 0;
    check_ = next;
  }

  void checkTick(uint32_t now) {
    if (!cameraFresh_) {  // no frames: stand still and start over when they return
      if (check_ != CheckWait) { goal_ = stopPoint(); resetCheck(); }
      spot_ = SpotWaiting;
      return;
    }
    switch (check_) {
      case CheckWait:
        spot_ = SpotWaiting;
        if (atRest()) {
          // After a start-up test the arm has already been seen to settle.
          beginReading(now, CheckBefore, checkFresh_ && !testPassed_ ? CheckStartMs : 0u);
          if (checkFresh_) say("Self-check: finding out which way the camera and servos face. Hold the hot iron still in view");
          checkFresh_ = false;
        }
        break;
      case CheckBefore:
        spot_ = lastBlob_.valid ? SpotMoving : SpotWaiting;
        break;
      case CheckHop:
        // The eased landing spends a second on the last microsecond or two.
        // The settle time that follows covers it, so do not wait for it here.
        if (norm(goal_ - cmd_) < 2.0f && norm(vel_) < 12.0f) beginReading(now, CheckAfter, 0u);
        break;
      case CheckAfter:
        // The hop took the spot out of the picture (or the iron was taken
        // away): go back to where it was last seen and hop the other way.
        if (missCount_ >= CheckLostFrames) {
          hopFlip_[hopJoint_] = !hopFlip_[hopJoint_];
          hopPx_[hopJoint_] = maxf(CheckHopMinPx, 0.6f * hopPx_[hopJoint_]);
          goal_ = hopFrom_;
          check_ = CheckReturn;
        }
        break;
      case CheckReturn:
        if (arrived()) check_ = CheckWait;
        break;
    }
  }

  void checkFrame(uint32_t tEnd, const Blob& blob) {
    if (check_ != CheckBefore && check_ != CheckAfter) return;
    if (msSince(tEnd - FrameSpanMs, settleAt_) < 0) return;  // exposed while the arm was still moving
    if (!blob.valid) {
      steadyCount_ = 0;
      if (missCount_ < 1000) ++missCount_;
      return;
    }
    missCount_ = 0;
    const V2 p = v2(blob.u, blob.v);
    if (steadyCount_ > 0 && norm(p - steadyFirst_) > CheckSteadyPx) steadyCount_ = 0;
    if (steadyCount_ == 0) { steadyFirst_ = p; steadySum_ = v2(0.0f, 0.0f); }
    steadySum_ = steadySum_ + p;
    if (++steadyCount_ < CheckFrames) return;
    const V2 reading = steadySum_ * (1.0f / static_cast<float>(CheckFrames));
    steadyCount_ = 0;
    if (check_ == CheckBefore) {
      before_ = reading;
      startHop();
    } else {
      finishHop(reading);
    }
  }

  bool hopFits(int joint, V2 pose, float deltaUs) const {
    const float target = axis(pose, joint) + deltaUs;
    return target >= lowLimit(joint) && target <= highLimit(joint);
  }

  void startHop() {
    const V2 pose = cmd_;  // at rest
    const Mat2 reference = modelJacobian(model_, pose.y);
    Mat2 inUse;
    jacobianFor(pose.y, &inUse);
    const V2 error = before_ - v2(P.aimU, P.aimV);
    // The spot may go any way at all if the guess is wrong: size the hop so it
    // stays in the picture regardless.
    const float margin = minf(minf(before_.x, ImgW - 1.0f - before_.x), minf(before_.y, ImgH - 1.0f - before_.y));
    for (int attempt = 0; attempt < 2; ++attempt) {
      const int j = (nextJoint_ + attempt) & 1;
      const float perUs = norm(column(reference, j));
      if (!(perUs > 1.0e-4f)) continue;
      const float wantPx = clampf(margin - CheckEdgePx, CheckHopMinPx, hopPx_[j]);
      const float size = clampf(wantPx / perUs, CheckHopMinUs, CheckHopMaxUs);
      // Prefer the way the present guess says brings the spot nearer the aim
      // point; when it makes little difference, the way with more room.
      const V2 col = column(inUse, j);
      const float along = dot(col, error);
      float sign = along > 0.0f ? -1.0f : 1.0f;
      if (std::fabs(along) < 0.2f * norm(col) * norm(error) || norm(error) < 1.0f)
        sign = highLimit(j) - axis(pose, j) >= axis(pose, j) - lowLimit(j) ? 1.0f : -1.0f;
      if (hopFlip_[j]) sign = -sign;
      if (!hopFits(j, pose, sign * size)) {
        sign = -sign;
        if (!hopFits(j, pose, sign * size)) continue;
      }
      hopJoint_ = j;
      hopUs_ = sign * size;
      hopFrom_ = pose;
      goal_ = withAxis(pose, j, axis(pose, j) + hopUs_);
      check_ = CheckHop;
      return;
    }
    check_ = CheckWait;  // no room on either joint: cannot happen with sane limits
  }

  void finishHop(V2 after) {
    const int j = hopJoint_;
    const V2 dz = after - before_;
    const float moved = axis(cmd_, j) - axis(hopFrom_, j);
    const Mat2 reference = modelJacobian(model_, 0.5f * (hopFrom_.y + cmd_.y));
    const V2 predicted = column(reference, j) * moved;
    const float seen = norm(dz), expected = norm(predicted);
    ++hops_;
    nextJoint_ = j ^ 1;
    hopFlip_[j] = false;
    before_ = after;  // the arm is at rest here: the next hop starts from this reading

    // Aim the next hop of this joint at a shift that is easy to measure.
    hopPx_[j] = clampf(hopPx_[j] * clampf(CheckHopPx / maxf(seen, 0.3f), 0.6f, 1.7f), CheckHopMinPx, CheckHopMaxPx);
    if (seen < CheckSeenPx || expected < 0.2f) {
      if (++weak_[j] >= 3) {
        weak_[j] = 0;
        say("Self-check: the %s moved %d us and the hot spot stayed put. Is servo %d (J%d) turning its link, and is the iron still?",
            j == Base ? "base" : "elbow", static_cast<int>(std::fabs(moved) + 0.5f), j == Base ? 2 : 1, j == Base ? 9 : 8);
      }
      startHop();
      return;
    }
    weak_[j] = 0;

    if (sampleCount_ == CheckSamples) {
      for (int i = 1; i < CheckSamples; ++i) samples_[i - 1] = samples_[i];
      --sampleCount_;
    }
    HopSample s;
    s.dz = dz;
    s.base = j == Base ? predicted : v2(0.0f, 0.0f);
    s.elbow = j == Elbow ? predicted : v2(0.0f, 0.0f);
    samples_[sampleCount_++] = s;

    if (judge()) {
      resetCheck();
      resetTracking();
      describe("Self-check passed");
      return;
    }
    startHop();
  }

  // Score all 16 mountings against the recent hops. Adopts the best one, and
  // returns true once it is beyond doubt.
  bool judge() {
    float best = 1.0e9f, rival = 1.0e9f, bestScale = 1.0f, bestWorst = 0.0f;
    int bestD = orient_.d, bestR = orient_.r;
    for (int r = 1; r >= -1; r -= 2) {
      for (int d = 0; d < 8; ++d) {
        const Mat2 turn = dihedral(d);
        V2 predicted[CheckSamples];
        float num = 0.0f, den = 0.0f;
        for (int i = 0; i < sampleCount_; ++i) {
          predicted[i] = mul(turn, samples_[i].base + samples_[i].elbow * static_cast<float>(r));
          num += dot(samples_[i].dz, predicted[i]);
          den += dot(predicted[i], predicted[i]);
        }
        const float scale = den > 0.0f ? clampf(num / den, CheckScaleMin, CheckScaleMax) : 1.0f;
        float score = 0.0f, worst = 0.0f;
        for (int i = 0; i < sampleCount_; ++i) {
          // Joint play and servo deadband swallow a varying part of a small
          // hop, so each hop may differ in size from the common scale. Its
          // direction is what tells the mountings apart.
          const float own = dot(predicted[i], predicted[i]) > 0.0f
                                ? clampf(dot(samples_[i].dz, predicted[i]) / dot(predicted[i], predicted[i]), 0.55f * scale, 1.7f * scale)
                                : scale;
          const float size = norm(samples_[i].dz);
          const float miss = norm(samples_[i].dz - predicted[i] * own) / size;
          score += miss * miss;
          if (miss > worst) worst = miss;
        }
        score /= static_cast<float>(sampleCount_);
        // When the hops so far cannot tell two mountings apart, keep the one in use.
        const float ranked = score + ((d == orient_.d && r == orient_.r) ? 0.0f : 0.01f);
        if (ranked < best) {
          rival = best;
          best = ranked; bestD = d; bestR = r; bestScale = scale; bestWorst = worst;
        } else if (ranked < rival) {
          rival = ranked;
        }
      }
    }
    lastFit_ = best;
    lastRival_ = rival;
    if (best > 0.35f) return false;  // nothing explains these hops: the iron was probably moving

    bool haveBase = false, haveElbow = false;
    for (int i = 0; i < sampleCount_; ++i) {
      if (norm(samples_[i].base) > 0.0f) haveBase = true;
      if (norm(samples_[i].elbow) > 0.0f) haveElbow = true;
    }
    const bool sure = sampleCount_ >= 3 && haveBase && haveElbow && best <= CheckFitGood && bestWorst <= 0.5f &&
                      rival >= maxf(CheckFitRival, 3.0f * best);
    if (bestD != orient_.d || bestR != orient_.r || sure) {
      orient_.d = bestD;
      orient_.r = bestR;
      if (sure) {
        orient_.scale = bestScale;
        orient_.confirmed = 1;
        strikes_ = 0;
      }
      orientChanged();
    }
    return sure;
  }

  // ---- start-up test. Without calibrated feedback the first pulse goes to the
  // park pose, wherever the arm really is. If the arm cannot get there (the
  // sketch's idea of the travel is wrong, or something is in the way) the servo
  // sits stalled against the obstruction, and a stalled servo cooks in a minute
  // or two. Nothing shows it while the command stands still. So right after
  // START both joints are driven a few degrees: a joint whose feedback voltage
  // does not answer trips the follow check, which here cuts servo power.
  void runStartTest(uint32_t now) {
    if (!engaged_) { test_ = TestIdle; testPassed_ = false; return; }
    if (test_ == TestIdle) {
      test_ = (haveModel_ && needFeedback_ && !synced_ && mode_ == ModeTrack) ? TestSettle : TestDone;
      testSince_ = now;
      testTiming_ = false;
      return;
    }
    if (test_ == TestDone) return;
    if (mode_ != ModeTrack) { test_ = TestDone; return; }  // paused, or taken over from the page
    if (test_ == TestSettle) {
      if (followWait_) { testSince_ = now; return; }       // still swinging to the park pose
      if (msSince(now, testSince_) < 200) return;
      V2 target = cmd_;
      for (int j = 0; j < 2; ++j) {
        const float here = axis(cmd_, j);
        const float way = highLimit(j) - here >= here - lowLimit(j) ? 1.0f : -1.0f;
        target = withAxis(target, j, clampf(here + way * StartTestUs, lowLimit(j), highLimit(j)));
      }
      goal_ = target;
      spot_ = SpotWaiting;
      test_ = TestMove;
      return;
    }
    // TestMove: there, plus a moment at rest for the follow check to look.
    if (norm(goal_ - cmd_) >= 2.0f || norm(vel_) >= 12.0f) { testTiming_ = false; return; }
    if (!testTiming_) { testTiming_ = true; testSince_ = now; return; }
    if (msSince(now, testSince_) < 400) return;
    test_ = TestDone;
    testPassed_ = true;
    resetCheck();
    resetTracking();
  }

  // ---- START held down for a few seconds while armed: check the mounting again.
  void watchStartButton(uint32_t now, bool pressed) {
    if (pressed && !prevPressed_) {
      pressCounts_ = gate_ == GateArmed && mode_ != ModeSync;  // not the press that armed the board
      pressUsed_ = false;
      pressSince_ = now;
    }
    prevPressed_ = pressed;
    if (!pressed || !pressCounts_ || pressUsed_ || gate_ != GateArmed) return;
    if (msSince(now, pressSince_) < LongPressMs) return;
    pressUsed_ = true;
    if (!haveModel_ || !selfCheck_) return;
    recheck();
    if (mode_ == ModeHold || mode_ == ModeRelaxed) track();
  }

  // Without calibrated feedback the first pulse after START goes to the park
  // pose. Keeping that at wherever the arm last came to rest means the next
  // START does not jump, as long as nobody moved the arm by hand in between.
  void rememberRestPose(uint32_t now) {
    const bool resting = haveModel_ && engaged_ && (mode_ == ModeTrack || mode_ == ModeHold) && atRest() && !checking();
    if (!resting) { restTiming_ = false; return; }
    if (!restTiming_) { restTiming_ = true; restSince_ = now; return; }
    if (msSince(now, restSince_) < 3000 || (lastParkAt_ != 0 && msSince(now, lastParkAt_) < 10000)) return;
    const V2 here = v2(std::floor(cmd_.x + 0.5f), std::floor(cmd_.y + 0.5f));
    if (std::fabs(here.x - P.parkUs[Base]) < 12.0f && std::fabs(here.y - P.parkUs[Elbow]) < 12.0f) return;
    bool outside = false;
    clampSoft(here, &outside);
    if (outside) return;
    P.parkUs[Base] = here.x;
    P.parkUs[Elbow] = here.y;
    lastParkAt_ = now;
    markDirty();
  }

  ArmModel model_, effective_;
  bool haveModel_, selfCheck_, needFeedback_;
  Orientation orient_;
  uint32_t orientVersion_;
  float sessMin_[2], sessMax_[2];
  bool fenced_[2];
  uint32_t fenceAt_[2];
  int stuckCount_;
  bool wasArmed_, noFeedback_;
  // self-check
  Check check_;
  bool checkFresh_;
  uint32_t settleAt_;
  int steadyCount_, missCount_;
  V2 steadyFirst_, steadySum_, before_, hopFrom_;
  int hopJoint_, nextJoint_, hops_;
  float hopUs_, hopPx_[2];
  bool hopFlip_[2];
  int weak_[2];
  HopSample samples_[CheckSamples];
  int sampleCount_;
  float lastFit_, lastRival_;
  int strikes_;
  PretunedConfig config_;
  uint32_t extrasVersion_;
  float savedScale_;
  // smoothed output, and when the arm last moved
  V2 ring_[MaxSmoothTicks];
  int ringN_, ringAt_;
  V2 ringLast_, prevOut_;
  uint32_t lastMoveAt_, fbMovedAt_;
  float fbRef_[2];
  // where the iron is and how it is moving, from frames taken at rest
  struct Seen {
    uint32_t t;  // when the frame was exposed
    V2 m;        // joint pulses that would centre the spot
  };
  Seen seen_[TrackFrames];
  int seenN_;
  V2 seenPose_, carryV_;
  float carryCovered_;
  uint32_t carryAt_;
  bool haveCarry_;
  // the move in hand
  float sacStartErr_, sacLastErr_, sacLeadPx_;
  V2 sacFrom_, sacSeen_, landSum_;
  bool sacLed_, sacStill_;
  int sacCount_, moves_, landN_;
  float trims_[5];
  int trimN_;
  bool learning_;
  int smoothTicks_;
  // START long press, remembered rest pose
  bool prevPressed_, pressCounts_, pressUsed_;
  uint32_t pressSince_;
  bool restTiming_;
  uint32_t restSince_, lastParkAt_;
  // start-up test
  enum StartTest { TestIdle, TestSettle, TestMove, TestDone };
  StartTest test_;
  uint32_t testSince_;
  bool testTiming_, testPassed_;
};

}  // namespace armtracker

#endif  // ARM_TRACKER_PRETUNED_CORE_H
