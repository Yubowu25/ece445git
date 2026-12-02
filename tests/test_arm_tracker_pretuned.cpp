// Runs the pre-tuned arm tracker (arm_tracker_pretuned.ino's own constants and
// the controller in arm_tracker/pretuned_core.h) against the simulated arm.
// The point of the pre-tuned build is that nobody calibrates anything, so the
// simulated arm is deliberately bolted together in every way the real one
// might be and the controller has to cope from a bare START press.
#define ARM_TRACKER_HOST_TEST
#include "../arm_tracker_pretuned/arm_tracker_pretuned.ino"
#include "../arm_tracker/pretuned_sketch.h"

#include <cstdio>
#include <cstdlib>
#include <string>

#include "arm_sim.h"

typedef SimT<PretunedController> PSim;

static int failures = 0, checks = 0;
static bool verbose = false;
static void check(bool ok, const std::string& name) {
  ++checks;
  if (!ok) { ++failures; std::fprintf(stderr, "FAIL: %s\n", name.c_str()); }
}

static float relativeError(const Mat2& got, const Mat2& want) {
  const float da = got.a - want.a, db = got.b - want.b, dc = got.c - want.c, dd = got.d - want.d;
  const float size = std::sqrt(want.a * want.a + want.b * want.b + want.c * want.c + want.d * want.d);
  return std::sqrt(da * da + db * db + dc * dc + dd * dd) / size;
}

// A simulated arm built exactly the way the sketch's constants say.
static PlantConfig assumedPlant() {
  const PretunedConfig c = sketchPretunedConfig();
  PlantConfig p = defaultPlant();
  p.link1 = c.model.link1Mm;
  p.link2 = c.model.link2Mm;
  p.baseSign = c.model.baseDir;
  p.elbowSign = c.model.elbowDir;
  p.elbowBendDeg = c.model.elbowDir * (1500.0 - c.model.elbowStraightUs) * 180.0 / 2000.0;
  p.mmPerPx = c.model.mmPerPx;
  p.camYawDeg = c.model.camRotDeg;
  p.mirror = c.model.camMirror >= 0.5f;
  return p;
}

static void configure(PSim& s) { s.c.configure(sketchPretunedConfig(), sketchPretunedTuning()); }

// Where the arm stood once it was ready to track: test targets are placed around it.
static V2 home = v2(0.0f, 0.0f);

// START from cold, then wait for the arm to reach the park pose, pass its
// start-up test and stop swinging.
static void boot(PSim& s) {
  configure(s);
  s.pressStart();
  s.run(4500);
  home = s.c.command();
}

static bool runUntilChecked(PSim& s, int limitMs, int* tookMs) {
  for (int i = 0; i < limitMs; ++i) {
    s.stepMs();
    if (s.c.orientation().confirmed) { if (tookMs) *tookMs = i; return true; }
  }
  return false;
}

// Is the Jacobian the controller is using the arm's real one?
static float modelError(PSim& s) {
  Mat2 used;
  s.c.jacobianNow(s.c.command().y, &used);
  return relativeError(used, s.trueJacobian());
}

// Puts the iron exactly under where the camera is when the joints are at these
// pulses, so centring it is possible by construction. (With the elbow kept to
// one side of straight the reachable band is only about 16 cm deep; an iron
// outside it is, correctly, not centred.)
static void placeTargetUnderPose(PSim& s, double baseUs, double elbowUs) {
  double x = 0.0, y = 0.0, phi = 0.0;
  s.camera(baseUs, elbowUs, &x, &y, &phi);
  s.targetX = x;
  s.targetY = y;
  s.targetVisible = true;
}

// Four poses around where the arm stood after START, each within view of the
// next. The steps shrink or grow with the camera's scale so they cover the
// same pixels.
static void placeTargetAtCorner(PSim& s, int corner) {
  static const double corners[4][2] = {{25.0, 35.0}, {-25.0, 35.0}, {-25.0, -35.0}, {25.0, -35.0}};
  const PretunedConfig c = sketchPretunedConfig();
  double f = s.cfg.mmPerPx / c.model.mmPerPx;
  if (f < 0.4) f = 0.4;
  if (f > 1.6) f = 1.6;
  placeTargetUnderPose(s, home.x + f * corners[corner & 3][0], home.y + f * corners[corner & 3][1]);
}

// Starting with the iron centred at corner 0: round the other corners and back.
static bool centresEverywhere(PSim& s, double* worstRest, int* slowest) {
  bool all = true;
  *worstRest = 0.0;
  *slowest = 0;
  for (int k = 1; k <= 4; ++k) {
    int took = 0;
    placeTargetAtCorner(s, k);
    if (!s.runUntilCentred(10000, &took)) all = false;
    if (took > *slowest) *slowest = took;
    s.run(1500);
    if (s.truePixelError() > *worstRest) *worstRest = s.truePixelError();
  }
  return all;
}

// ------------------------------------------------------------ geometry maths
static void testModelMaths() {
  // The analytic Jacobian must be the simulated arm's real one, for every
  // camera orientation, servo sense and bend side, across the elbow's range.
  float worst = 0.0f;
  for (int cam = 0; cam < 8; ++cam) {
    for (int signs = 0; signs < 4; ++signs) {
      for (int side = 0; side < 2; ++side) {
        PretunedConfig c = sketchPretunedConfig();
        c.model.camRotDeg = 90.0f * (cam & 3);
        c.model.camMirror = (cam & 4) ? 1.0f : 0.0f;
        c.model.baseDir = (signs & 1) ? -1.0f : 1.0f;
        c.model.elbowDir = (signs & 2) ? -1.0f : 1.0f;
        PlantConfig p = assumedPlant();
        p.camYawDeg = c.model.camRotDeg; p.mirror = (cam & 4) != 0;
        p.baseSign = c.model.baseDir; p.elbowSign = c.model.elbowDir;
        p.elbowBendDeg = c.model.elbowDir * (1500.0 - c.model.elbowStraightUs) * 180.0 / 2000.0;
        PSim s(p);
        for (int k = 0; k < 4; ++k) {
          const double pulse = c.model.elbowStraightUs + (side ? -1.0 : 1.0) * (300.0 + 200.0 * k);
          s.pos[0] = s.link[0] = s.seen[0] = 1380.0 + 70.0 * k;
          s.pos[1] = s.link[1] = s.seen[1] = pulse;
          s.placeTargetAtPixel(15.5, 11.5);
          const float error = relativeError(modelJacobian(c.model, static_cast<float>(pulse)), s.trueJacobian());
          if (error > worst) worst = error;
        }
      }
    }
  }
  if (verbose) std::printf("  model vs simulated arm: worst Jacobian error %.4f\n", static_cast<double>(worst));
  check(worst < 0.02f, "geometry model matches the simulated arm for every mounting");

  // applyOrientation() must give constants whose Jacobian is the corrected one.
  const ArmModel base = sketchPretunedConfig().model;
  float worstIdentity = 0.0f;
  for (int r = 1; r >= -1; r -= 2) {
    for (int d = 0; d < 8; ++d) {
      Orientation o = defaultOrientation();
      o.d = d; o.r = r; o.scale = 1.7f;
      const ArmModel fixed = applyOrientation(base, o);
      for (float pulse = 600.0f; pulse < 2450.0f; pulse += 230.0f) {
        if (std::fabs(pulse - base.elbowStraightUs) < 100.0f) continue;
        Mat2 want = mul(dihedral(d), modelJacobian(base, pulse));
        want = mat2(want.a * o.scale, want.b * o.scale * r, want.c * o.scale, want.d * o.scale * r);
        const float error = relativeError(modelJacobian(fixed, pulse), want);
        if (error > worstIdentity) worstIdentity = error;
      }
    }
  }
  check(worstIdentity < 0.001f, "a corrected orientation maps back to plain sketch constants");
  for (int i = 0; i < 8; ++i) check(dihedralIndex(dihedral(i)) == i, "orientation index round trip");

  const PretunedConfig c = sketchPretunedConfig();
  check(c.minUs[Base] >= 520.0f && c.maxUs[Base] <= 2480.0f && c.maxUs[Base] - c.minUs[Base] > 1500.0f,
        "base sweeps most of its 180 degrees but stays off the servo's end stops");
  check(c.minUs[Elbow] >= 520.0f && c.maxUs[Elbow] <= 2480.0f, "elbow range stays off the servo's end stops");
  const float nearest = minf(std::fabs(c.minUs[Elbow] - c.model.elbowStraightUs), std::fabs(c.maxUs[Elbow] - c.model.elbowStraightUs));
  check((c.minUs[Elbow] - c.model.elbowStraightUs) * (c.maxUs[Elbow] - c.model.elbowStraightUs) > 0.0f && nearest >= 220.0f,
        "elbow range is on one side of straight and at least 20 degrees from it");
  check(c.parkUs[Elbow] > c.minUs[Elbow] && c.parkUs[Elbow] < c.maxUs[Elbow], "park pose is inside the elbow range");
  check(sketchPretunedHash() == sketchPretunedHash() && sketchPretunedHash() != 0u, "constants hash is stable");
}

// ------------------------------------------------- every way it could be built
static void testEveryMounting() {
  int index = 0, slowestCheck = 0, mostHops = 0;
  for (int cam = 0; cam < 8; ++cam) {
    for (int signs = 0; signs < 4; ++signs, ++index) {
      PlantConfig p = assumedPlant();
      p.camYawDeg = 90.0 * (cam & 3);
      p.mirror = (cam & 4) != 0;
      p.baseSign = (signs & 1) ? -1.0 : 1.0;
      p.elbowSign = (signs & 2) ? -1.0 : 1.0;
      p.seed = 4000u + static_cast<uint32_t>(index);
      PSim s(p);
      char name[96];
      std::snprintf(name, sizeof name, "camera %d%s base %+d elbow %+d", static_cast<int>(p.camYawDeg), p.mirror ? " mirrored" : "",
                    static_cast<int>(p.baseSign), static_cast<int>(p.elbowSign));
      const std::string tag = name;
      boot(s);
      check(s.c.mode() == ModeTrack && s.c.pwmOn(), tag + ": START alone begins tracking");
      check(!s.c.orientation().confirmed, tag + ": mounting is unchecked at first");
      const V2 parked = s.c.command();
      s.run(1500);
      check(norm(s.c.command() - parked) < 0.01f, tag + ": no hops with nothing in view");

      placeTargetAtCorner(s, 0);
      int took = 0;
      const bool checked = runUntilChecked(s, 25000, &took);
      check(checked, tag + ": self-check settles");
      if (!checked) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); continue; }
      if (took > slowestCheck) slowestCheck = took;
      if (s.c.hops() > mostHops) mostHops = s.c.hops();
      const float error = modelError(s);
      check(error < 0.3f, tag + ": checked mounting is the real one");
      check(s.runUntilCentred(10000, nullptr), tag + ": centres the spot it checked with");
      s.run(1000);

      s.maxStepUs = s.maxVelChange = 0.0;
      double worstRest = 0.0;
      int slowest = 0;
      const bool all = centresEverywhere(s, &worstRest, &slowest);
      if (verbose) std::printf("  %-34s checked in %5d ms, %d hops, model error %.2f, scale %.2f, slowest %5d ms, rest %.2f px\n",
                               name, took, s.c.hops(), static_cast<double>(error), static_cast<double>(s.c.orientation().scale), slowest, worstRest);
      check(all, tag + ": every offset is centred");
      check(worstRest < s.c.P.zoneOut, tag + ": spot rests inside the centre zone");
      check(s.c.mode() == ModeTrack && s.c.strikes() == 0, tag + ": no false alarms once checked");
      check(s.maxStepUs <= s.c.P.speed * 0.0105 + 0.02, tag + ": speed limit respected");
      check(s.maxVelChange <= s.c.P.accel * 0.0105 + 0.05, tag + ": acceleration limit respected");
    }
  }
  if (verbose) std::printf("  slowest self-check %d ms, most hops %d\n", slowestCheck, mostHops);
  check(slowestCheck < 12000, "self-check takes under 12 s with a still iron");
}

static void mount(PlantConfig& p, double yaw, bool mirror, double baseSign, double elbowSign) {
  p.camYawDeg = yaw; p.mirror = mirror; p.baseSign = baseSign; p.elbowSign = elbowSign;
}

// Do two Jacobians point the same way (1 = identical up to size)?
static float agreement(const Mat2& used, const Mat2& real) {
  return (used.a * real.a + used.b * real.b + used.c * real.c + used.d * real.d) /
         std::sqrt((used.a * used.a + used.b * used.b + used.c * used.c + used.d * used.d) *
                   (real.a * real.a + real.b * real.b + real.c * real.c + real.d * real.d));
}

// ------------------------------- numbers in the sketch that are only roughly right
static void testRoughNumbers() {
  struct Case {
    const char* name; double mmScale, straightShiftDeg, linkScale, deadband, backlash, wobbleHz, pixelNoise; int dropEvery, framePeriod;
  };
  const Case cases[] = {
    {"camera much lower than assumed", 0.45, 0.0, 1.0, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"camera lower than assumed", 0.7, 0.0, 1.0, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"camera higher than assumed", 1.6, 0.0, 1.0, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"camera much higher (or wide lens)", 2.4, 0.0, 1.0, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"arm straight 15deg later than assumed", 1.0, 15.0, 1.0, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"arm straight 15deg earlier than assumed", 1.0, -15.0, 1.0, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"arm straight 30deg earlier than assumed", 1.0, -30.0, 1.0, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"links 15% longer", 1.0, 0.0, 1.15, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"links 15% shorter", 1.0, 0.0, 0.85, 1.5, 0.0, 0.0, 0.25, 0, 125},
    {"sloppy joints", 1.0, 0.0, 1.0, 4.0, 6.0, 0.0, 0.25, 0, 125},
    {"springy arm 2 Hz", 1.0, 0.0, 1.0, 1.5, 0.0, 2.0, 0.25, 0, 125},
    {"springy and sloppy", 1.0, 0.0, 1.0, 3.0, 4.0, 2.0, 0.25, 0, 125},
    {"noisy camera", 1.0, 0.0, 1.0, 1.5, 0.0, 0.0, 0.8, 0, 125},
    {"one frame in four lost", 1.0, 0.0, 1.0, 1.5, 0.0, 0.0, 0.25, 4, 125},
    {"camera at 4 fps", 1.0, 0.0, 1.0, 1.5, 0.0, 0.0, 0.25, 0, 250},
    {"everything a bit off", 1.4, 12.0, 1.08, 3.0, 4.0, 2.0, 0.5, 0, 125},
  };
  // Each is tried on the arm as assumed and on two differently bolted ones.
  const double mounts[3][4] = {{-1.0, 0, 0, 0}, {270.0, 1.0, 1.0, 1.0}, {0.0, 0.0, -1.0, -1.0}};
  for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
    for (int m = 0; m < 3; ++m) {
      const Case& k = cases[i];
      PlantConfig p = assumedPlant();
      if (mounts[m][0] >= 0.0) mount(p, mounts[m][0], mounts[m][1] > 0.5, mounts[m][2], mounts[m][3]);
      p.mmPerPx *= k.mmScale;
      // "Later" = the real arm is still bent by this much at the pulse the sketch calls straight.
      p.elbowBendDeg += k.straightShiftDeg * (ELBOW_BEND_SIDE >= 0 ? 1.0 : -1.0) * p.elbowSign;
      p.link1 *= k.linkScale; p.link2 *= k.linkScale;
      p.deadbandUs = k.deadband; p.backlashUs = k.backlash; p.wobbleHz = k.wobbleHz; p.pixelNoise = k.pixelNoise;
      p.dropEvery = k.dropEvery; p.framePeriodMs = k.framePeriod;
      if (k.framePeriod > 125) p.exposureLagMs = 170;
      p.seed = 9000u + static_cast<uint32_t>(i * 3 + m);
      PSim s(p);
      const std::string tag = std::string(k.name) + (m == 0 ? "" : m == 1 ? " (camera 270 mirrored, elbow +1)" : " (camera 0, base -1)");
      boot(s);
      placeTargetAtCorner(s, 0);
      int took = 0;
      const bool checked = runUntilChecked(s, 40000, &took);
      check(checked, tag + ": self-check settles");
      if (!checked) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); continue; }
      // Same mounting as the real arm: its Jacobian points the same way even where the size is off.
      Mat2 used;
      s.c.jacobianNow(s.c.command().y, &used);
      const float agree = agreement(used, s.trueJacobian());
      check(agree > 0.85f, tag + ": checked mounting is the real one");
      check(s.runUntilCentred(12000, nullptr), tag + ": centres the spot it checked with");
      s.run(1000);
      double worstRest = 0.0;
      int slowest = 0;
      const bool all = centresEverywhere(s, &worstRest, &slowest);
      if (verbose) std::printf("  %-66s checked in %5d ms, %2d hops, agreement %.2f, scale %.2f, slowest %5d ms, rest %.2f px\n",
                               tag.c_str(), took, s.c.hops(), static_cast<double>(agree), static_cast<double>(s.c.orientation().scale), slowest, worstRest);
      check(all, tag + ": every offset is centred");
      check(worstRest < s.c.P.zoneOut, tag + ": spot rests inside the centre zone");
      const V2 parked = s.c.command();
      s.run(4000);
      check(norm(s.c.command() - parked) < 0.01f, tag + ": arm stays still once centred");
      check(s.c.mode() == ModeTrack && s.c.orientation().confirmed, tag + ": no false alarms");
    }
  }
}

// ------------------------------------------- an iron that is not held still
static void testMovingIronDuringCheck() {
  for (int m = 0; m < 6; ++m) {
    PlantConfig p = assumedPlant();
    if (m % 3 == 1) mount(p, 180.0, false, 1.0, 1.0);
    if (m % 3 == 2) mount(p, 0.0, true, -1.0, 1.0);
    p.seed = 600u + static_cast<uint32_t>(m);
    PSim s(p);
    const std::string tag = m < 3 ? "iron drifting during the self-check" : "hand-held iron during the self-check";
    boot(s);
    s.placeTargetAtPixel(s.c.P.aimU - 4.0, s.c.P.aimV + 2.0);
    bool wrong = false;
    const double homeX = s.targetX, homeY = s.targetY;
    Rng shake; shake.state = 77u + static_cast<uint32_t>(m);
    double wanderX = 0.0, wanderY = 0.0;
    for (int i = 0; i < 9000; ++i) {
      if (m < 3) {
        // Carried round in a slow circle for the first 9 s.
        s.targetVx = 7.0 * std::cos(0.0007 * i); s.targetVy = 7.0 * std::sin(0.0007 * i);
      } else {
        // A hand: a slow sway of a few millimetres plus tremor.
        if (i % 10 == 0) { wanderX += 0.25 * shake.gauss() - 0.02 * wanderX; wanderY += 0.25 * shake.gauss() - 0.02 * wanderY; }
        s.targetX = homeX + 2.5 * std::sin(0.004 * i) + wanderX;
        s.targetY = homeY + 2.0 * std::cos(0.0031 * i) + wanderY;
      }
      s.stepMs();
      if (s.c.orientation().confirmed && modelError(s) > 0.6f) wrong = true;
    }
    s.targetVx = s.targetVy = 0.0;
    if (m >= 3) { s.targetX = homeX; s.targetY = homeY; }
    check(!wrong, tag + ": never settles on a wrong mounting");
    int took = 0;
    const bool checked = s.c.orientation().confirmed || runUntilChecked(s, 30000, &took);
    check(checked, tag + ": settles once the iron is still");
    if (!checked) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); continue; }
    check(modelError(s) < 0.4f, tag + ": and on the right mounting");
    if (verbose) std::printf("  %-42s (%d) settled %s, %d hops, model error %.2f\n", tag.c_str(), m,
                             took ? "after the iron stopped" : "while it moved", s.c.hops(), static_cast<double>(modelError(s)));
    if (!s.targetVisible || s.truePixelError() > 14.0) s.placeTargetAtPixel(s.c.P.aimU + 3.0, s.c.P.aimV + 2.0);
    s.run(200);
    const bool centred = (s.c.spot() == SpotCentred && s.c.atRest()) || s.runUntilCentred(12000, nullptr);
    check(centred, tag + ": then centres");
  }
}

// --------------------------------------------- spot near the edge of the picture
static void testSpotNearEdge() {
  const double places[4][2] = {{13.0, 1.0}, {-13.5, -2.0}, {2.0, 9.5}, {-3.0, -9.5}};
  for (int k = 0; k < 4; ++k) {
    PlantConfig p = assumedPlant();
    mount(p, k % 2 ? 270.0 : 90.0, k >= 2, k % 2 ? -1.0 : 1.0, 1.0);
    p.seed = 300u + static_cast<uint32_t>(k);
    PSim s(p);
    boot(s);
    s.placeTargetAtPixel(s.c.P.aimU + places[k][0], s.c.P.aimV + places[k][1]);
    const bool checked = runUntilChecked(s, 40000, nullptr);
    check(checked, "spot at the image edge: self-check still settles");
    if (!checked) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); continue; }
    check(modelError(s) < 0.35f, "spot at the image edge: right mounting found");
    if (verbose) std::printf("  edge start %d: %d hops, model error %.2f\n", k, s.c.hops(), static_cast<double>(modelError(s)));
  }
}

// ---------------------------------------------------- remembered, forced, re-checked
static void testRememberedAndOverrides() {
  // First run learns the mounting ...
  PlantConfig p = assumedPlant();
  mount(p, 180.0, true, -1.0, -1.0);
  PSim first(p);
  boot(first);
  placeTargetAtCorner(first, 0);
  check(runUntilChecked(first, 25000, nullptr), "first run: self-check settles");
  const uint32_t versionAfter = first.c.orientationVersion();
  check(versionAfter > 1u, "a new mounting is flagged for saving");
  check(first.runUntilCentred(10000, nullptr), "first run: centres");
  first.run(5000);
  const Orientation learned = first.c.orientation();
  const Params saved = first.c.P;
  check(std::fabs(saved.parkUs[Base] - first.c.command().x) < 2.0f && std::fabs(saved.parkUs[Elbow] - first.c.command().y) < 2.0f,
        "the pose the arm rests at becomes the park pose");
  check(first.c.orientationVersion() == versionAfter, "nothing more to save while it just tracks");

  // ... a later power-up with those values in flash goes straight to tracking,
  // starting from where the arm was left.
  PSim later(p);
  configure(later);
  later.c.loadParams(saved);
  later.c.loadOrientation(learned);
  later.pos[0] = later.link[0] = later.seen[0] = first.pos[0];
  later.pos[1] = later.link[1] = later.seen[1] = first.pos[1];
  later.pressStart();
  later.run(700);
  check(later.c.mode() == ModeTrack && later.c.pwmOn() && !later.c.checking(), "later START: tracking at once, no self-check");
  check(later.engageJumpUs < 8.0, "later START: no jump, the arm is still where it was left");
  later.run(2000);
  placeTargetAtCorner(later, 1);
  int took = 0;
  check(later.runUntilCentred(8000, &took) && later.c.hops() == 0, "later START: centres with no hops");
  check(took < 5000, "later START: centring takes under 5 s");

  // Iron carried steadily across the bench.
  later.run(1500);
  {
    // Sideways across the bench (round the base), which the arm can follow a long way.
    const double reach = std::sqrt(later.targetX * later.targetX + later.targetY * later.targetY);
    later.targetVx = -16.0 * later.targetY / reach + 2.0 * later.targetX / reach;
    later.targetVy = 16.0 * later.targetX / reach + 2.0 * later.targetY / reach;
  }
  double worst = 0.0;
  for (int i = 0; i < 4000; ++i) { later.stepMs(); if (i > 1500 && later.truePixelError() > worst) worst = later.truePixelError(); }
  later.targetVx = later.targetVy = 0.0;
  check(worst < 6.0, "moving iron stays within 6 px while being followed");
  {
    const bool recentred = later.runUntilCentred(8000, nullptr);
    check(recentred, "re-centres after the iron stops");
    if (!recentred) std::fprintf(stderr, "  mode %s spot %d cmd %.0f/%.0f err %.2f: %s\n", modeName(later.c.mode()), static_cast<int>(later.c.spot()),
                                 static_cast<double>(later.c.command().x), static_cast<double>(later.c.command().y), later.truePixelError(), later.c.message());
  }
  check(later.c.orientation().confirmed && later.c.strikes() == 0, "following a moving iron raises no alarm");

  // Iron out of reach: the arm goes as far as it may and waits there, calmly.
  later.run(1000);
  {
    // Pretend the elbow's travel ends just short of where the iron now goes.
    const float here = later.c.command().y;
    later.c.P.minUs[Elbow] = here - 25.0f;
    later.c.P.maxUs[Elbow] = here + 25.0f;
    placeTargetUnderPose(later, later.c.command().x, here + 80.0);
  }
  later.run(9000);
  check(later.truePixelError() > later.c.P.zoneOut, "iron out of reach: (it really is out of reach)");
  check(later.c.mode() == ModeTrack && later.c.atRest() && later.c.orientation().confirmed, "iron out of reach: holds at the limit, still trusts its mounting");
  check(later.c.pulseUs(Elbow) <= later.c.P.maxUs[Elbow] + 0.5f && later.c.pulseUs(Elbow) >= later.c.P.minUs[Elbow] - 0.5f &&
        later.c.pulseUs(Base) <= later.c.P.maxUs[Base] + 0.5f && later.c.pulseUs(Base) >= later.c.P.minUs[Base] - 0.5f,
        "never commands outside the sketch's limits");
  later.c.P.minUs[Elbow] = saved.minUs[Elbow];
  later.c.P.maxUs[Elbow] = saved.maxUs[Elbow];

  // START held for 3 s while running asks for a fresh self-check.
  later.targetVisible = false;
  later.run(1500);
  later.startPressed = true; later.run(3200); later.startPressed = false; later.run(300);
  check(!later.c.orientation().confirmed && later.c.mode() == ModeTrack, "START held 3 s: mounting is checked again");
  later.run(2500);
  later.placeTargetAtPixel(later.c.P.aimU + 3.0, later.c.P.aimV - 3.0);
  check(runUntilChecked(later, 25000, nullptr) && modelError(later) < 0.3f, "re-check finds the same mounting");

  // The press that arms the board never counts as that long press.
  PSim held(p);
  configure(held);
  held.c.loadOrientation(learned);
  held.startPressed = false; held.run(200);
  held.startPressed = true; held.run(4500);
  held.startPressed = false; held.run(500);
  check(held.c.orientation().confirmed && held.c.mode() == ModeTrack, "holding START while arming does not trigger a re-check");

  // Page overrides walk the group and come back.
  const ArmModel before = later.c.effectiveModel();
  for (int op = 0; op < 4; ++op) {
    const int repeats = op == 0 ? 4 : 2;
    for (int k = 0; k < repeats; ++k) {
      check(later.c.adjustOrientation(op), "override accepted");
      if (k + 1 < repeats) {
        Mat2 a;
        later.c.jacobianNow(2000.0f, &a);
        check(relativeError(a, modelJacobian(before, 2000.0f)) > 0.5f, "an override changes the Jacobian");
      }
    }
    const ArmModel after = later.c.effectiveModel();
    check(relativeError(modelJacobian(after, 2000.0f), modelJacobian(before, 2000.0f)) < 0.001f, "repeating an override returns to the start");
  }
  check(later.c.orientation().confirmed == 1, "a mounting set by hand is trusted");

  char json[4096];
  const size_t n = later.c.statusJson(json, sizeof json);
  check(n > 0 && n < 1900 && std::string(json).find("\"pt\":{") != std::string::npos, "status JSON carries the pre-tuned block and fits the firmware buffer");
}

// A remembered mounting that is no longer true (camera turned round since).
static void testStaleMountingIsCaught() {
  PlantConfig p = assumedPlant();
  PSim s(p);
  configure(s);
  Orientation stale = defaultOrientation();
  stale.d = 2;  // camera believed to be the other way round
  stale.confirmed = 1;
  s.c.loadOrientation(stale);
  s.pressStart();
  s.run(4500);
  int presented = 0;
  while (s.c.orientation().confirmed && presented < 6) {
    s.placeTargetAtPixel(s.c.P.aimU + (presented % 2 ? -4.0 : 4.0), s.c.P.aimV + 2.5);
    ++presented;
    s.run(6000);
  }
  if (verbose) std::printf("  stale mounting dropped after the iron was shown %d times\n", presented);
  check(!s.c.orientation().confirmed, "a mounting that keeps driving the spot away is dropped");
  check(presented <= 4, "within a few tries");
  check(s.c.pulseUs(Base) >= s.c.P.minUs[Base] - 0.5f && s.c.pulseUs(Base) <= s.c.P.maxUs[Base] + 0.5f &&
        s.c.pulseUs(Elbow) >= s.c.P.minUs[Elbow] - 0.5f && s.c.pulseUs(Elbow) <= s.c.P.maxUs[Elbow] + 0.5f, "running away stays inside the limits");
  s.run(1500);
  s.placeTargetAtPixel(s.c.P.aimU + 3.5, s.c.P.aimV - 2.5);
  check(runUntilChecked(s, 25000, nullptr) && modelError(s) < 0.3f, "the self-check then finds the real mounting");
  check(s.runUntilCentred(10000, nullptr), "and tracking works again");

  // With the self-check switched off the sketch's values are simply used.
  PretunedConfig c = sketchPretunedConfig();
  c.selfCheck = 0.0f;
  PSim plain(assumedPlant());
  plain.c.configure(c, sketchPretunedTuning());
  plain.pressStart();
  plain.run(4500);
  plain.placeTargetAtPixel(plain.c.P.aimU + 5.0, plain.c.P.aimV - 3.0);
  check(plain.runUntilCentred(8000, nullptr) && plain.c.hops() == 0 && !plain.c.checking(), "self-check off: tracks on the sketch's values with no hops");
  check(!plain.c.recheck(), "self-check off: a re-check is refused");
}

// --------------------------------------------------------------- safety nets
static void testSafetyNets() {
  // The elbow cannot physically fold as far as the sketch assumes.
  PlantConfig p = assumedPlant();
  PSim s(p);
  boot(s);
  placeTargetAtCorner(s, 0);
  check(runUntilChecked(s, 25000, nullptr) && s.runUntilCentred(10000, nullptr), "stop test: tracking normally first");
  s.run(1000);
  const double side = ELBOW_BEND_SIDE >= 0 ? 1.0 : -1.0;
  const double restBase = s.pos[Base], restElbow = s.pos[Elbow];
  const double stop = restElbow + 45.0 * side;
  if (side > 0.0) s.stopHigh[Elbow] = stop; else s.stopLow[Elbow] = stop;
  // Iron placed where reaching it needs the elbow well past that stop.
  placeTargetUnderPose(s, restBase, restElbow + 105.0 * side);
  bool said = false;
  double worstPush = 0.0;
  int pushingMs = 0;
  for (int i = 0; i < 12000; ++i) {
    s.stepMs();
    if (std::string(s.c.message()).find("could not get past") != std::string::npos) said = true;
    const double push = std::fabs(s.c.pulseUs(Elbow) - s.pos[Elbow]);
    if (push > 12.0) ++pushingMs;
    if (push > worstPush) worstPush = push;
  }
  if (verbose) std::printf("  hidden stop at %.0f us: worst push %.0f us, pushing for %d ms in 12 s, session limit %.0f-%.0f, mode %s\n", stop, worstPush,
                           pushingMs, static_cast<double>(s.c.sessionMin(Elbow)), static_cast<double>(s.c.sessionMax(Elbow)), modeName(s.c.mode()));
  check(said, "a joint that meets a hidden stop is reported");
  check(s.c.mode() == ModeTrack && s.c.pwmOn(), "and tracking carries on rather than dropping to hold");
  check(std::fabs(s.c.pulseUs(Elbow) - s.pos[Elbow]) < 12.0, "the servo is not left pushing against the stop");
  check(pushingMs < 2500, "it only leaned on the stop briefly");
  const bool inside = side > 0.0 ? s.c.sessionMax(Elbow) < stop : s.c.sessionMin(Elbow) > stop;
  check(inside, "the travel is narrowed to inside the stop");
  placeTargetUnderPose(s, restBase, restElbow);  // iron back where it was
  check(s.runUntilCentred(12000, nullptr), "an iron back in reach is centred again");
  // A fresh START gives the full travel back (the obstacle may have been a hand).
  s.estop = false; s.run(100); s.estop = true;
  s.pressStart(); s.run(700);
  check(s.c.sessionMax(Elbow) >= HardMaxUs && s.c.sessionMin(Elbow) <= HardMinUs, "the next START restores the full travel");

  // The arm cannot physically reach the park pose the sketch assumes (travel
  // guessed wrong, or something in the way): the servo would sit stalled there.
  for (int j = 0; j < 2; ++j) {
    PSim jam(assumedPlant());
    configure(jam);
    const double park = jam.c.P.parkUs[j];
    jam.pos[j] = jam.link[j] = jam.seen[j] = park - 400.0;
    jam.stopHigh[j] = park - 150.0;
    jam.pressStart();
    int stalledMs = 0;
    for (int i = 0; i < 6000; ++i) { jam.stepMs(); if (jam.relay && jam.c.pwmOn()) ++stalledMs; }
    const std::string which = j == Base ? "base" : "elbow";
    if (verbose) std::printf("  %s jammed short of park: driven for %d ms, then: %s\n", which.c_str(), stalledMs, jam.c.message());
    check(jam.c.mode() == ModeFault && !jam.relay && !jam.c.pwmOn(), which + " jammed short of the park pose: servo power is cut");
    check(stalledMs < 3500, which + " jammed short of the park pose: within a few seconds");
    check(std::string(jam.c.message()).find(which + " servo did not move") != std::string::npos, which + " jammed: the message names the joint");
    // Freed, and START pressed again: carries on normally.
    jam.stopHigh[j] = 1.0e9;
    jam.pressStart();
    jam.run(4000);
    check(jam.c.mode() == ModeTrack && jam.c.pwmOn() && !jam.c.startTesting(), which + " freed: the next START runs normally");
  }
  // A healthy arm passes that test at every START without comment.
  {
    PSim ok(assumedPlant());
    configure(ok);
    ok.pressStart();
    ok.run(400);
    bool tested = false;
    for (int i = 0; i < 4000; ++i) { ok.stepMs(); if (ok.c.startTesting()) tested = true; }
    check(tested && !ok.c.startTesting() && ok.c.mode() == ModeTrack, "healthy arm: start-up test runs and passes");
    const PretunedConfig c = sketchPretunedConfig();
    check(std::fabs(ok.pos[Base] - c.parkUs[Base]) > 30.0 && std::fabs(ok.pos[Elbow] - c.parkUs[Elbow]) > 30.0,
          "start-up test really moves both joints");
  }

  // No feedback voltage: the servos are never driven.
  PlantConfig dead = assumedPlant();
  dead.fbSlope[Base] = dead.fbSlope[Elbow] = 0.0; dead.fbOffset[Base] = dead.fbOffset[Elbow] = 3.0;
  PSim d(dead);
  boot(d);
  d.placeTargetAtPixel(d.c.P.aimU + 4.0, d.c.P.aimV);
  d.run(3000);
  check(!d.c.pwmOn() && d.c.mode() == ModeRelaxed && d.c.feedbackMissing(), "no feedback voltage: servos are not driven");
  check(std::string(d.c.message()).find("No joint feedback") != std::string::npos, "and the page says why");
  check(!d.c.track(), "Track is refused without feedback");
  int flashes = 0; bool was = false;
  for (uint32_t t = 0; t < 4600; t += 10) { const bool on = d.c.ledOn(t); if (on && !was) ++flashes; was = on; }
  check(flashes == 7, "STATUS LED shows seven flashes for missing feedback");
  // ... unless the sketch says to go ahead anyway.
  PretunedConfig c = sketchPretunedConfig();
  c.requireFeedback = 0.0f;
  PSim brave(dead);
  brave.c.configure(c, sketchPretunedTuning());
  brave.pressStart(); brave.run(4500);
  check(brave.c.pwmOn() && brave.c.mode() == ModeTrack, "REQUIRE_FEEDBACK off: runs without feedback");

  // E-stop mid-check, then START: begins again cleanly.
  PSim e(assumedPlant());
  boot(e);
  e.placeTargetAtPixel(e.c.P.aimU + 4.0, e.c.P.aimV + 2.0);
  e.run(2600);
  check(e.c.checking(), "self-check under way");
  int edges = 0; bool prev = false;
  for (uint32_t t = 0; t < 1000; t += 10) { const bool on = e.c.ledOn(t); if (on != prev) ++edges; prev = on; }
  check(edges >= 8, "STATUS LED blinks fast during the self-check");
  e.estop = false; e.run(200);
  check(!e.c.pwmOn() && !e.relay, "E-stop during the self-check removes servo drive");
  e.estop = true; e.pressStart(); e.run(4500);
  check(runUntilChecked(e, 25000, nullptr) && modelError(e) < 0.3f, "self-check completes after an E-stop and a new START");
  char json[4096];
  const size_t n = e.c.statusJson(json, sizeof json);
  check(n > 0 && n < 1900, "status JSON fits the firmware buffer");
}

int main(int argc, char** argv) {
  verbose = argc > 1 && std::string(argv[1]) == "-v";
  testModelMaths();
  testEveryMounting();
  testRoughNumbers();
  testMovingIronDuringCheck();
  testSpotNearEdge();
  testRememberedAndOverrides();
  testStaleMountingIsCaught();
  testSafetyNets();
  std::printf("arm_tracker_pretuned: %d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
