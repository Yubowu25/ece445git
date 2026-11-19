// Runs the real arm_tracker controller against a simulated Board V4 arm:
// two 340 mm links, lagging servos with deadband and analog feedback, and a
// thermal camera on the forearm that delivers old frames. No hardware needed.
#include "../arm_tracker/tracker_core.h"

#include <cstdio>
#include <cstdlib>
#include <string>

using namespace armtracker;

static int failures = 0, checks = 0;
static bool verbose = false;
static void check(bool ok, const char* name) {
  ++checks;
  if (!ok) { ++failures; std::fprintf(stderr, "FAIL: %s\n", name); }
}
static void checkTagged(bool ok, const std::string& tag, const char* name) {
  check(ok, (tag + ": " + name).c_str());
}

static const double PiD = 3.14159265358979323846;

struct Rng {
  uint32_t state;
  double uniform() {  // (0, 1)
    state ^= state << 13; state ^= state >> 17; state ^= state << 5;
    return (static_cast<double>(state) + 1.0) / 4294967297.0;
  }
  double gauss() { return std::sqrt(-2.0 * std::log(uniform())) * std::cos(2.0 * PiD * uniform()); }
};

struct PlantConfig {
  double link1, link2;           // mm
  double baseSign, elbowSign;    // rotation sense per +us, seen from above
  double elbowBendDeg;           // elbow angle at 1500 us (0 = arm straight)
  double tauMs, rateUsPerS, deadbandUs;
  // A damaged servo: does nothing until its error exceeds stickStart, then
  // runs until the error falls to stickStop. Negative = healthy (use deadband).
  double stickStartUs[2], stickStopUs[2];
  double fbSlope[2], fbOffset[2], fbNoiseMv;
  double mmPerPx, camYawDeg;
  bool mirror;
  double pixelNoise;
  int framePeriodMs, exposureLagMs;
  double backlashUs;             // free play between servo shaft and link
  double wobbleHz, wobbleDamping; // the hood end rings after the joints accelerate (0 = rigid)
  int dropEvery;                 // every Nth camera frame is unusable (0 = none)
  uint32_t seed;
};

static PlantConfig defaultPlant() {
  PlantConfig p;
  p.link1 = p.link2 = 340.0;
  p.baseSign = 1.0;      // upright base servo
  p.elbowSign = -1.0;    // inverted elbow servo
  p.elbowBendDeg = 95.0;
  p.tauMs = 45.0;
  p.rateUsPerS = 900.0;
  p.deadbandUs = 1.5;
  p.stickStartUs[Base] = p.stickStartUs[Elbow] = -1.0;
  p.stickStopUs[Base] = p.stickStopUs[Elbow] = -1.0;
  p.fbSlope[Base] = 0.46; p.fbOffset[Base] = 120.0;
  p.fbSlope[Elbow] = 0.43; p.fbOffset[Elbow] = 95.0;
  p.fbNoiseMv = 1.2;
  p.mmPerPx = 4.4;
  p.camYawDeg = 90.0;
  p.mirror = true;
  p.pixelNoise = 0.25;   // deg C sensor noise per pixel
  p.framePeriodMs = 125;
  p.exposureLagMs = 85;
  p.backlashUs = 0.0;
  p.wobbleHz = 0.0;
  p.wobbleDamping = 0.1;
  p.dropEvery = 0;
  p.seed = 12345u;
  return p;
}

struct Sim {
  PlantConfig cfg;
  Controller c;
  Rng rng;
  uint32_t t;
  double pos[2], held[2];          // servo shaft (what the feedback pot measures), latched pulse
  double link[2], linkVel[2];      // link angle after joint play
  double flex[2], flexVel[2];      // extra deflection at the hood end
  double seen[2];                  // what the camera actually rides on: link + flex
  bool haveSignal, blocked[2];
  bool sliding[2];                 // servo currently in motion (for the stick-slip model)
  bool slipping[2];                // horn turns but the link does not (loose screw)
  double stopLow[2], stopHigh[2];  // mechanical end of travel for each joint
  bool estop, pg, startPressed, relay;
  double targetX, targetY, targetVx, targetVy;
  bool targetVisible;
  struct Past { double p0, p1, tx, ty; bool visible; };
  Past past[256];
  float frame[ImgN];
  DetectScratch scratch;
  // observations
  double maxStepUs, maxVelChange;
  V2 prevCmd, prevVel;
  bool prevEngaged;
  double engageJumpUs;   // |first pulse - actual joint position| at the last engage
  double rebound;
  int frames;

  explicit Sim(const PlantConfig& config) : cfg(config) {
    rng.state = config.seed;
    t = 1000;
    pos[0] = pos[1] = held[0] = held[1] = 1500.0;
    link[0] = link[1] = seen[0] = seen[1] = 1500.0;
    linkVel[0] = linkVel[1] = flex[0] = flex[1] = flexVel[0] = flexVel[1] = 0.0;
    haveSignal = false;
    blocked[0] = blocked[1] = false;
    sliding[0] = sliding[1] = false;
    slipping[0] = slipping[1] = false;
    stopLow[0] = stopLow[1] = -1.0e9;
    stopHigh[0] = stopHigh[1] = 1.0e9;
    estop = pg = true;
    startPressed = relay = false;
    targetX = targetY = targetVx = targetVy = 0.0;
    targetVisible = false;
    for (int i = 0; i < 256; ++i) { past[i].p0 = past[i].p1 = 1500.0; past[i].tx = past[i].ty = 0.0; past[i].visible = false; }
    maxStepUs = maxVelChange = 0.0;
    prevCmd = prevVel = v2(0.0f, 0.0f);
    prevEngaged = false;
    engageJumpUs = 0.0;
    rebound = 0.0;
    frames = 0;
  }

  void camera(double p0, double p1, double* x, double* y, double* phi) const {
    const double k = PiD / 2000.0;
    const double th1 = cfg.baseSign * k * (p0 - 1500.0);
    const double th2 = cfg.elbowBendDeg * PiD / 180.0 + cfg.elbowSign * k * (p1 - 1500.0);
    *x = cfg.link1 * std::cos(th1) + cfg.link2 * std::cos(th1 + th2);
    *y = cfg.link1 * std::sin(th1) + cfg.link2 * std::sin(th1 + th2);
    *phi = th1 + th2;
  }

  void pixelOf(double p0, double p1, double tx, double ty, double* u, double* v) const {
    double cx, cy, phi;
    camera(p0, p1, &cx, &cy, &phi);
    const double dx = tx - cx, dy = ty - cy;
    double ex = std::cos(phi) * dx + std::sin(phi) * dy;
    double ey = -std::sin(phi) * dx + std::cos(phi) * dy;
    if (cfg.mirror) ey = -ey;
    const double yaw = cfg.camYawDeg * PiD / 180.0;
    *u = 15.5 + (std::cos(yaw) * ex - std::sin(yaw) * ey) / cfg.mmPerPx;
    *v = 11.5 + (std::sin(yaw) * ex + std::cos(yaw) * ey) / cfg.mmPerPx;
  }

  // Put the iron where it appears at image position (u, v) for the present pose.
  void placeTargetAtPixel(double u, double v) {
    double cx, cy, phi;
    camera(seen[0], seen[1], &cx, &cy, &phi);
    const double yaw = cfg.camYawDeg * PiD / 180.0;
    const double a = (u - 15.5) * cfg.mmPerPx, b = (v - 11.5) * cfg.mmPerPx;
    const double ex = std::cos(yaw) * a + std::sin(yaw) * b;
    double ey = -std::sin(yaw) * a + std::cos(yaw) * b;
    if (cfg.mirror) ey = -ey;
    targetX = cx + std::cos(phi) * ex - std::sin(phi) * ey;
    targetY = cy + std::sin(phi) * ex + std::cos(phi) * ey;
    targetVisible = true;
  }

  double truePixelError() const {
    double u, v;
    pixelOf(seen[0], seen[1], targetX, targetY, &u, &v);
    return std::sqrt((u - c.P.aimU) * (u - c.P.aimU) + (v - c.P.aimV) * (v - c.P.aimV));
  }

  Mat2 trueJacobian() const {
    double u0, v0, u1, v1;
    Mat2 J;
    pixelOf(seen[0] - 5, seen[1], targetX, targetY, &u0, &v0);
    pixelOf(seen[0] + 5, seen[1], targetX, targetY, &u1, &v1);
    J.a = static_cast<float>((u1 - u0) / 10.0); J.c = static_cast<float>((v1 - v0) / 10.0);
    pixelOf(seen[0], seen[1] - 5, targetX, targetY, &u0, &v0);
    pixelOf(seen[0], seen[1] + 5, targetX, targetY, &u1, &v1);
    J.b = static_cast<float>((u1 - u0) / 10.0); J.d = static_cast<float>((v1 - v0) / 10.0);
    return J;
  }

  void renderAndDeliver() {
    const Past& then = past[(t - static_cast<uint32_t>(cfg.exposureLagMs)) & 255u];
    double u = 0.0, v = 0.0;
    pixelOf(then.p0, then.p1, then.tx, then.ty, &u, &v);
    for (int y = 0; y < ImgH; ++y) {
      for (int x = 0; x < ImgW; ++x) {
        double temp = 24.0 + cfg.pixelNoise * rng.gauss();
        if (then.visible) {
          const double r2 = (x - u) * (x - u) + (y - v) * (y - v);
          temp += 190.0 * std::exp(-r2 / (2.0 * 1.1 * 1.1));
        }
        frame[y * ImgW + x] = static_cast<float>(temp);
      }
    }
    ++frames;
    if (cfg.dropEvery > 0 && frames % cfg.dropEvery == 0) { c.onFrame(t, emptyBlob()); return; }
    const Blob blob = detectHotSpot(frame, c.P.minTempC, c.P.blobFrac, static_cast<int>(c.P.maxPixels), scratch);
    c.onFrame(t, blob);
  }

  void stepMs() {
    ++t;
    targetX += targetVx * 0.001;
    targetY += targetVy * 0.001;
    relay = estop && pg && c.relayPermit() && (startPressed || relay);
    if (t % 20u == 0u) {  // servos latch a new pulse once per 50 Hz frame
      haveSignal = relay && c.pwmOn();
      if (haveSignal) { held[0] = c.pulseUs(Base); held[1] = c.pulseUs(Elbow); }
    }
    for (int j = 0; j < 2; ++j) {
      if (!relay || !haveSignal || blocked[j]) continue;
      const double err = held[j] - pos[j];
      const double start = cfg.stickStartUs[j] >= 0.0 ? cfg.stickStartUs[j] : cfg.deadbandUs;
      const double stop = cfg.stickStopUs[j] >= 0.0 ? cfg.stickStopUs[j] : cfg.deadbandUs;
      if (!sliding[j] && std::fabs(err) <= start) continue;
      if (sliding[j] && std::fabs(err) <= stop) { sliding[j] = false; continue; }
      sliding[j] = true;
      double step = err * (1.0 / cfg.tauMs);
      const double most = cfg.rateUsPerS * 0.001;
      if (step > most) step = most;
      if (step < -most) step = -most;
      pos[j] += step;
      if (pos[j] > stopHigh[j]) pos[j] = stopHigh[j];
      if (pos[j] < stopLow[j]) pos[j] = stopLow[j];
    }
    for (int j = 0; j < 2; ++j) {
      const double half = cfg.backlashUs * 0.5;
      if (slipping[j]) { /* link stays where it is */ }
      else if (pos[j] - link[j] > half) link[j] = pos[j] - half;
      else if (link[j] - pos[j] > half) link[j] = pos[j] + half;
      if (cfg.wobbleHz > 0.0) {
        // Base-excited spring: joint acceleration kicks the hood end, which then rings.
        const double w = 2.0 * PiD * cfg.wobbleHz;
        const double velocity = (link[j] - (seen[j] - flex[j])) * 1000.0;
        const double accel = (velocity - linkVel[j]) * 1000.0;
        linkVel[j] = velocity;
        flexVel[j] += (-2.0 * cfg.wobbleDamping * w * flexVel[j] - w * w * flex[j] - accel) * 0.001;
        flex[j] += flexVel[j] * 0.001;
      }
      seen[j] = link[j] + flex[j];
    }
    Past& now = past[t & 255u];
    now.p0 = seen[0]; now.p1 = seen[1]; now.tx = targetX; now.ty = targetY; now.visible = targetVisible;

    if (t % static_cast<uint32_t>(cfg.framePeriodMs) == 0u) renderAndDeliver();

    if (t % 10u == 0u) {
      Inputs in;
      in.estopOk = estop;
      in.powerGood = pg;
      in.relayLatched = relay;
      in.startPressed = startPressed;
      for (int j = 0; j < 2; ++j) {
        const double mv = relay ? cfg.fbSlope[j] * pos[j] + cfg.fbOffset[j] : 2.0;
        in.fbMv[j] = static_cast<float>(mv + cfg.fbNoiseMv * rng.gauss());
      }
      c.tick(t, in);
      const bool engaged = c.pwmOn();
      if (engaged && !prevEngaged) {
        engageJumpUs = std::fabs(c.pulseUs(Base) - pos[0]);
        const double other = std::fabs(c.pulseUs(Elbow) - pos[1]);
        if (other > engageJumpUs) engageJumpUs = other;
      }
      // Smoothness is judged wherever the profile is in charge. The feedback
      // calibration deliberately applies small steps to time the servos.
      if (engaged && prevEngaged && c.mode() != ModeFbCal) {
        const double step = norm(c.command() - prevCmd);
        const double change = norm(c.velocity() - prevVel);
        if (step > maxStepUs) maxStepUs = step;
        if (change > maxVelChange) maxVelChange = change;
      }
      prevCmd = c.command();
      prevVel = c.velocity();
      prevEngaged = engaged;
    }
  }

  void run(int ms) { for (int i = 0; i < ms; ++i) stepMs(); }

  void pressStart() {
    startPressed = false; run(120);
    startPressed = true; run(200);
    startPressed = false; run(120);
  }

  bool runUntilMode(Mode wanted, int limitMs) {
    for (int i = 0; i < limitMs; ++i) { stepMs(); if (c.mode() == wanted) return true; }
    return false;
  }

  // For a target placed outside the rest zone: waits for the arm to set off,
  // then for it to come to rest centred. Also records the worst true error seen
  // after the spot first got close (a bounce back out would show up here).
  bool runUntilCentred(int limitMs, int* tookMs) {
    rebound = 0.0;
    bool started = false, close = false;
    for (int i = 0; i < limitMs; ++i) {
      stepMs();
      if (c.spot() == SpotMoving) started = true;
      const double error = truePixelError();
      if (error < 1.0) close = true;
      if (close && error > rebound) rebound = error;
      if (started && c.spot() == SpotCentred && c.atRest()) { if (tookMs) *tookMs = i; return true; }
    }
    return false;
  }
};

static float relativeError(const Mat2& got, const Mat2& want) {
  const float da = got.a - want.a, db = got.b - want.b, dc = got.c - want.c, dd = got.d - want.d;
  const float size = std::sqrt(want.a * want.a + want.b * want.b + want.c * want.c + want.d * want.d);
  return std::sqrt(da * da + db * db + dc * dc + dd * dd) / size;
}

static bool jsonLooksValid(const char* text, size_t length) {
  if (length == 0) return false;
  int depth = 0;
  bool inString = false;
  for (size_t i = 0; i < length; ++i) {
    const char ch = text[i];
    if (inString) { if (ch == '\\') ++i; else if (ch == '"') inString = false; continue; }
    if (ch == '"') inString = true;
    else if (ch == '{' || ch == '[') ++depth;
    else if (ch == '}' || ch == ']') { if (--depth < 0) return false; }
  }
  const std::string s(text, length);
  return depth == 0 && !inString && s.find("nan") == std::string::npos && s.find("inf") == std::string::npos;
}

// ------------------------------------------------------------------- detector
static void fillFrame(float* frame, float ambient) { for (int i = 0; i < ImgN; ++i) frame[i] = ambient; }
static void addSpot(float* frame, double u, double v, double amplitude, double sigma) {
  for (int y = 0; y < ImgH; ++y) for (int x = 0; x < ImgW; ++x) {
    const double r2 = (x - u) * (x - u) + (y - v) * (y - v);
    frame[y * ImgW + x] += static_cast<float>(amplitude * std::exp(-r2 / (2.0 * sigma * sigma)));
  }
}

static void testDetector() {
  static float frame[ImgN];
  static DetectScratch scratch;
  fillFrame(frame, 24.0f);
  Blob b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(b.frameOk && !b.valid, "cold scene has no hot spot");

  addSpot(frame, 12.3, 9.6, 180.0, 1.1);
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(b.valid && !b.clipped, "single hot spot found");
  check(std::fabs(b.u - 12.3f) < 0.1f && std::fabs(b.v - 9.6f) < 0.1f, "centroid has sub-pixel accuracy");
  check(b.peak > 150.0f && std::fabs(b.ambient - 24.0f) < 1.0f, "peak and ambient reported");

  fillFrame(frame, 24.0f);
  addSpot(frame, 20.4, 14.2, 150.0, 0.55);  // tiny distant tip: about one pixel wide
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(b.valid && std::fabs(b.u - 20.4f) < 0.3f && std::fabs(b.v - 14.2f) < 0.3f, "one-pixel-wide tip still located");

  fillFrame(frame, 24.0f);
  frame[5 * ImgW + 7] = 400.0f;             // dead-pixel style glitch
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(!b.valid, "isolated hot pixel rejected");
  addSpot(frame, 22.0, 15.0, 120.0, 1.1);
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(b.valid && std::fabs(b.u - 22.0f) < 0.2f, "real spot found despite a hotter glitch pixel");

  fillFrame(frame, 24.0f);
  addSpot(frame, 8.0, 8.0, 90.0, 1.2);
  addSpot(frame, 24.0, 16.0, 200.0, 1.2);
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(b.valid && std::fabs(b.u - 24.0f) < 0.2f && std::fabs(b.v - 16.0f) < 0.2f, "hottest of two spots chosen");

  fillFrame(frame, 24.0f);
  addSpot(frame, 15.0, 11.0, 30.0, 1.5);    // a warm hand, not an iron
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(!b.valid, "warm object below the minimum ignored");
  b = detectHotSpot(frame, 45.0f, 0.5f, 150, scratch);
  check(b.valid, "lower minimum accepts a cooler target");

  fillFrame(frame, 24.0f);
  addSpot(frame, 0.2, 11.0, 180.0, 1.2);
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(b.valid && b.clipped, "spot on the border is flagged clipped");

  fillFrame(frame, 24.0f);
  for (int y = 6; y < 18; ++y) for (int x = 8; x < 24; ++x) frame[y * ImgW + x] = 200.0f;  // hot plate
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(!b.valid && b.pixels > 150, "oversized hot region rejected");

  fillFrame(frame, 24.0f);
  addSpot(frame, 15.0, 11.0, 180.0, 1.1);
  frame[3] = NAN; frame[400] = NAN;
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(b.frameOk && b.valid, "a few dead pixels tolerated");
  for (int i = 0; i < ImgN; i += 2) frame[i] = NAN;
  b = detectHotSpot(frame, 70.0f, 0.5f, 150, scratch);
  check(!b.frameOk && !b.valid, "half-missing frame rejected");
  check(!detectHotSpot(nullptr, 70.0f, 0.5f, 150, scratch).frameOk, "null frame rejected");
}

// ------------------------------------------------------------------ start gate
static void testGate() {
  Sim s(defaultPlant());
  s.startPressed = true;
  s.run(2000);
  check(!s.c.relayPermit() && !s.relay && !s.c.pwmOn(), "START held at power-up cannot arm");
  s.startPressed = false;
  s.run(100);
  check(s.c.relayPermit() && !s.relay && s.c.gate() == GateWaitStart, "released START permits the relay only");
  s.estop = false; s.run(50);
  check(!s.c.relayPermit(), "open E-stop withdraws the relay permit");
  s.estop = true; s.run(200);
  s.pg = false; s.startPressed = true; s.run(300);
  check(!s.relay && !s.c.armed(), "no arming without motor power-good");
  s.pg = true; s.startPressed = false;
  s.pressStart();
  check(s.c.armed() && s.relay, "fresh press with healthy interlocks arms");
  s.run(600);
  check(s.c.mode() == ModeRelaxed && !s.c.pwmOn(), "uncalibrated arm never drives servos by itself");
  check(!s.c.track(), "tracking refused before any probe");
  s.estop = false; s.run(30);
  check(!s.c.armed() && !s.c.relayPermit() && !s.relay && s.c.stopCode() == 2, "E-stop disarms with stop code 2");
  s.estop = true; s.run(3000);
  check(!s.relay && !s.c.pwmOn(), "closing the E-stop does not restart anything");
  s.pressStart(); s.run(600);
  check(s.c.armed() && s.c.stopCode() == 0, "new press re-arms and clears the stop code");
  s.pg = false; s.run(30);
  check(!s.c.armed() && s.c.stopCode() == 3, "power loss disarms with stop code 3");

  // Relay that never confirms.
  Controller c;
  Inputs in;
  in.estopOk = in.powerGood = true; in.relayLatched = in.startPressed = false;
  in.fbMv[0] = in.fbMv[1] = 0.0f;
  uint32_t t = 0;
  for (; t < 200; t += 10) c.tick(t, in);
  in.startPressed = true;
  for (; t < 1500; t += 10) c.tick(t, in);
  check(!c.relayPermit() && c.stopCode() == 4, "relay latch timeout drops the permit with stop code 4");
}

// --------------------------------------------------------- full commissioning
static bool commission(Sim& s, const std::string& tag, bool viaPage) {
  s.pressStart();
  s.run(600);
  checkTagged(s.c.armed() && s.c.mode() == ModeRelaxed, tag, "armed and relaxed before calibration");
  if (!s.c.hold()) { checkTagged(false, tag, "hold accepted"); return false; }
  s.run(300);
  checkTagged(s.c.pwmOn() && !s.c.syncedFromFeedback(), tag, "first engage uses the park pose");

  if (viaPage) {
    // Widen the travel limits the way the page does: jog, then mark.
    for (int i = 0; i < 14; ++i) { s.c.jog(Base, -25.0f); s.run(250); }
    s.run(2500);
    checkTagged(s.c.setLimitHere(Base, false), tag, "base min set");
    for (int i = 0; i < 28; ++i) { s.c.jog(Base, 25.0f); s.run(250); }
    s.run(2500);
    checkTagged(s.c.setLimitHere(Base, true), tag, "base max set");
    for (int i = 0; i < 14; ++i) { s.c.jog(Base, -25.0f); s.run(250); }
    for (int i = 0; i < 10; ++i) { s.c.jog(Elbow, -25.0f); s.run(250); }
    s.run(2500);
    checkTagged(s.c.setLimitHere(Elbow, false), tag, "elbow min set");
    for (int i = 0; i < 20; ++i) { s.c.jog(Elbow, 25.0f); s.run(250); }
    s.run(2500);
    checkTagged(s.c.setLimitHere(Elbow, true), tag, "elbow max set");
    for (int i = 0; i < 10; ++i) { s.c.jog(Elbow, -25.0f); s.run(250); }
    s.run(2500);
    checkTagged(std::fabs(s.c.P.minUs[Base] - 1150.0f) < 2.0f && std::fabs(s.c.P.maxUs[Base] - 1850.0f) < 2.0f &&
                std::fabs(s.c.P.minUs[Elbow] - 1250.0f) < 2.0f && std::fabs(s.c.P.maxUs[Elbow] - 1750.0f) < 2.0f,
                tag, "jogged limits recorded");
    checkTagged(std::fabs(s.pos[0] - 1500.0) < 4.0 && std::fabs(s.pos[1] - 1500.0) < 4.0, tag, "jog returns the arm");
  } else {
    s.c.P.minUs[Base] = 1150.0f; s.c.P.maxUs[Base] = 1850.0f;
    s.c.P.minUs[Elbow] = 1250.0f; s.c.P.maxUs[Elbow] = 1750.0f;
  }

  if (!s.c.startFeedbackCal()) { checkTagged(false, tag, "feedback calibration starts"); return false; }
  s.run(50);
  const bool calDone = s.runUntilMode(ModeHold, 120000);
  checkTagged(calDone && s.c.P.fbValid >= 0.5f, tag, "feedback calibration completes");
  if (!calDone || s.c.P.fbValid < 0.5f) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); return false; }
  for (int j = 0; j < 2; ++j) {
    checkTagged(std::fabs(s.c.P.fbSlope[j] - s.cfg.fbSlope[j]) < 0.03 * std::fabs(s.cfg.fbSlope[j]), tag, "feedback slope recovered");
    checkTagged(std::fabs(s.c.P.fbOffset[j] - s.cfg.fbOffset[j]) < 25.0, tag, "feedback offset recovered");
  }
  checkTagged(s.c.P.servoLagMs >= 20.0f && s.c.P.servoLagMs <= s.cfg.tauMs + 70.0, tag, "servo lag measured plausibly");
  s.run(2500);

  s.placeTargetAtPixel(16.4, 10.8);
  s.run(1200);
  if (!s.c.startProbe()) {
    checkTagged(false, tag, "probe starts");
    std::fprintf(stderr, "  last message: %s\n", s.c.message());
    return false;
  }
  s.run(50);
  const bool probeDone = s.runUntilMode(ModeHold, 70000);
  checkTagged(probeDone && s.c.P.probeCount == 1, tag, "probe completes and is stored");
  if (!probeDone || s.c.P.probeCount != 1) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); return false; }
  s.run(1500);
  const float error = relativeError(s.c.P.probes[0].J, s.trueJacobian());
  if (error >= 0.2f) std::fprintf(stderr, "  probe error %.3f\n", static_cast<double>(error));
  checkTagged(error < 0.2f, tag, "probed Jacobian matches the arm within 20%");
  return true;
}

static void testCommissioningAndTracking() {
  Sim s(defaultPlant());
  const std::string tag = "bench";
  if (!commission(s, tag, true)) return;

  // A pose cramped against a limit is refused with the numbers, rather than
  // probed with steps too small to see.
  for (int i = 0; i < 9; ++i) { s.c.jog(Elbow, 25.0f); s.run(250); }
  s.run(2500);
  s.placeTargetAtPixel(16.0, 11.0);
  s.run(1200);
  check(!s.c.startProbe() && std::string(s.c.message()).find("Elbow is at 1725 us with limits 1250-1750") != std::string::npos,
        "probe next to a limit is refused and says which joint and where");
  for (int i = 0; i < 9; ++i) { s.c.jog(Elbow, -25.0f); s.run(250); }
  s.run(2500);

  // A servo that turns without moving the hood (loose horn) is named, with what was tried.
  s.placeTargetAtPixel(16.4, 10.8);
  s.run(1200);
  s.slipping[Elbow] = true;
  check(s.c.startProbe(), "probe starts with a slipping elbow horn");
  s.run(50);
  s.runUntilMode(ModeHold, 90000);
  check(s.c.P.probeCount == 1 && std::string(s.c.message()).find("elbow stepped 60 us but the spot moved only") != std::string::npos,
        "joint that does not move the spot reported with the step tried and the shift seen");
  s.slipping[Elbow] = false;
  s.link[Elbow] = s.pos[Elbow];
  s.run(3000);

  // A seized servo during the probe is caught by its feedback instead.
  s.placeTargetAtPixel(16.4, 10.8);
  s.run(1200);
  s.blocked[Elbow] = true;
  check(s.c.startProbe(), "probe starts with a seized elbow");
  s.run(50);
  s.runUntilMode(ModeHold, 90000);
  check(s.c.P.probeCount == 1 && std::string(s.c.message()).find("Elbow stopped following") != std::string::npos,
        "seized joint during a probe is reported from its feedback");
  s.blocked[Elbow] = false;
  s.run(3000);

  char json[8192];
  const size_t n = s.c.statusJson(json, sizeof json);
  check(jsonLooksValid(json, n), "status JSON is well formed");
  const size_t m = paramsJson(s.c.P, json, sizeof json);
  check(jsonLooksValid(json, m), "parameter JSON is well formed");
  check(s.c.statusJson(json, 64) == 0, "status JSON reports overflow instead of truncating");
  check(n < 1500 && m < 5500, "JSON fits the firmware's buffers with room to spare");

  // Offsets in four directions: each must be centred without hunting.
  const double offsets[4][2] = {{7.0, -4.0}, {-8.0, 3.0}, {5.0, 6.0}, {-4.0, -6.5}};
  s.maxStepUs = s.maxVelChange = 0.0;  // judge smoothness from here on
  check(s.c.track(), "tracking starts after calibration");
  s.run(1500);
  for (int k = 0; k < 4; ++k) {
    s.placeTargetAtPixel(s.c.P.aimU + offsets[k][0], s.c.P.aimV + offsets[k][1]);
    int took = 0;
    const bool centred = s.runUntilCentred(9000, &took);
    check(centred, "offset target is centred");
    check(took < 6000, "centring takes under 6 s");
    check(s.rebound < s.c.P.zoneOut, "no bounce back out of the rest zone");
    if (verbose) std::printf("  bench offset %d: centred in %d ms, rest error %.2f px, rebound %.2f px\n", k, took, s.truePixelError(), s.rebound);
    s.run(1500);
    check(s.truePixelError() < s.c.P.zoneOut, "spot rests inside the centre zone");
    check(s.truePixelError() < s.c.P.zoneIn + 0.8, "spot rests near the aim point");
    const V2 parked = s.c.command();
    s.run(3000);
    check(norm(s.c.command() - parked) < 0.01f, "arm is completely still once centred");
  }

  // Small wander inside the rest zone must not move the arm at all.
  const V2 still = s.c.command();
  s.placeTargetAtPixel(s.c.P.aimU + 1.6, s.c.P.aimV - 1.2);
  s.run(4000);
  check(norm(s.c.command() - still) < 0.01f, "spot wandering inside the rest zone does not move the arm");

  // Iron carried steadily across the bench.
  s.targetVx = 18.0; s.targetVy = -10.0;
  double worst = 0.0;
  for (int i = 0; i < 5000; ++i) { s.stepMs(); if (i > 1500 && s.truePixelError() > worst) worst = s.truePixelError(); }
  s.targetVx = s.targetVy = 0.0;
  check(worst < 6.0, "moving iron stays within 6 px while being followed");
  check(s.runUntilCentred(8000, nullptr), "re-centres after the iron stops");

  check(s.maxStepUs <= s.c.P.speed * 0.0105 + 0.02, "commanded pulse never exceeds the speed limit");
  check(s.maxVelChange <= s.c.P.accel * 0.0105 + 0.05, "commanded velocity never exceeds the acceleration limit");

  // Iron taken away mid-move.
  s.placeTargetAtPixel(s.c.P.aimU + 9.0, s.c.P.aimV + 2.0);
  s.run(700);
  s.targetVisible = false;
  s.run(3000);
  check(s.c.spot() == SpotWaiting && s.c.atRest() && s.c.pwmOn(), "lost target: arm stops and holds");
  const V2 waiting = s.c.command();
  s.run(4000);
  check(norm(s.c.command() - waiting) < 0.01f, "no motion with nothing in view");
  s.placeTargetAtPixel(s.c.P.aimU - 5.0, s.c.P.aimV + 4.0);
  check(s.runUntilCentred(9000, nullptr), "tracking resumes when the iron returns");

  // Physical START as pause/resume, with no page involved.
  s.startPressed = true; s.run(150); s.startPressed = false; s.run(150);
  check(s.c.mode() == ModeHold, "second START press pauses tracking");
  s.startPressed = true; s.run(150); s.startPressed = false; s.run(150);
  check(s.c.mode() == ModeTrack, "third START press resumes tracking");

  // E-stop, arm pushed by hand while unpowered, then a bare START press.
  s.estop = false; s.run(100);
  check(!s.c.pwmOn() && !s.relay, "E-stop removes servo drive");
  s.pos[0] += 140.0; s.pos[1] -= 95.0;
  s.link[0] = s.seen[0] = s.pos[0]; s.link[1] = s.seen[1] = s.pos[1];
  const double leftAt0 = s.pos[0], leftAt1 = s.pos[1];
  s.targetVisible = false;
  s.estop = true;
  s.pressStart();
  s.run(700);
  check(s.c.mode() == ModeTrack && s.c.pwmOn(), "START alone resumes tracking once calibrated");
  check(s.c.syncedFromFeedback(), "restart aligns to joint feedback");
  check(s.engageJumpUs < 8.0, "first pulse matches where the arm was left (no jump)");
  s.run(2000);
  check(std::fabs(s.pos[0] - leftAt0) < 12.0 && std::fabs(s.pos[1] - leftAt1) < 12.0, "arm stays where it was left until a target appears");

  // Arm blocked while tracking: it must stop pushing, not sit there stalled.
  s.placeTargetAtPixel(s.c.P.aimU + 9.0, s.c.P.aimV);
  s.blocked[Base] = s.blocked[Elbow] = true;
  const bool gaveUp = s.runUntilMode(ModeHold, 8000);
  s.run(1500);
  check(gaveUp && s.c.atRest() && std::string(s.c.message()).find("stopped following") != std::string::npos,
        "blocked while tracking: stops pushing and says which joint");
  check(std::fabs(s.c.pulseUs(Base) - s.pos[Base]) < 45.0 && std::fabs(s.c.pulseUs(Elbow) - s.pos[Elbow]) < 45.0,
        "command is pulled back to where the joints actually are");
  s.blocked[Base] = s.blocked[Elbow] = false;
  check(s.c.track(), "tracking restarts once the arm is free");
  check(s.runUntilCentred(12000, nullptr), "centres again afterwards");

  // Arm forced well away from its command and held there: power is cut.
  check(s.c.hold(), "hold before the forced-arm test");
  s.run(1500);
  s.pos[Base] += 130.0;
  s.link[Base] = s.seen[Base] = s.pos[Base];
  s.blocked[Base] = true;
  const bool faulted = s.runUntilMode(ModeFault, 5000);
  s.run(100);
  check(faulted && !s.c.pwmOn() && !s.relay, "forced arm: fault drops the servo power relay, not just the signal");
  check(!s.c.track() && !s.c.hold(), "nothing drives the servos while faulted");
  s.blocked[Base] = false;
  s.pressStart();
  s.run(700);
  check(s.c.mode() == ModeTrack && s.c.pwmOn() && s.c.stopCode() == 0, "a fresh START clears the fault and resumes");
  s.placeTargetAtPixel(s.c.P.aimU - 7.0, s.c.P.aimV + 3.0);
  check(s.runUntilCentred(12000, nullptr), "centres again after the fault");

  // Camera stops delivering frames.
  s.placeTargetAtPixel(s.c.P.aimU + 8.0, s.c.P.aimV - 3.0);
  s.run(600);
  const int savedPeriod = s.cfg.framePeriodMs;
  s.cfg.framePeriodMs = 100000000;
  s.run(3000);
  check(s.c.atRest() && !s.c.cameraFresh() && s.c.spot() == SpotWaiting, "stalled camera: arm stops");
  s.cfg.framePeriodMs = savedPeriod;
  s.run(6000);
  check(s.c.cameraFresh() && s.c.spot() == SpotCentred && s.c.atRest() && s.truePixelError() < s.c.P.zoneOut,
        "recovers when frames return");
}

// --------------------------------------- different arms, cameras and mistakes
static void testVariants() {
  struct Variant {
    const char* name; double yaw; bool mirror; double baseSign, elbowSign, bend, mmPerPx, tau;
    double deadband, backlash, wobbleHz, fbNoise; int dropEvery, framePeriod; float speed, accel;
  };
  const Variant variants[] = {
    {"as-built guess", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"camera not mirrored", 90.0, false, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"camera rotated 200deg", 200.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"camera at 37deg", 37.0, false, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"both servos same sense", 0.0, true, 1.0, 1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"base reversed", 90.0, true, -1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"elbow folded the other way", 90.0, true, 1.0, -1.0, -95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"elbow nearly straight", 90.0, true, 1.0, -1.0, 50.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"elbow sharply bent", 90.0, true, 1.0, -1.0, 135.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"camera high", 90.0, true, 1.0, -1.0, 95.0, 7.0, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"camera low", 90.0, true, 1.0, -1.0, 95.0, 3.0, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"slow heavy servos", 90.0, true, 1.0, -1.0, 95.0, 4.4, 130.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"fast servos", 90.0, true, 1.0, -1.0, 95.0, 4.4, 20.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    // Mechanical and sensing imperfections expected on the printed arm.
    {"sloppy joints", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 4.0, 6.0, 0.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"springy arm 2.5 Hz", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 2.5, 1.2, 0, 125, 140.0f, 350.0f},
    {"springy arm 1.5 Hz", 90.0, true, 1.0, -1.0, 95.0, 4.4, 60.0, 1.5, 0.0, 1.5, 1.2, 0, 125, 140.0f, 350.0f},
    {"springy and sloppy", 90.0, true, 1.0, -1.0, 95.0, 4.4, 60.0, 3.0, 4.0, 2.0, 1.2, 0, 125, 140.0f, 350.0f},
    {"springy, driven fast", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 2.5, 1.2, 0, 125, 400.0f, 1200.0f},
    {"noisy feedback", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 6.0, 0, 125, 140.0f, 350.0f},
    {"one frame in four lost", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 4, 125, 140.0f, 350.0f},
    {"camera at 4 fps", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 250, 140.0f, 350.0f},
    {"fast settings", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 500.0f, 1500.0f},
    {"gentle settings", 90.0, true, 1.0, -1.0, 95.0, 4.4, 45.0, 1.5, 0.0, 0.0, 1.2, 0, 125, 60.0f, 120.0f},
  };
  const double offsets[4][2] = {{7.0, -4.0}, {-8.0, 3.0}, {5.0, 6.0}, {-4.0, -6.5}};
  for (size_t i = 0; i < sizeof variants / sizeof variants[0]; ++i) {
    const Variant& var = variants[i];
    PlantConfig cfg = defaultPlant();
    cfg.camYawDeg = var.yaw; cfg.mirror = var.mirror; cfg.baseSign = var.baseSign; cfg.elbowSign = var.elbowSign;
    cfg.elbowBendDeg = var.bend; cfg.mmPerPx = var.mmPerPx; cfg.tauMs = var.tau;
    cfg.deadbandUs = var.deadband; cfg.backlashUs = var.backlash; cfg.wobbleHz = var.wobbleHz;
    cfg.fbNoiseMv = var.fbNoise; cfg.dropEvery = var.dropEvery; cfg.framePeriodMs = var.framePeriod;
    if (var.framePeriod > 125) cfg.exposureLagMs = 170;
    cfg.seed = 777u + static_cast<uint32_t>(i);
    Sim s(cfg);
    const std::string tag = var.name;
    if (!commission(s, tag, false)) continue;
    s.c.P.speed = var.speed;
    s.c.P.accel = var.accel;
    s.maxStepUs = s.maxVelChange = 0.0;  // judge smoothness at this variant's own limits
    checkTagged(s.c.track(), tag, "tracking starts");
    s.run(1500);
    double worstRest = 0.0;
    bool all = true;
    int slowest = 0;
    double worstRebound = 0.0;
    for (int k = 0; k < 4; ++k) {
      int took = 0;
      s.placeTargetAtPixel(s.c.P.aimU + offsets[k][0], s.c.P.aimV + offsets[k][1]);
      if (!s.runUntilCentred(10000, &took)) all = false;
      if (took > slowest) slowest = took;
      if (s.rebound > worstRebound) worstRebound = s.rebound;
      s.run(1500);
      if (s.truePixelError() > worstRest) worstRest = s.truePixelError();
    }
    if (verbose) std::printf("  %-28s slowest %5d ms, worst rest %.2f px, worst rebound %.2f px, lag %.0f ms\n", var.name, slowest, worstRest, worstRebound, static_cast<double>(s.c.P.servoLagMs));
    const V2 parked = s.c.command();
    s.run(4000);
    checkTagged(norm(s.c.command() - parked) < 0.01f, tag, "arm stays still once centred");
    checkTagged(s.c.mode() == ModeTrack, tag, "no false stall fault");
    checkTagged(worstRebound < s.c.P.zoneOut, tag, "no bounce back out of the rest zone");
    checkTagged(all, tag, "every offset is centred");
    checkTagged(worstRest < s.c.P.zoneOut, tag, "spot rests inside the centre zone");
    checkTagged(s.maxStepUs <= s.c.P.speed * 0.0105 + 0.02, tag, "speed limit respected");
  }
}

// A probe that is wrong (taken at another pose, joints loosened since) must
// still converge rather than oscillate: only slower.
static void testWrongCalibrationStillConverges() {
  struct Case { const char* name; float scale, rotateDeg; float servoLag, frameLag; float poseFromFb; };
  const Case cases[] = {
    {"Jacobian 60% too large", 1.6f, 0.0f, -1.0f, 90.0f, 0.0f},
    {"Jacobian 40% too small", 0.6f, 0.0f, -1.0f, 90.0f, 0.0f},
    {"Jacobian rotated +30deg", 1.0f, 30.0f, -1.0f, 90.0f, 0.0f},
    {"Jacobian rotated -30deg", 1.0f, -30.0f, -1.0f, 90.0f, 0.0f},
    {"lags assumed zero", 1.0f, 0.0f, 0.0f, 0.0f, 0.0f},
    {"lags assumed far too long", 1.0f, 0.0f, 250.0f, 250.0f, 0.0f},
    {"pose taken from feedback", 1.0f, 0.0f, -1.0f, 90.0f, 1.0f},
  };
  const double offsets[4][2] = {{7.0, -4.0}, {-8.0, 3.0}, {5.0, 6.0}, {-4.0, -6.5}};
  for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
    const Case& test = cases[i];
    PlantConfig cfg = defaultPlant();
    cfg.seed = 4242u + static_cast<uint32_t>(i);
    Sim s(cfg);
    const std::string tag = test.name;
    if (!commission(s, tag, false)) continue;
    Mat2& J = s.c.P.probes[0].J;
    const float angle = test.rotateDeg * 3.14159265f / 180.0f, cs = std::cos(angle), sn = std::sin(angle);
    const Mat2 rotated = mat2(cs * J.a - sn * J.c, cs * J.b - sn * J.d, sn * J.a + cs * J.c, sn * J.b + cs * J.d);
    J = mat2(rotated.a * test.scale, rotated.b * test.scale, rotated.c * test.scale, rotated.d * test.scale);
    if (test.servoLag >= 0.0f) s.c.P.servoLagMs = test.servoLag;
    s.c.P.frameLagMs = test.frameLag;
    s.c.P.poseFromFb = test.poseFromFb;
    checkTagged(s.c.track(), tag, "tracking starts");
    s.run(1500);
    bool all = true;
    double worstRest = 0.0;
    int slowest = 0;
    double worstRebound = 0.0;
    for (int k = 0; k < 4; ++k) {
      int took = 0;
      s.placeTargetAtPixel(s.c.P.aimU + offsets[k][0], s.c.P.aimV + offsets[k][1]);
      if (!s.runUntilCentred(15000, &took)) all = false;
      if (took > slowest) slowest = took;
      if (s.rebound > worstRebound) worstRebound = s.rebound;
      s.run(1500);
      if (s.truePixelError() > worstRest) worstRest = s.truePixelError();
      const V2 parked = s.c.command();
      s.run(2500);
      if (norm(s.c.command() - parked) > 0.01f) all = false;  // hunting
    }
    if (verbose) std::printf("  %-28s slowest %5d ms, worst rest %.2f px, worst rebound %.2f px\n", test.name, slowest, worstRest, worstRebound);
    checkTagged(all, tag, "converges and then stays still");
    checkTagged(worstRest < s.c.P.zoneOut, tag, "spot rests inside the centre zone");
  }
}

// Probes at two reaches are blended by elbow pulse.
static void testProbeTable() {
  Params p = defaultParams();
  Mat2 J;
  check(!jacobianAt(p, 1500.0f, &J), "no Jacobian before any probe");
  ProbePoint a; a.baseUs = 1500.0f; a.elbowUs = 1400.0f; a.J = mat2(0.2f, 0.0f, 0.0f, 0.1f);
  ProbePoint b; b.baseUs = 1500.0f; b.elbowUs = 1600.0f; b.J = mat2(0.4f, 0.0f, 0.1f, 0.1f);
  storeProbe(p, b);
  storeProbe(p, a);
  check(p.probeCount == 2 && p.probes[0].elbowUs < p.probes[1].elbowUs, "probes kept ordered by elbow pulse");
  check(jacobianAt(p, 1500.0f, &J) && std::fabs(J.a - 0.3f) < 1e-4f && std::fabs(J.c - 0.05f) < 1e-4f, "interpolated between probes");
  check(jacobianAt(p, 1000.0f, &J) && std::fabs(J.a - 0.2f) < 1e-4f, "held below the lowest probe");
  check(jacobianAt(p, 2200.0f, &J) && std::fabs(J.a - 0.4f) < 1e-4f, "held above the highest probe");
  ProbePoint again = a; again.elbowUs = 1415.0f; again.J.a = 0.25f;
  storeProbe(p, again);
  check(p.probeCount == 2 && std::fabs(p.probes[0].J.a - 0.25f) < 1e-4f, "re-probing the same pose replaces it");
  for (int i = 0; i < 6; ++i) { ProbePoint q = a; q.elbowUs = 900.0f + 150.0f * static_cast<float>(i); storeProbe(p, q); }
  check(p.probeCount == MaxProbes, "probe table never overflows");
}

// The hot-servo case: limits set past the joint's real travel, before the
// feedback has ever been calibrated.
static int reportedPulse(const Controller& c) {
  const std::string text = c.message();
  const size_t at = text.find("stopped following near ");
  return at == std::string::npos ? -1 : std::atoi(text.c_str() + at + 23);
}

static void testEndOfTravelProtection() {
  Sim s(defaultPlant());
  s.stopHigh[Elbow] = 1800.0;   // the elbow physically stops here
  s.stopLow[Elbow] = 1150.0;
  s.pressStart();
  s.run(600);
  check(s.c.hold(), "hold on an uncalibrated arm");
  s.run(300);

  // Holding the jog button down into the stop, as when hunting for a limit by feel.
  double worstPush = 0.0;
  int pushedMs = 0;
  for (int i = 0; i < 40; ++i) {
    s.c.jog(Elbow, 25.0f);
    for (int k = 0; k < 200; ++k) {
      s.stepMs();
      const double push = std::fabs(s.c.pulseUs(Elbow) - s.pos[Elbow]);
      if (push > worstPush) worstPush = push;
      if (push > 15.0 && s.pos[Elbow] > 1799.0) ++pushedMs;
    }
    if (reportedPulse(s.c) > 0) break;
  }
  s.run(2500);
  check(s.c.mode() == ModeHold && s.c.pwmOn(), "jogging into an end stop keeps the arm engaged");
  check(reportedPulse(s.c) > 1770 && reportedPulse(s.c) < 1812, "the end of travel is reported with its pulse width");
  check(worstPush < 70.0 && pushedMs < 1200, "the servo pushes on the stop only briefly");
  check(s.c.pulseUs(Elbow) < 1800.0f && std::fabs(s.pos[Elbow] - s.c.pulseUs(Elbow)) < 3.0,
        "it ends backed off and no longer pushing");
  check(s.c.setLimitHere(Elbow, true), "that pose can be marked as the limit");

  // Creeping up on the stop and letting go just past it: nothing is moving, yet
  // the servo would sit there stalled. It has to be noticed at rest.
  for (int i = 0; i < 6; ++i) { s.c.jog(Elbow, 5.0f); s.run(400); }
  s.run(600);
  const int message = static_cast<int>(s.c.messageCount());
  for (int i = 0; i < 4 && static_cast<int>(s.c.messageCount()) == message; ++i) { s.c.jog(Elbow, 5.0f); s.run(1500); }
  s.run(2500);
  check(reportedPulse(s.c) > 1780 && reportedPulse(s.c) < 1812, "a joint left resting just past its stop is noticed");
  check(std::fabs(s.pos[Elbow] - s.c.pulseUs(Elbow)) < 3.0 && s.c.pulseUs(Elbow) < 1800.0f, "and relieved");

  const int before = static_cast<int>(s.c.messageCount());
  for (int i = 0; i < 60 && static_cast<int>(s.c.messageCount()) == before; ++i) { s.c.jog(Elbow, -25.0f); s.run(200); }
  s.run(3000);
  check(reportedPulse(s.c) > 1125 && reportedPulse(s.c) < 1180 && std::string(s.c.message()).find("min limit") != std::string::npos,
        "the other end is found the same way and named as the min limit");
  check(std::fabs(s.pos[Elbow] - s.c.pulseUs(Elbow)) < 3.0, "and the servo is relieved there too");

  // A sweep whose limits reach past the stop must give up, not stall at the end.
  s.c.P.minUs[Base] = 1150.0f; s.c.P.maxUs[Base] = 1850.0f;
  s.c.P.minUs[Elbow] = 900.0f; s.c.P.maxUs[Elbow] = 2100.0f;
  for (int i = 0; i < 12; ++i) { s.c.jog(Elbow, 25.0f); s.run(200); }
  s.run(2000);
  check(s.c.startFeedbackCal(), "sweep starts with limits beyond the real travel");
  worstPush = 0.0;
  pushedMs = 0;
  for (int i = 0; i < 120000 && s.c.mode() == ModeFbCal; ++i) {
    s.stepMs();
    const double push = std::fabs(s.c.pulseUs(Elbow) - s.pos[Elbow]);
    if (push > worstPush) worstPush = push;
    if (push > 15.0) ++pushedMs;
  }
  s.run(2500);
  check(s.c.mode() == ModeHold && s.c.P.fbValid < 0.5f, "sweep past the end of travel is abandoned and nothing is saved");
  check(worstPush < 70.0 && pushedMs < 1500, "the sweep never leaves the servo pushing on the stop");
  check(std::fabs(s.pos[Elbow] - s.c.pulseUs(Elbow)) < 3.0, "and ends relaxed off it");

  // No feedback wire at all: nothing to go on, so jogging is not interfered with.
  PlantConfig bare = defaultPlant();
  bare.fbSlope[Base] = bare.fbSlope[Elbow] = 0.0;
  bare.fbOffset[Base] = bare.fbOffset[Elbow] = 3.0;
  Sim t(bare);
  t.pressStart();
  t.run(600);
  t.c.hold();
  t.run(300);
  for (int i = 0; i < 12; ++i) { t.c.jog(Base, 25.0f); t.run(200); }
  t.run(2500);
  check(std::fabs(t.pos[Base] - 1800.0) < 4.0 && t.c.mode() == ModeHold, "without a feedback wire jogging still works");
}

// Stopgap for a heat-damaged elbow servo that only answers large commands.
static void testCoarseElbow() {
  PlantConfig cfg = defaultPlant();
  cfg.stickStartUs[Elbow] = 26.0;   // ignores anything smaller
  cfg.stickStopUs[Elbow] = 10.0;    // and stops this far short
  cfg.seed = 9090u;

  // First show the problem: with normal smooth commands this servo cannot be calibrated.
  {
    Sim plain(cfg);
    plain.pressStart(); plain.run(600);
    plain.c.hold(); plain.run(300);
    plain.c.P.minUs[Base] = 1150.0f; plain.c.P.maxUs[Base] = 1850.0f;
    plain.c.P.minUs[Elbow] = 1250.0f; plain.c.P.maxUs[Elbow] = 1750.0f;
    plain.placeTargetAtPixel(16.4, 10.8);
    plain.run(1200);
    plain.c.startProbe();
    plain.run(50);
    plain.runUntilMode(ModeHold, 90000);
    plain.run(500);
    for (int i = 0; i < 12; ++i) { plain.c.jog(Elbow, 5.0f); plain.run(400); }
    plain.run(3000);
    check(std::fabs(plain.pos[Elbow] - plain.c.pulseUs(Elbow)) > 10.0 ||
          std::string(plain.c.message()).find("stopped following") != std::string::npos,
          "damaged servo: smooth small commands are not followed");
  }

  Sim s(cfg);
  Params variant = defaultParams();
  variant.elbowStepUs = 40.0f;
  variant.zoneOut = 6.0f;
  variant.zoneIn = 3.0f;
  variant.probeMaxUs = 100.0f;
  s.c.setDefaults(variant);
  check(s.c.P.elbowStepUs == 40.0f && s.c.P.zoneOut == 6.0f, "variant defaults are applied");

  s.pressStart(); s.run(600);
  check(s.c.hold(), "coarse: hold");
  s.run(300);
  s.c.P.minUs[Base] = 1150.0f; s.c.P.maxUs[Base] = 1850.0f;
  s.c.P.minUs[Elbow] = 1200.0f; s.c.P.maxUs[Elbow] = 1800.0f;

  // Jogging: small presses add up, the servo is only ever sent whole jumps.
  double smallest = 1.0e9;
  float last = s.c.pulseUs(Elbow);
  for (int i = 0; i < 20; ++i) {
    s.c.jog(Elbow, 5.0f);
    for (int k = 0; k < 300; ++k) {
      s.stepMs();
      const float now = s.c.pulseUs(Elbow);
      if (now != last) { if (std::fabs(now - last) < smallest) smallest = std::fabs(now - last); last = now; }
    }
  }
  s.run(1500);
  check(smallest >= 39.9, "coarse: jogging in 5 us presses only ever sends jumps of 40 us or more");
  check(std::fabs(s.pos[Elbow] - 1600.0) < 45.0 && s.c.mode() == ModeHold, "coarse: the damaged servo follows the jumps");
  for (int i = 0; i < 4; ++i) { s.c.jog(Elbow, -25.0f); s.run(600); }
  s.run(1500);

  check(s.c.startFeedbackCal(), "coarse: feedback sweep starts");
  s.run(50);
  const bool calibrated = s.runUntilMode(ModeHold, 150000) && s.c.P.fbValid >= 0.5f;
  check(calibrated, "coarse: feedback calibration completes on the damaged servo");
  if (!calibrated) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); return; }
  check(std::fabs(s.c.P.fbSlope[Elbow] - cfg.fbSlope[Elbow]) < 0.12 * cfg.fbSlope[Elbow], "coarse: elbow feedback slope roughly recovered");
  s.run(2500);

  s.placeTargetAtPixel(16.4, 10.8);
  s.run(1200);
  const bool started = s.c.startProbe();
  check(started, "coarse: probe starts");
  if (!started) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); return; }
  s.run(50);
  const bool probed = s.runUntilMode(ModeHold, 90000) && s.c.P.probeCount == 1;
  check(probed, "coarse: probe completes on the damaged servo");
  if (!probed) { std::fprintf(stderr, "  last message: %s\n", s.c.message()); return; }
  s.run(1500);
  const float error = relativeError(s.c.P.probes[0].J, s.trueJacobian());
  if (verbose) std::printf("  coarse elbow: probe error %.2f, lag %.0f ms\n", static_cast<double>(error), static_cast<double>(s.c.P.servoLagMs));
  check(error < 0.45f, "coarse: probed response is usable (within 45%)");

  check(s.c.track(), "coarse: tracking starts");
  s.run(1500);
  smallest = 1.0e9;
  last = s.c.pulseUs(Elbow);
  const double offsets[6][2] = {{7.0, -4.0}, {-8.0, 3.0}, {5.0, 6.0}, {-4.0, -6.5}, {9.0, 1.0}, {-6.5, -5.0}};
  double worstRest = 0.0;
  bool all = true, still = true;
  int slowest = 0;
  for (int k = 0; k < 6; ++k) {
    s.placeTargetAtPixel(s.c.P.aimU + offsets[k][0], s.c.P.aimV + offsets[k][1]);
    bool moved = false, centred = false;
    int took = 0;
    for (int i = 0; i < 14000 && !centred; ++i) {
      s.stepMs();
      const float now = s.c.pulseUs(Elbow);
      if (now != last) { if (std::fabs(now - last) < smallest) smallest = std::fabs(now - last); last = now; }
      if (s.c.spot() == SpotMoving) moved = true;
      if (moved && s.c.spot() == SpotCentred && s.c.atRest()) { centred = true; took = i; }
    }
    if (!centred) all = false;
    if (took > slowest) slowest = took;
    s.run(2000);
    if (s.truePixelError() > worstRest) worstRest = s.truePixelError();
    const V2 parked = s.c.command();
    const float parkedOut = s.c.pulseUs(Elbow);
    s.run(3000);
    if (norm(s.c.command() - parked) > 0.01f || s.c.pulseUs(Elbow) != parkedOut) still = false;
  }
  if (verbose) std::printf("  coarse elbow: slowest %d ms, worst rest %.2f px, smallest elbow jump %.0f us\n", slowest, worstRest, smallest);
  check(all, "coarse: every offset ends centred");
  check(worstRest < s.c.P.zoneOut, "coarse: spot rests inside the (larger) centre zone");
  check(still, "coarse: no hunting once centred");
  check(smallest >= 39.9, "coarse: tracking only ever sends the elbow jumps of 40 us or more");
  check(s.c.mode() == ModeTrack, "coarse: the damaged servo's shortfall is not mistaken for a blocked joint");

  // A genuinely blocked elbow must still be caught.
  s.placeTargetAtPixel(s.c.P.aimU + 2.0, s.c.P.aimV - 9.0);
  s.blocked[Elbow] = true;
  double worstPush = 0.0;
  bool gaveUp = false;
  for (int i = 0; i < 12000 && !gaveUp; ++i) {
    s.stepMs();
    const double push = std::fabs(s.c.pulseUs(Elbow) - s.pos[Elbow]);
    if (push > worstPush) worstPush = push;
    gaveUp = s.c.mode() == ModeHold;
  }
  s.run(1500);
  if (verbose) std::printf("  coarse elbow: blocked -> %s (worst push %.0f us)\n", s.c.message(), worstPush);
  check(gaveUp && std::string(s.c.message()).find("Elbow stopped following") != std::string::npos,
        "coarse: a blocked elbow is still detected and backed off");
  s.blocked[Elbow] = false;

  // Factory reset returns to this variant's defaults, not the normal sketch's.
  s.c.relax();
  check(s.c.factoryReset() && s.c.P.elbowStepUs == 40.0f && s.c.P.zoneOut == 6.0f && s.c.P.probeCount == 0,
        "factory reset keeps the variant's own defaults");

  // A servo worse than the step was chosen for (it sometimes ignores a whole
  // 40 us jump). Results get rougher but nothing may fault, give up or hunt.
  PlantConfig worse = cfg;
  worse.stickStartUs[Elbow] = 34.0;
  worse.stickStopUs[Elbow] = 14.0;
  worse.seed = 9191u;
  Sim m(worse);
  m.c.setDefaults(variant);
  m.pressStart(); m.run(600);
  m.c.hold(); m.run(300);
  m.c.P.minUs[Base] = 1150.0f; m.c.P.maxUs[Base] = 1850.0f;
  m.c.P.minUs[Elbow] = 1200.0f; m.c.P.maxUs[Elbow] = 1800.0f;
  check(m.c.startFeedbackCal(), "marginal: sweep starts");
  m.run(50);
  const bool marginalCal = m.runUntilMode(ModeHold, 150000) && m.c.P.fbValid >= 0.5f;
  check(marginalCal, "marginal: calibration completes");
  if (!marginalCal) { std::fprintf(stderr, "  last message: %s\n", m.c.message()); return; }
  m.run(2500);
  m.placeTargetAtPixel(16.4, 10.8);
  m.run(1200);
  const bool marginalProbe = m.c.startProbe() && (m.run(50), m.runUntilMode(ModeHold, 90000)) && m.c.P.probeCount == 1;
  check(marginalProbe, "marginal: probe completes");
  if (!marginalProbe) { std::fprintf(stderr, "  last message: %s\n", m.c.message()); return; }
  m.run(1500);
  check(m.c.track(), "marginal: tracking starts");
  m.run(1500);
  bool marginalAll = true, marginalStill = true;
  double marginalRest = 0.0;
  for (int k = 0; k < 6; ++k) {
    m.placeTargetAtPixel(m.c.P.aimU + offsets[k][0], m.c.P.aimV + offsets[k][1]);
    bool moved = false, centred = false;
    for (int i = 0; i < 16000 && !centred; ++i) {
      m.stepMs();
      if (m.c.spot() == SpotMoving) moved = true;
      centred = moved && m.c.spot() == SpotCentred && m.c.atRest();
    }
    if (!centred) marginalAll = false;
    m.run(2000);
    if (m.truePixelError() > marginalRest) marginalRest = m.truePixelError();
    const float parkedOut = m.c.pulseUs(Elbow);
    m.run(3000);
    if (m.c.pulseUs(Elbow) != parkedOut) marginalStill = false;
  }
  if (verbose) std::printf("  marginal elbow: worst rest %.2f px, last message: %s\n", marginalRest, m.c.message());
  check(m.c.mode() == ModeTrack, "marginal: still tracking, nothing faulted or gave up");
  check(marginalAll && marginalStill, "marginal: every offset settles and stays still");
  check(marginalRest < m.c.P.zoneOut + 1.5, "marginal: rests in or just outside the centre zone");
}

static void testParams() {
  Params p = defaultParams();
  const uint32_t sum = checksum(p);
  Params garbage;
  std::memset(&garbage, 0xff, sizeof garbage);  // erased flash: every float is NaN
  sanitize(garbage);
  check(garbage.probeCount == 0 && garbage.fbValid == 0.0f, "erased flash yields an uncalibrated state");
  check(std::fabs(garbage.speed - p.speed) < 1e-3f && std::fabs(garbage.minUs[Base] - p.minUs[Base]) < 1e-3f, "erased flash falls back to defaults");
  Controller c;
  check(c.setParam("speed", 99999.0f) && c.P.speed <= 600.0f, "slider values are clamped");
  check(c.setParam("zoneOut", 1.0f) && c.P.zoneIn < c.P.zoneOut, "inner zone always stays inside the rest zone");
  check(!c.setParam("nonsense", 1.0f) && !c.setParam("speed", NAN), "unknown or non-finite settings refused");
  check(c.dirty(), "changes are flagged for saving");
  check(checksum(c.P) != sum, "checksum follows the contents");
  check(!c.jog(Base, 10.0f) && !c.setLimitHere(Base, true) && !c.startProbe() && !c.startFeedbackCal(),
        "motion commands refused while the servos are not driven");
}

int main(int argc, char** argv) {
  verbose = argc > 1 && std::string(argv[1]) == "--stats";
  testDetector();
  testGate();
  testProbeTable();
  testParams();
  testEndOfTravelProtection();
  testCoarseElbow();
  testCommissioningAndTracking();
  testVariants();
  testWrongCalibrationStillConverges();
  std::printf("arm_tracker: %d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
