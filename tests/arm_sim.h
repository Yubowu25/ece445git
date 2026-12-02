#ifndef ARM_SIM_H
#define ARM_SIM_H

// Simulated Board V4 arm shared by the arm_tracker tests: two links, lagging
// servos with deadband and analog feedback, and a thermal camera on the
// forearm that delivers old frames. Generic over the controller class so the
// normal and the pre-tuned controller run against the same plant.
#include "../arm_tracker/tracker_core.h"

#include <cmath>
#include <cstdint>

using namespace armtracker;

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

template <class ControllerT>
struct SimT {
  PlantConfig cfg;
  ControllerT c;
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

  explicit SimT(const PlantConfig& config) : cfg(config) {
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

#endif  // ARM_SIM_H
