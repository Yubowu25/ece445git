#ifndef ARM_TRACKER_PRETUNED_SKETCH_H
#define ARM_TRACKER_PRETUNED_SKETCH_H

// Include after the constants at the top of arm_tracker_pretuned.ino. Turns
// them into the controller's configuration. Shared by the firmware and by
// tests/test_arm_tracker_pretuned.cpp, so the simulation runs with exactly the
// numbers that get flashed.

#include "pretuned_core.h"

static inline armtracker::PretunedConfig sketchPretunedConfig() {
  return armtracker::makePretunedConfig(UPPER_ARM_MM, FOREARM_MM, BASE_CENTRE_US, BASE_SWING_DEG, BASE_DIRECTION,
                                        ELBOW_STRAIGHT_US, ELBOW_BEND_SIDE, ELBOW_MIN_BEND_DEG, ELBOW_MAX_BEND_DEG,
                                        ELBOW_DIRECTION, CAMERA_HEIGHT_MM, CAMERA_FOV_DEG, CAMERA_ROTATION_DEG,
                                        CAMERA_MIRROR, SELF_CHECK, REQUIRE_FEEDBACK);
}

// The sketch's behaviour constants on top of the shared defaults.
static inline armtracker::Params sketchPretunedTuning() {
  armtracker::Params p = armtracker::defaultParams();
  p.minTempC = HOT_SPOT_MIN_C;
  p.zoneOut = REST_ZONE_PX;
  p.zoneIn = RECENTRE_PX;
  p.speed = MAX_SPEED_US_S;
  p.accel = ACCEL_US_S2;
  p.aimU = AIM_COLUMN;
  p.aimV = AIM_ROW;
  return p;
}

// Changes whenever any constant in the sketch changes.
static inline uint32_t sketchPretunedHash() {
  const armtracker::PretunedConfig config = sketchPretunedConfig();
  const armtracker::Params tuning = sketchPretunedTuning();
  uint32_t hash = armtracker::hashBytes(&config, sizeof config, 2166136261u);
  hash = armtracker::hashBytes(&tuning, sizeof tuning, hash);
  return hash ? hash : 1u;
}

#endif  // ARM_TRACKER_PRETUNED_SKETCH_H
