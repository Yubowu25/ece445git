// Board V4 fume-hood arm, STOPGAP build for a heat-damaged elbow servo (servo 1)
// that ignores small commands and only moves when told to jump.
//
// Same firmware, page and procedure as ../arm_tracker (see its README.md), with
// one difference: the elbow's pulse is only ever changed in jumps of at least
// ELBOW_STEP microseconds. Small corrections are saved up until they amount to
// a whole jump. The base servo is driven smoothly as normal.
//
// What to expect: the elbow moves in visible lurches (40 us is about 3.6 degrees,
// roughly 2 cm at the hood), and the hot spot can rest up to about one jump away
// from the aim point, so the centre zone starts larger (6 px).
//
// The step is also a slider on the page (Tuning > Damaged elbow servo). Use the
// smallest value the servo reliably answers. This build keeps its own saved
// settings, separate from the normal sketch.
//
// Keep this sketch folder next to the arm_tracker folder: it uses its files.
// Arduino IDE settings are the same as for arm_tracker.ino.
#define ARM_TRACKER_ELBOW_STEP_US 40
#include "../arm_tracker/arm_tracker_firmware.h"
