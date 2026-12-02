// Board V4 (ESP32-S3) fume-hood arm, PRE-TUNED build: flash it, plug into the
// 15 V wall charger, release the E-stop, press START. No limits to jog, no
// sweep, no probe. The arm keeps the soldering iron's hot spot centred under
// the thermal camera.
//
// How it knows what to do: the numbers below describe the arm as built (two
// 34 cm links turning about vertical axes, camera at the end looking down),
// and the firmware works out from that geometry how each servo moves the hot
// spot in the image.
//
// What it checks for itself: which way round the camera and servos are bolted
// on. The first time it sees a hot spot it hops each joint a degree or two
// (STATUS LED blinking fast, about 5 s, hold the iron still), sees which way
// the spot went, corrects the guesses marked [checked] below, and remembers
// the answer in flash. So a wrong guess there costs a few seconds, not a
// re-flash. Hold START for 3 s to make it check again (camera remounted).
//
// FIRST START: the servos jump straight to the park pose, because nothing has
// told the board where the arm is yet. Park is base at BASE_CENTRE_US and the
// elbow in the middle of its bend range. Put the arm near that by hand first
// and keep clear. After that, START resumes from wherever the arm last
// stopped, so it only jumps if someone moved the arm by hand in between.
//
// Optional live view and overrides: join Wi-Fi "FumeArm" (password in
// ../arm_tracker/arm_tracker_firmware.h) and open http://192.168.4.1
//
// Arduino IDE settings: ESP32S3 Dev Module, USB CDC On Boot: Enabled,
// Flash Size: 16MB, Partition: 16M Flash (3MB APP/9.9MB FATFS), PSRAM: Disabled.
// Libraries: Adafruit MLX90640 and Adafruit BusIO. ESP32 core 3.x.
// Keep this sketch folder next to the arm_tracker folder: it uses its files.
// Changing any number below and re-flashing starts again from these numbers
// (anything remembered or changed on the page is dropped).

// ------------------------------------------------------------- the arm
static const float UPPER_ARM_MM = 340.0f;  // base axis to elbow axis
static const float FOREARM_MM = 340.0f;    // elbow axis to the thermal camera

// ------------------------------------- shoulder: servo 2 (J9), upright
static const float BASE_CENTRE_US = 1360.0f;  // pulse with the arm pointing straight out (measured)
static const float BASE_SWING_DEG = 100.0f;   // each way from there. Clipped to what the servo can do
                                              // without leaning on its own end stops (560-2440 us),
                                              // where it can stall and overheat.
static const int BASE_DIRECTION = +1;         // [checked] +1: a longer pulse turns the arm
                                              // counter-clockwise seen from above

// ------------------------------------ elbow: servo 1 (J8), upside down
// The elbow has to stay on ONE side of straight: at dead straight the two
// joints move the camera along the same line and the arm cannot be steered,
// and past it everything is mirrored. Bend is measured from straight (0).
static const float ELBOW_STRAIGHT_US = 1589.0f;  // pulse at which the arm is dead straight (measured)
static const int ELBOW_BEND_SIDE = +1;           // +1: work at pulses above that, -1: below.
                                                 // (Picks whether the arm bends left or right.)
static const float ELBOW_MIN_BEND_DEG = 25.0f;   // closest to straight it may go
static const float ELBOW_MAX_BEND_DEG = 85.0f;   // most folded. With straight at 1500 us the servo
                                                 // runs out at 90. If straight is nearer one end of
                                                 // the servo's travel, this can go up to about 120.
static const int ELBOW_DIRECTION = -1;           // [checked] turning sense, same convention as the base

// ----------------------------------------- thermal camera (MLX90640)
static const float CAMERA_HEIGHT_MM = 180.0f;  // [checked, roughly] lens above the iron's tip
static const float CAMERA_FOV_DEG = 55.0f;     // 55 for the narrow lens, 110 for the wide one
// Which edge of the raw thermal image faces the far end of the forearm (away
// from the elbow): 0 = right, 90 = bottom, 180 = left, 270 = top.
static const int CAMERA_ROTATION_DEG = 90;     // [checked]
static const bool CAMERA_MIRROR = false;       // [checked] true if the image is flipped
static const float AIM_COLUMN = 15.5f;         // where in the 32 x 24 image the iron should sit
static const float AIM_ROW = 11.5f;            // (15.5, 11.5 is the centre)

// ------------------------------------------------------- safety nets
static const bool SELF_CHECK = true;        // false = trust the [checked] values exactly as written
static const bool REQUIRE_FEEDBACK = true;  // never drive a servo whose feedback wire (J11/J12) reads
                                            // nothing: that voltage is how a stalled servo is caught

// --------------------------- behaviour (all adjustable live on the page)
static const float HOT_SPOT_MIN_C = 70.0f;   // hottest pixel must beat this to count as the iron
static const float REST_ZONE_PX = 3.0f;      // arm stays still while the spot is this close to the aim
static const float RECENTRE_PX = 1.8f;       // a move that lands the spot within this is good enough
static const float MAX_SPEED_US_S = 800.0f;  // top joint speed: 100 us/s is 9 degrees per second
static const float ACCEL_US_S2 = 1800.0f;    // how hard it speeds up and brakes. Lower = gentler.

#define ARM_TRACKER_PRETUNED 1
#ifndef ARM_TRACKER_HOST_TEST  // the PC simulation reads the numbers above and stops here
#include "../arm_tracker/arm_tracker_firmware.h"
#endif
