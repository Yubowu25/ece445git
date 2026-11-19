// Board V4 (ESP32-S3) fume-hood arm: keeps the soldering iron's hot spot centred
// under the thermal camera. Tuned live from a phone or laptop over the board's
// own Wi-Fi, so nothing has to be plugged into USB or J10 while the motors run.
//
//   1. Flash over USB from the laptop.
//   2. Move the USB-C cable to the 15 V wall charger.
//   3. Join Wi-Fi "FumeArm" (password in arm_tracker_firmware.h) and open http://192.168.4.1
//   4. Follow README.md.
//
// Arduino IDE settings: ESP32S3 Dev Module, USB CDC On Boot: Enabled,
// Flash Size: 16MB, Partition: 16M Flash (3MB APP/9.9MB FATFS), PSRAM: Disabled,
// Erase All Flash Before Sketch Upload: Disabled (keeps your calibration).
// Libraries: Adafruit MLX90640 and Adafruit BusIO. ESP32 core 3.x.
//
// This is the normal build, for two healthy servos. If the elbow servo is
// damaged and only answers large commands, flash
// ../arm_tracker_coarse_elbow/arm_tracker_coarse_elbow.ino instead.
#include "arm_tracker_firmware.h"
