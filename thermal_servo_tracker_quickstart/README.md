# Board V4 charger-only tracker

Open `thermal_servo_tracker_quickstart.ino` in Arduino IDE. Use the [same ESP32-S3 upload settings as the tracker](../thermal_servo_tracker/README.md), including 16 MB flash and the 16M Flash (3MB APP/9.9MB FATFS) partition on the N16 board. Keep both sketch folders in this checkout. Upload with motor power disabled, then switch from laptop USB to the 45 W charger that negotiates 15 V.

## First time only

1. Verify that **1500 µs on both servos** corresponds to a safe, bent park pose on your arm and that **1460–1540 µs** on both joints stays clear. Match the arm to that pose with motor power off. Use the two constants in the `.ino` if your verified park is different. The first START applies those park pulses.
2. Release the E-stop. Place one stationary hot tip **directly under the hood center** at its working height. When **STATUS blinks twice per second**, press and hold physical **START** until STATUS blinks rapidly. Keep the iron still while the tracker makes small movements and returns to park.
3. When teaching finishes, the motor LED goes out as the board saves calibration. Release START and wait for the twice-per-second blink to return. Press START again, then move the tip a small distance to check tracking. STATUS stays solid while tracking.

On later power-ups, park the arm, put a hot tip in view, and press START once when STATUS blinks twice per second. A single brief blink each second means the board is waiting. E-stop or target loss drops servo power. Return to park and make a fresh START press to resume.

If the next START gives the rapid teaching blink again, the first teach did not save. Check that the iron stays still and in view during all probe moves and that the arm is bent at park.

The probes measure the installed base servo 2, inverted elbow servo 1, and connector-out camera together, including the local response of the 340 mm links. The firmware stores this sketch's calibration under its own flash key. Changing its park preset requires a new teach. Use the [serial tracker](../thermal_servo_tracker/README.md) for independently measured per-joint limits or a different operating area.
