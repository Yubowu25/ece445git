# 2026-11-02

- Added thermal tip tracking software for the ESP32-C6 and MLX90640 camera, including hot-region detection, pixel-to-millimeter calibration, and two-link arm motion calculations: `thermal_cam/`.
- Added support for FS5115M-FB analog position feedback, with separate calibration for each servo and checks for invalid feedback, target loss, and the stop input.
- Added software tests and a hardware-free simulation to check detection, motion control, and the browser viewer before testing on the bench.

# 2026-11-03

- Flashed the tracking firmware and tested the live thermal camera feed. Fixed a USB streaming issue that caused the viewer to freeze; verified continuous streaming at approximately 8 fps during a 90-second test.
- Tested a detached servo on GPIO19 with fixed PWM commands, then connected thermal target position to servo movement for a bench demo.
- Expanded the demo to two detached servos: GPIO19 follows left/right target movement and GPIO18 follows up/down. Commands use a 500–2500 microsecond range with gradual movement; target loss disables both PWM outputs.
- Tested disabling edge rejection so hot regions touching the image border can remain tracking targets during the demo. This uses the visible hot-region center and does not establish accurate working-tip position near the edges.
- Added a portable demo script and setup instructions for running the same demonstration on another computer: `thermal_cam/tip_servo_demo.py` and `thermal_cam/MOTOR_DEMO.md`. The demo runs for five minutes and can be stopped from the terminal.
- Ran the software checks successfully. The motor demo uses direct image-to-servo commands; calibrated feedback and positioning of the assembled arm still need to be tested.
