# ece445git

Automatic solder-fume extractor positioning project (Team 12).

For step-by-step operating instructions, start with the [quick-start guide](thermal_cam/QUICKSTART.md).

The [thermal camera and tracking test package](thermal_cam/README.md) targets the
ESP32-C6-DevKitC-1 prototype in this repository. It includes thermal localization,
two-link inverse kinematics, gated servo PWM, a browser viewer, and hardware-free
simulation. The actual servos are **FEETECH FS5115M-FB with analog position
feedback**. Their fourth green wires feed protected/scaled ADC inputs; measured
joint angles require a separate two-point calibration for each installed servo.
Commanded, measured, and target angles remain distinct.

Start with `python tests/run_tests.py --simulate`, then follow the camera and
servo bench procedure in the linked README. It includes unloaded `bench` commands
for initial feedback calibration. The older design document's HPS-4518SG torque
analysis must be redone for the FS5115M-FB; physical performance is not yet tested.
