# Software validation - November 2, 2026

Base repository: `Yubowu25/ece445git`, `main` at `10d4e83`.

## Results

- **2,071 C++ detection/kinematics checks passed**, including synthetic rejection
  cases and 676 workspace points for IK/FK/PWM consistency.
- **1,200 C++ controller checks passed**, including arming gates, exact 250/500 ms
  watchdog boundaries, clock wrap, explicit HOLD restart, interlocks, invalid
  input rejection, workspace bounds, normal joint speed/acceleration limits, and
  measured-pose geometry kept separate from the command integrator.
- **340 C++ feedback checks passed** for per-joint ADC-node calibration, both
  voltage directions, invalid values, freshness, wraparound, and pose mismatch.
- **141 actual-firmware host checks passed** with explicit Arduino/ADC/FreeRTOS
  test doubles: single-joint commissioning, timeout, NC stop, calibration, measured
  diagnostics, arming, feedback faults, and synthetic-source PWM prohibition.
  These execute the firmware functions; they do not reproduce electrical behavior
  or prove real FreeRTOS scheduling and physical timings.
- **3,752 total C++ checks passed** with no failures.
- **41 Python tests passed** for viewer parsing, serial command forwarding,
  replay, and affine calibration.
- **ESP32-C6 firmware compiled successfully**: 387,082 bytes flash (11%) and
  55,128 bytes static RAM (16%), using the repository's USB CDC / 8 MB configuration.
- Viewer HTTP/SSE smoke test and embedded JavaScript syntax check passed.
  A headless Chrome replay check rendered the page, confirmed target/commanded
  angles and PWM-off labels, and produced zero browser errors. Synthetic UI
  fixtures additionally checked measured angles, stale-feedback rejection and
  BENCH labeling. The screenshot
  is available at `.build/viewer-preview.png` in the prepared test package.
- The real C++ simulator produced 100 thermal frames and 100 valid protocol
  packets: 97 single-target detections and 3 ambiguous frames. Static residual
  was 2.931 mm, and final moving-target residual was 2.750 mm. These are
  synthetic results, not measurements of the physical arm.

The separate detector/controller regression case used 43 thermal images over
300 motion updates and ended with 2.564 mm residual. Another ideal-feedback
controller case ended at 2.893 mm.

## Reproduce

```text
python tests/run_tests.py --simulate
```

C++ tests compile with warnings treated as errors. The verification host used
MSVC 19.44. Firmware compilation used Arduino CLI 1.5.1, Espressif core 3.3.2,
Adafruit MLX90640 1.1.2, and Adafruit BusIO 1.17.4.

## Still requires hardware

No camera, C6 board, servos, physical E-stop, or assembled arm was connected for
these checks. Nothing was flashed. Pixel axes, working-tip offset, height,
reflection/occlusion behavior, servo zero/direction, loaded positioning, current,
PWM timing, camera rate, stop timing, and full tracking performance remain to be
measured. The actual FS5115M-FB servos support analog feedback, but the proposed
divider/filter, per-joint voltage calibration, noise, linearity, supply dependence,
and real measured-angle accuracy still require bench validation. The older
HPS-4518SG torque assumptions do not apply to these lower-torque servos.
