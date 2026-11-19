# Board V4 thermal servo tracker

Open `thermal_servo_tracker.ino` from this checkout in Arduino IDE. For Board V4's N16 module, match the flashed PCB demo settings: **ESP32S3 Dev Module**, **Hardware CDC and JTAG**, **USB CDC On Boot Enabled**, **UART0 / Hardware CDC** upload mode, **16 MB** flash, **16M Flash (3MB APP/9.9MB FATFS)** partition, and **PSRAM Disabled**. Keep **Erase All Flash Before Sketch Upload Disabled** to retain saved calibration. Use Espressif Arduino core 3.3.12, Adafruit MLX90640, and Adafruit BusIO. Open Serial Monitor at **115200 baud** with **Newline**. Keep the sketch in this checkout so it can use the shared Board V4 pin map and thermal detector.

The sketch uses Board V4's camera on GPIO1/2, upright base servo **2** on GPIO5, and inverted elbow servo **1** on GPIO4. Use a 15 V / 3 A USB-PD source for servo power. Commissioning also needs serial access. If the PD source occupies the USB port, build with **USB CDC On Boot Disabled** and use a 3.3 V logic USB-to-UART adapter on J10. Connect adapter GND to pin 1, RX to pin 3, and TX to pin 4. Leave pin 2 disconnected and power the board from USB-PD.

`status` prints sensed USB and servo rail voltages, the raw thermal centroid, PWM commands, and feedback ADC readings in base/elbow order. The feedback readings are diagnostic. The thermal image closes the position loop.

With valid 15 V USB-PD, **TP4 (`6V_RAW`)** should read about 6 V as soon as the firmware boots, including before calibration and with the E-stop open. `status` reports `buck=1` when firmware releases the buck clamp and `pg=1` when the converter reports power good. The motor LED and `motor` reading reflect the switched servo rail, which comes on only after the relay closes. `stop` removes PWM and relay permission while leaving the raw rail available for measurement.

## Check the camera with motors off

Ordinary USB power is sufficient for this check. With USB disconnected, match each wire by label. On Board V4, the square pad of camera header J4 is pin 1. Pins 1–4 are **GND, 3.3 V, SDA, SCL**. The sensor should respond at I²C address `0x33`.

- `camera=streaming` means frames are arriving. `no_target` is expected in a cold scene. A single visible hot tip should yield `valid` and changing `uv`.
- `camera=probe_failed cam_err=2` means the sensor did not acknowledge `0x33`. Check camera power and pin order. `cam_err=5` means the bus timed out. Check for stuck lines or shorts. The firmware retries the probe every half second.
- `camera=init_failed` means the sensor answered but initialization failed. Reseat the cable with power off, then reset. `waiting_for_frame`, `frame_stalled`, `read_failed`, and `incomplete_frame` point to acquisition after sensor initialization.

## First run

1. With links unloaded, verify the physical E-stop, servo directions, and the PWM values for a bent park pose. Determine collision-free pulse limits for **both joints together** with the arm installed. The initial pulses are applied when the relay closes. Before enabling the assembled arm, put it at the verified park pose and keep the E-stop within reach.
2. With outputs off, send `limits BASE_MIN BASE_MAX ELBOW_MIN ELBOW_MAX` using the verified limits in microseconds. Then send `enable BASE_PARK ELBOW_PARK`, with both pulses matching the parked arm. Release E-stop and hold physical **Start** until `MANUAL` appears. If needed, `jog BASE_US ELBOW_US` adjusts the pose by up to 20 µs per joint per command.
3. Put a stationary heated tip **directly below the hood center** at its usual working height. Send `learn` and leave the iron fixed. The sketch measures the raw target pixel there, probes each joint at ±12 µs, and returns to the starting pulses. Successful learning prints the goal and both columns of the image Jacobian. A weak or inconsistent response calls for a bent pose, a steadier target, or checking that both joints move during the probes.
4. Send `track`, then move the tip a small distance and pause. The reported `uv` should return toward the taught pixel. Check both directions, that `stop` and the physical E-stop shut down motion, and that removing or obscuring the tip stops automatic tracking. `hold` returns to the current pose in `MANUAL`. `stop` disables PWM and relay permission.
5. After validating, mark the physical park pose, then send `stop` and `save`. The limits, home pulses, desired pixel and Jacobian are stored in onboard flash. A successful save prints `Calibration and travel saved.`

## Charger-only operation after commissioning

1. Park the arm at the marked pose and connect the 15 V USB-PD supply. The board boots with the PWM outputs and motor relay off. Release the E-stop and put one hot tip near the hood at working height.
2. The **STATUS** LED gives a short blink once per second while waiting for calibration, power, E-stop release, or a valid target. It blinks twice per second once a saved calibration, sufficient power, and fresh target are available and **START** has been released. The relay permit follows the flashed demo sequence: release START, then make a fresh debounced press and wait for relay confirmation. Press and hold **START** until STATUS turns solid. This applies the saved park pulses and starts tracking without serial commands.
3. An E-stop, target loss, or power fault stops tracking. To restart, return to the marked pose, clear the fault, and release and press **START** again. Holding START through power-up or target loss cannot restart the arm. A serial `stop` disables standalone starting until reset, so you can use the manual commissioning commands again.

## What it learns

The controller adds a small, coupled correction to the **previous** pulse pair using each fresh, settled frame. Inside the 0.65-pixel deadband it holds that pair. The probe movements measure the effects of both joints in raw image coordinates, including the camera mount orientation, servo direction, and local leverage of the 340 mm links.

One calibration covers a neighborhood around the taught pose. Automatic travel is bounded by the entered limits and ±60 µs per joint from the taught pulses. `limited=yes` means the requested correction hit that envelope. Relearn for a different arm pose, camera mount, or working height. The detector uses a hot-region centroid, so verify physical tip alignment if the iron's orientation changes.
