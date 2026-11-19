# Mainboard v4 update

For standalone wall-powered board testing, use
[pcb_board_test](../pcb_board_test/README.md). Physical START and E-stop are
required; this is separate from the unfinished assembled-arm controller.

For the ESP32-S3 PCB, start with [PCB_S3.md](PCB_S3.md). Builds now default to
S3/UART; use `BOARD=c6` (PowerShell `-Board c6`) for the older prototype below.
The host motor demo no longer has a five-minute limit.

# Thermal tip tracking: ESP32-C6 bench prototype

For a short operating procedure, start with [QUICKSTART.md](QUICKSTART.md).
For the detached two-servo image-following demo, see [MOTOR_DEMO.md](MOTOR_DEMO.md).

This extends the repository's ESP32-C6-DevKitC-1 + MLX90640 camera streamer.
Detection, inverse kinematics, and tracking run on the C6; the PC displays and
records results. It does not require a PC to run the motion supervisor.

The three tasks are implemented as follows:

1. **Locate the thermal tip:** segment hot regions, reject ambiguous/clipped
   images, and convert the selected region's weighted centroid to a calibrated
   working-tip offset in millimeters relative to the hood center.
2. **Move the hood center over the tip:** rotate the relative error into bench
   coordinates, update a bounded motion request, solve two-link inverse
   kinematics, and send calibrated-by-assembly nominal PWM commands.
3. **Read joint feedback:** the actual **FEETECH FS5115M-FB** servos expose
   analog output-position feedback through a fourth green wire. The C6 samples
   scaled feedback at GPIO0/GPIO1 and reports ADC millivolts. Measured joint
   angles become available after separate two-point calibrations. Target angles,
   commanded angles, measured angles, and commanded PWM are different values.

This is a testable prototype, not a claim of verified physical tracking accuracy.
See [validation results](TEST_RESULTS.md) for what was checked without hardware.

## Try it today with no camera or board

From the repository root, use Python 3.11+ and an installed C++ compiler:

```powershell
python tests/run_tests.py --simulate
python thermal_cam/view.py --replay .build/simulation.txt --replay-fps 7.142857 --replay-loop
```

Open <http://127.0.0.1:8640/>. The replay comes from the **actual C++ detector and
controller** operating on synthetic thermal images. It shows convergence, a
second hot object causing HOLD, and explicit virtual restart. Physical PWM is off.

On Windows the test runner finds Visual Studio C++ Build Tools. On Linux/macOS it
uses `c++`, or the compiler specified by `CXX`. If no compiler is available,
`python thermal_cam/view.py --demo` previews the display with synthetic fixtures;
that display-only mode does not exercise the C++ algorithms.

## Wiring for the C6 prototype

| Connection | ESP32-C6-DevKitC-1 pin |
| --- | --- |
| MLX90640 SDA | GPIO23 (existing repo wiring) |
| MLX90640 SCL | GPIO22 (existing repo wiring) |
| MLX90640 VCC / GND | 3V3 / GND |
| Shoulder servo PWM | GPIO18 (**new bench assignment**) |
| Elbow servo PWM | GPIO19 (**new bench assignment**) |
| Shoulder green feedback wire | Divider/filter below, then GPIO0 / ADC1_CH0 |
| Elbow green feedback wire | Separate divider/filter, then GPIO1 / ADC1_CH1 |
| Normally closed stop sense | GPIO20 to GND when healthy |
| Servo grounds | Common with C6 GND |

GPIO0/1/18/19/20 are bench assignments, not a statement about the custom PCB routing.
The PCB and CAD files are unchanged. Use the board's native USB connector, as in
the original camera setup. [Espressif pin/header documentation](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32c6/esp32-c6-devkitc-1/user_guide.html#header-block).

Power the servos from a suitable external **regulated 5 V** supply with common
ground and a physical stop that interrupts motor power. FS5115M-FB operating
voltage is 4.8–6 V. Size the supply and wiring for both servos: Pololu reports
current bursts above 3 A **per servo at 6 V**. Do not power them from the C6's 3V3
pin or assume the original 3 A USB budget can supply both. The GPIO20 input is a
**stop sense only**; firmware and PWM shutdown do not
replace a hardware power cutoff. An open or disconnected sense input prevents
physical arming. `stop` disables PWM but cannot remove supply power or guarantee
that a hobby servo releases its last position command.

Pololu identifies the fourth green wire as the feedback-potentiometer output,
with approximately 180° travel over 500–2500 microsecond commands. Its feedback
modification is distinct from the ordinary three-wire servo.
[Pololu FS5115M-FB description](https://www.pololu.com/product/3443).
The [FEETECH-authored FS5115M-FB specification](https://www.gotronic.fr/pj2-fs5115m-fb-specs-3236.pdf)
provides example feedback voltages, not a calibration for your installed servos,
supply, divider, or horn reference. Do not copy those voltages as measured data.

### Feedback input circuit: build and verify before connection

Use one separate circuit per green wire. This is a conservative **bench candidate**,
not a tested PCB design:

```text
servo green ---- 330 kohm ----+---- GPIO0 (shoulder) or GPIO1 (elbow)
                             |
                             +---- 100 kohm ---- common GND
                             |
                             +---- 100 nF ------ common GND
```

Use 1% resistors, put the 100 nF capacitor near the ADC pin, and keep servo-current
returns out of the feedback ground path. The nominal divider ratio is 100/430:
a 6 V input produces approximately 1.40 V at the ADC. The firmware uses 11 dB
attenuation; this circuit deliberately keeps the normal ADC voltage below 2 V.
GPIO0/GPIO1 are C6 ADC channels, and Espressif recommends 0.1 microfarad filtering.
The current C6 documentation lists attenuation-dependent ranges and batch-specific
accuracy; an ADC range is not permission to apply servo power to a GPIO.
[Espressif C6 ADC guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32c6/schematic-checklist.html#adc).

With the ADC lead disconnected, use a meter to verify wiring, common ground, and
the divided voltage across the intended travel. Then connect the ADC. Never wire
the green lead directly to GPIO0/1 or connect a servo power lead to an ADC input.
Power the C6 before enabling servo power; remove servo power before unplugging
the C6. Feedback is not trustworthy when servo power is absent.

The divider loads the feedback output by about 430 kohm. Its nominal filter time
constant is 7.7 ms; allow at least 50 ms after a settled pose/power change before
capturing calibration readings. Calibrate with the complete circuit attached and
the 5 V supply stable. Check intermediate angles for loading, noise, and
nonlinearity. A properly designed buffered input may be needed if these checks
fail. Eight ADC samples every 20 ms reduce noise; they do not establish angular
accuracy or prove that servo power is present.

The older HPS-4518SG torque calculations do not apply to these servos. The FEETECH
sheet lists 14 kg-cm at 4.8 V and 15.5 kg-cm at 6 V, considerably below the old
servo's stated torque. Recheck the loaded arm, hood/hose drag, heating, and power
budget. Start commissioning with unloaded mechanisms and removed link horns.

The camera stays at the existing 1 MHz I2C setting for this short-cable bench rig.
The PDF's long-cable 400 kHz setup is different: do not assume the current frame
rate will carry over to it. Measure actual complete-image rate on your hardware.

## Build and flash tomorrow

Tested versions: Arduino CLI 1.5.1, Espressif Arduino core 3.3.2, Adafruit MLX90640
1.1.2, and Adafruit BusIO 1.17.4. Install the tools and libraries once:

```text
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.2 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli lib install --no-deps "Adafruit BusIO@1.17.4" "Adafruit MLX90640@1.1.2"
```

With servo power disconnected, build from the repository root:

```powershell
.\thermal_cam\build.ps1
arduino-cli board list
.\thermal_cam\build.ps1 -Upload -Port COM5
```

Replace COM5 with the actual board port. Compilation alone does not flash a board.
On Linux, run `make build` / `make flash PORT=/dev/ttyACM0` in `thermal_cam`.
The board configuration retains the repo's USB CDC and 8 MB flash settings.

## Camera and software test, with motor power disconnected

Install `pyserial` for the real serial connection (`python -m pip install
pyserial`), or use the existing `uv run` workflow. From the root:

```powershell
python thermal_cam/view.py --port COM5 --console --record .build/bench-session.txt
```

The viewer and command console share one serial connection. Do not simultaneously
open Arduino Serial Monitor on that port. Browser controls are read-only; commands
are typed in the same terminal running the viewer. Use one command per line.

First, you can test the firmware with no camera:

```text
source sim
sim tip 20 12
```

Wait at least half a second for three valid frames, then enter `dryrun`. The virtual
arm should move and the simulated image error should shrink. No physical PWM is
allowed for a synthetic source. Try `sim none`, `sim two`, or `sim edge` to check
HOLD/rejection behavior. After a valid target returns, `dryrun` is an explicit
restart. `sim move` supplies a slowly moving virtual target.

Then enter:

```text
stop
source real
park
stream on
```

Put the heated iron in the central camera region and check that the cyan marker
follows the selected hot region. Keep the iron orientation fixed for these first
tests. A single hottest pixel is not automatically the working tip: the hot shaft,
reflections, and other hot objects can bias the estimate. Blank, clipped, ambiguous,
nonfinite, and oversized regions are rejected. These cases must not cause a jump
to another target.

The viewer mirrors the image for display; all logged `u,v` values and calibration
inputs use **raw, unmirrored coordinates**. The white cross marks image center;
calibration accounts for the actual hood-axis offset. The cyan marker remains the
thermal centroid, while `ex_mm,ey_mm` include the fitted working-tip offset.

## Calibrate before enabling servo motion

Nominal field-of-view scales are preview values, and boot always marks them
unconfirmed. `calibrate` is an operator confirmation, not an automatic fit.

With the hood stationary and sensor height fixed, measure at least six
noncollinear positions (a 3 by 3 grid across +/-20 mm is a useful first set).
For each, record the raw centroid `u,v` and the actual working tip's displacement
from the hood center. Express `x_mm` along link 2 and `y_mm` to its left in the
top view. Save these columns in a CSV:

```csv
u,v,x_mm,y_mm
```

Populate the file with your measurements; no supplied simulated numbers are a
substitute for calibration. Keep the iron orientation and working height fixed.
Fit the map and evaluate **separately collected** check points:

```powershell
python thermal_cam/calibrate.py --samples measured-fit.csv --check measured-check.csv
```

Apply the printed `map A B C D OX OY` command manually in the console. For this
link-2 coordinate convention, apply `yaw 0` as a separate command. The `yaw` value
is a camera-axis mounting offset, not the current arm angle. The controller adds
the changing link orientation `q1+q2` when converting relative errors to the bench.

Check the displayed error against known tip positions in both directions. The
mapping includes a fixed centroid-to-tip offset; changing iron orientation may
invalidate it. Refit after moving the camera bracket or changing working height.
An orientation-independent endpoint detector needs real camera data beyond this
initial fixed-orientation prototype.

Also verify link lengths, servo direction, horn assembly offsets, and pulse
mapping **with the mechanism unloaded before coupled tracking**. The nominal
geometry is two 250 mm links, positive elbow branch:

```text
x = 250*cos(q1) + 250*cos(q1+q2)
y = 250*sin(q1) + 250*sin(q1+q2)
q2 = acos((x*x + y*y - 250*250 - 250*250)/(2*250*250))
q1 = atan2(y,x) - atan2(250*sin(q2),250+250*cos(q2))
servo1_deg = q1_deg + 150
servo2_deg = q2_deg - 20
pulse_us = 500 + (2000/180)*servo_deg
```

Those assembly offsets and pulse endpoints come from the design, not measured
servo calibration. Update `servoPulses()` in `tracking_core.h` and re-run the tests if
your assembly/calibration differs. Never change a sign to make an image look right
without checking the resulting physical motion direction.

### Calibrate both installed servo feedback channels

Initial feedback calibration uses an explicit unloaded commissioning mode; it
does not require a working thermal target or already-calibrated feedback.
Remove the link horns or otherwise unload and isolate the mechanism before using
it. Keep hands clear, arrange the hardware power cutoff, verify the NC stop input,
and maintain the normal 5 V supply. Do not force or back-drive a powered servo.

Start with the real source and command only one joint at a time:

```text
stop
source real
bench shoulder 1500
```

`bench shoulder PULSE_US` / `bench elbow PULSE_US` accept **1000–2000 microseconds
only**, require a healthy NC stop input, and keep the other joint's PWM off.
`stop` ends commissioning. The output also ends after 10 seconds without another
`bench` command; an open stop input disables it immediately. Camera availability
does not gate this isolated bench mode. The restricted pulse range avoids starting
with the full nominal travel; it does not establish collision-free mechanical
limits for an assembled arm.

For each joint, establish two well-separated safe positions using the bench
command. Record the stable **ADC millivolts shown by the firmware after the
divider**, and independently measure the corresponding physical joint angle.
The two readings must differ by at least 50 mV and the angles by at least 10°.
Calibration values must be 50–2200 mV and physical angles within +/-180°; a slope
larger than 1 degree per mV is rejected. These are software acceptance bounds,
not permission to apply an unsafe voltage to an ADC input.
Use the assembly's known horn reference: `q1` is the shoulder angle from bench +x,
and `q2` is the elbow angle relative to link 1. These are not the servo's printed
0–180° labels. With detached horns, mark a reference that can be transferred to
the installed joint without changing its offset.

End bench mode and enter the measured pairs, substituting actual values for all
placeholders:

```text
stop
fbcal shoulder MV1 Q1DEG MV2 Q2DEG
fbcal elbow MV1 Q1DEG MV2 Q2DEG
status
```

Here `Q1DEG` and `Q2DEG` mean the first and second angle measurements for the
**named joint**, not the shoulder and elbow angles mixed in one calibration.
Both positive and negative voltage-to-angle slopes are accepted. `fbreset` first
disables PWM, then clears both RAM-only feedback maps; reboot requires calibration
again. Retest readings
after attaching the horns, and compare measured angles against at least one
intermediate known pose before tracking. Changing the supply, divider, horn
indexing, or feedback wiring requires a new calibration.

Measured angles are only valid with real-source, calibrated, plausible feedback
no older than 100 ms. The allowed voltage envelope extends only 25 mV beyond the
two calibration endpoints, so choose calibration positions that span the actual
operating range. Unpowered, disconnected, saturated, or out-of-envelope readings
must not be treated as a trustworthy pose. Potentiometer feedback measures the
servo output shaft; it cannot detect a horn or other coupling slipping downstream.

`park` acknowledges a **manually established** pose; it does not move or home the
arm. Default park is hood `(275,0)` mm, physical joint angles approximately
`q1=-56.633 deg`, `q2=113.266 deg`, with the elbow on the negative-y side. Both
joint angles and the elbow branch must match, not just the hood location.

Once the thermal map, servo mapping, and both feedback maps have been checked,
use the actual park cradle and confirm the pose with `park`. With a fresh valid
target, type `calibrate`, then `arm`. Physical tracking requires the real camera,
confirmed thermal calibration/park, three valid frames, a healthy NC stop sense,
and fresh valid feedback from both joints within 5° of the acknowledged command
pose, with the measured hood position inside the workspace. `calibrate` also
requires fresh valid joint feedback. Start with a stationary target close
to the hood center; test a small movement before the full workspace.

## Behavior and diagnostics

| Command / condition | Result |
| --- | --- |
| `help`, `status` | Command summary / diagnostic packet |
| `park [X Y]` | Acknowledge manually set positive-elbow pose; no movement |
| `map A B C D OX OY`, `yaw DEG` | Update RAM-only calibration; clear confirmation |
| `bench shoulder PULSE_US` / `bench elbow PULSE_US` | Unloaded single-joint commissioning, 1000–2000 us, 10 s timeout |
| `fbcal shoulder MV1 Q1DEG MV2 Q2DEG` | Fit shoulder ADC-millivolt to physical-joint-angle map while stopped |
| `fbcal elbow MV1 Q1DEG MV2 Q2DEG` | Fit elbow ADC-millivolt to physical-joint-angle map while stopped |
| `fbreset` | Disable PWM and clear both feedback maps; recalibration required |
| `calibrate` | Confirm thermal map/tip offset while stopped, with fresh calibrated joint feedback |
| `arm` | Explicit real-source start/restart after the required checks |
| `dryrun` | Synthetic-source start/restart; physical PWM always off |
| Missing/ambiguous/clipped target | HOLD freezes the command; fresh explicit start required |
| No complete fresh image for 250 ms | HOLD |
| No complete fresh image for 500 ms | FAULT; PWM disabled |
| NC stop opens during physical tracking | FAULT; PWM disabled |
| Invalid/stale joint feedback during physical tracking | FAULT; PWM disabled |
| Measured hood position outside the workspace | Prevent start / FAULT during tracking |
| Either command-to-measurement error above 10° for 1 s | FAULT; PWM disabled |
| `stop` | Disable PWM and discard pose confirmation |
| `clear` | Clear FAULT after resetting stop; then park/start again |
| `source real` / `source sim` | Disable PWM, discard park/calibration confirmation |
| `stream off` | Hide raw T frames in terminal; D diagnostics continue |

Target angles are the IK result for the estimated tip. Commanded angles are the
motion setpoints. Measured angles come from calibrated servo-potentiometer
voltages; no angle is inferred from ADC millivolts before that calibration.
`actual_joint_feedback` is only true for usable real feedback; synthetic display
or simulation values are not hardware measurements. Fresh measured geometry is
used for forward kinematics and camera heading, while the commanded trajectory
remains a separately integrated model. The next thermal image supplies the
outer-loop hood-to-tip error.

The nominal motion task runs at 50 Hz with Kp=2/s and a 3 mm deadband. Cartesian
requests are limited to 60 mm/s and 100 mm/s^2; joint commands are limited to
0.75 rad/s and 1.5 rad/s^2 during normal motion. HOLD freezes the setpoint.
These are software command limits, not verified physical speed/acceleration.

Camera acquisition has its own lower-priority task. Its start timestamp is used
conservatively for freshness. Each new buffer starts as NaN so a repeated subpage
cannot masquerade as a complete image. A vendor EEPROM initialization failure
requires reboot; an absent camera is probed without repeated allocating init calls.
`complete_fps` measures accepted complete images over 5 s; viewer FPS measures
delivered display images and can be lower. Actual timing still needs bench checks.

Record static error at independent grid points, loss/HOLD timing, stop/PWM timing,
and tracking error with the real hood and hose before claiming the design targets.
