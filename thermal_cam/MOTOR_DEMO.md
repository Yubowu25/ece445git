# Two-servo thermal movement demo

**For mainboard v4 / ESP32-S3, use [PCB_S3.md](PCB_S3.md).** Build scripts now
default to S3 with UART0. The wiring below describes the legacy C6 prototype.

This demo maps a hot region's image position directly to two **detached,
unloaded** servos. It does not implement calibrated two-link arm positioning.
GPIO19 follows horizontal position in the mirrored viewer; GPIO18 follows
vertical position. Both use 500–2500 microsecond pulses, centered at 1500,
with changes limited to 80 microseconds per second.

Use an external regulated 5 V servo supply, common ground, and a way to cut
servo power. Keep horns clear across their travel. GPIO20 must read LOW:
normally use the NC stop circuit; a temporary GPIO20-to-GND jumper is only for
the detached bench demo and bypasses the stop switch. Feedback calibration is
not required in demo mode. Do not connect green feedback wires directly to ADC
pins. See README.md for protected feedback wiring and full-arm commissioning.

## Run

Install the Arduino dependencies from README.md and upload **thermal_cam**
firmware (not the separate thermal_servo_demo sketch). With servo power off:

```sh
cd thermal_cam
make flash BOARD=c6 PORT=/dev/cu.usbmodem101
cd ..
python3 -m pip install pyserial
python3 thermal_cam/tip_servo_demo.py --board c6 --port /dev/cu.usbmodem101
```

On Windows, upload with `./thermal_cam/build.ps1 -Board c6 -Upload -Port COM5` and run
`python thermal_cam/tip_servo_demo.py --board c6 --port COM5`. Python 3.11+ is recommended.
Close any other viewer or serial monitor first. Open http://127.0.0.1:8640/.

Enable servo power with the detached servos clear. Hold one heated tip in view
until the cyan marker is steady, then move slowly left/right or up/down.
The script waits for the board to confirm `edgefilter off`, then requires a
usable target for 0.4 seconds before sending movement commands.

Edge-touching regions are accepted for this experiment. Their visible centroid
can shift as the iron leaves the frame, so this does not establish tip accuracy.
Missing, ambiguous, oversized, or stale targets disable both PWM outputs.
The board's normal full-arm `arm` command is blocked while edge filtering is off.

Type `stop`, `quit`, or `exit`, or press Ctrl+C to end. There is no session time limit. On exit it sends `stop` and restores
`edgefilter on`. Firmware also disables demo
PWM after ten seconds without another demo command. Software PWM shutdown does
not remove servo supply power. If the process is forcibly terminated, verify
outputs are off and restore `edgefilter on` before normal tracking.

## Firmware commands

- `demopair SHOULDER_US ELBOW_US`: detached two-servo demo, each 500–2500 us.
- `benchdemo elbow US`: detached GPIO19-only demo, 500–2500 us.
- `bench shoulder|elbow US`: original single-joint commissioning, 1000–2000 us.
- `edgefilter on|off`: change only while stopped; clears thermal confirmation.
- `stop`: disable PWM on both channels.

All demo motion requires the real source, a healthy stop input, and no active
tracking/HOLD/FAULT. Target, commanded, and measured angles remain distinct;
demo pulse values are not measured joint angles.

Run software checks from the root with `python3 tests/run_tests.py`.
The USB streaming fixes in this change were also exercised on the ESP32-C6.
