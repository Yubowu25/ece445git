# arm_tracker: hot-spot centring with Wi-Fi tuning (mainboard v4)

Moves the arm so the soldering iron's hot spot sits in a small zone at the aim
point of the thermal camera. Everything is tuned from a web page the board
serves over its own Wi-Fi, so the board stays on the wall charger the whole
time: no USB data, no UART adapter, no re-flashing to change a value.

- Base joint = servo 2 (J9, upright). Elbow = servo 1 (J8, upside down).
- Feedback wires: servo 1 on J11, servo 2 on J12.
- Settings and calibration are stored in the board's flash and survive power
  cycles and re-flashing (keep **Erase All Flash Before Sketch Upload** disabled).
- To skip the whole tuning procedure below, flash
  [`../arm_tracker_pretuned`](../arm_tracker_pretuned/README.md) instead: it
  takes the arm's geometry from numbers in its sketch and checks the camera and
  servo directions by itself. Simulated only so far.

## Flash (once, from the laptop)

Arduino IDE: open `arm_tracker.ino`, board **ESP32S3 Dev Module**, USB CDC On
Boot **Enabled**, Flash Size **16MB**, Partition **16M Flash (3MB APP/9.9MB
FATFS)**, PSRAM **Disabled**. Libraries: Adafruit MLX90640, Adafruit BusIO.

Or from the repository root in PowerShell (replace the port):

```powershell
.\arm_tracker\build.ps1 -Upload -Port COM5
```

macOS/Linux: `make -C arm_tracker flash PORT=/dev/cu.usbmodemXXXX`.

Then move the USB-C cable to the 15 V wall charger.

## Connect

Join Wi-Fi **FumeArm**, password **solder445** (both at the top of the `.ino`),
and open **http://192.168.4.1**. A phone works as well as a laptop. The network
has no internet; tell the device to stay connected anyway.

The page shows the live thermal image, the detected spot, the aim point with
its two zone circles, and a 15 s chart of error and joint motion.

## Tuning procedure

Do these once, in order. Each step is a section on the page.

**0. Camera check (servos not needed).** Heat the iron and hold it in view. A
cyan ring should sit on it. If not, lower *Hot-spot minimum* (Tuning >
Detection) until it does; if it rings other warm things, raise it.

**1. Limits.**
1. By hand, put the arm near the middle of its travel (where the old demo
   starts). Release the E-stop and press **START**. The page shows *RELAXED*.
2. Press **Hold**, then tap it again to confirm (risky buttons turn amber and
   wait for a second tap). This first time only, the servos snap to
   1500 / 1500 us, so keep clear.
3. Jog the base to the furthest safe position one way, press **Min = here**;
   the other way, **Max = here**. Min is the lower number; which physical
   direction that is does not matter.
4. Elbow: jog until the arm is dead straight and note the number. Both elbow
   limits must be on **one side** of it and at least 330 us (30 deg) away: one
   limit there, the other at the most folded safe position. If the elbow could
   pass through straight, the base's effect on the image flips and tracking
   would run the wrong way.
5. Jog both joints to the middle of their limits.

Never leave a joint pressed against the end of its travel: a stalled servo
overheats within a minute or two and can be destroyed. With the feedback wires
connected the firmware watches for this even before calibration. If a joint
stops following, it backs the command off, holds, and the message line reads
"Elbow stopped following near 1804 us ... Set its max limit before that point".
That number is the real end of travel; set the limit about 50 us inside it.

**2. Feedback calibration.** Press **Run sweep**. The arm slowly sweeps both
joints across the limits (about 45 s) and reports mV/us, fit error and servo
lag. From now on START never jumps the arm, and a blocked joint cuts drive.
If it reports 0 mV or "did not follow", check the feedback wires (J11/J12).

**3. Probe.** Put the hot iron on the bench where you normally work, still,
with the spot near the middle of the image and the elbow clearly bent. Press
**Probe here** (about 30 s). The arm nudges each joint both ways and measures
how the spot moves; both joints must be at least 60 us inside their limits. That
one measurement covers servo direction, the inverted elbow, link lengths,
joint play, camera rotation/mirroring and camera height, so none of them need
entering by hand. For better accuracy over the whole bench, press
**Track**, move the iron nearer to (then further from) the base, let the arm
follow, and probe again there. Up to four probes are kept and blended by elbow
angle. Re-probe if the camera mount or working height changes.

**4. Track and tune.** Press **Track**, move the iron about and watch the chart.

| You see | Change |
|---|---|
| Arm twitches while the iron is still | *Rest zone radius* up, or *Re-centre to within* up |
| Arm ignores small iron moves you care about | *Rest zone radius* down |
| Starts/stops too abruptly, hood wobbles | *Acceleration* down |
| Too slow to follow | *Max speed* up, then *Acceleration* up |
| Overshoots then comes back | *Approach gain* down; if only on fast moves, *Camera lag* up |
| Stops short, then creeps the rest | *Camera lag* down |
| Path wanders with frame noise | *Frame weight* down |
| Moves the wrong way or spirals | probe again (camera or mount moved) |
| Stops with the iron off-centre, page says "at a travel limit" | widen the limits in step 1 |

**5. Aim.** The aim point starts at the image centre. If the hood is not
directly under the camera, hold the iron where you want it under the hood and
press **Aim = current spot**.

Everything saves itself a moment after the arm comes to rest (*All settings
saved on the board* at the bottom of the page).

## Everyday use, no page needed

Plug into the wall charger, release the E-stop, press **START**. The arm reads
its joint feedback, takes up exactly where it is, and tracks. Press START again
to pause, again to resume. E-stop always cuts servo power in hardware.

STATUS LED: solid = tracking a spot; solid with a short wink = tracking, no spot
in view; double blink = ready for START; one short blink every 2 s = E-stop
open or no 15 V; fast blink = busy (start-up, calibration, probe). Groups of
flashes are the last stop reason: 2 E-stop, 3 motor power, 4 relay, 5 no camera
frames, 6 fault (joint forced or blocked; servo power was cut, press START).

## Damaged elbow servo: the coarse-step build

If the elbow servo has been overheated it may ignore small commands and only
move when told to jump. Replace it if you can. If you cannot, flash
`../arm_tracker_coarse_elbow/arm_tracker_coarse_elbow.ino` instead of
`arm_tracker.ino` (same IDE settings, or `.\arm_tracker\build.ps1 -Coarse
-Upload -Port COM5`). The page and the procedure are the same. Differences:

- The elbow's pulse only ever changes in jumps of at least the **Elbow coarse
  step** (40 us to start; Tuning > Damaged elbow servo). Small corrections are
  saved up until they add up to a whole jump. The base stays smooth.
- Expect visible lurches: 40 us is about 3.6 degrees, roughly 2 cm at the hood.
- The spot can rest up to about one jump from the aim point, so the rest zone
  starts at 6 px. If the arm sits "moving to the iron" without moving, the rest
  zone is smaller than one elbow jump: raise *Rest zone radius*.
- Setting the step: start at 40. If the elbow sometimes does not move when the
  number on the page changes, raise it by 10 until it always does. Lower is
  finer, so do not go higher than needed.
- A joint is only called "stopped following" after it ignores two jumps in a
  row, because a damaged servo may ignore one.
- This build saves its settings separately. Limits, sweep and probe have to be
  done again in it, and are kept if you switch back and forth.

A damaged servo runs hot and can fail outright. Feel it after a few minutes of
use and do not leave the arm powered unattended.

## How it works

- **Detection:** hottest connected region above a threshold that rides between
  room temperature and the peak, centroid to sub-pixel. Lone hot pixels are
  rejected as sensor glitches.
- **Aiming:** each frame's pixel error is turned into "the joints should be
  *here*" using the probed response, applied to the pose the arm had when that
  frame was exposed. For a stationary iron that target does not move while the
  arm travels, so the camera's delay cannot cause overshoot or oscillation.
- **Smooth motion:** both joints follow one straight line to that target with
  limited speed and acceleration and an eased landing. The servo pulse changes a
  little every 10 ms; it never steps.
- **Rest zone:** the arm does nothing while the spot is inside the outer
  circle. When it leaves, the arm brings it back inside the inner circle and
  goes still again.
- **Feedback:** used to start from the real pose with no jump, to protect the
  servos, and to measure servo lag. Protection has two layers. From the raw
  voltage (no calibration needed): a joint that stops following its command,
  moving or at rest, is backed off and held. Once calibrated: a joint held far
  from its command trips a fault, which opens the servo power relay rather than
  just stopping the signal; press START to continue. Optionally (*Pose from feedback*) it
  can replace the delayed command when placing each frame.

`tracker_core.h` holds all of this with no hardware dependencies.
`tests/test_arm_tracker.cpp` runs it against a simulated arm (two 340 mm links,
lagging servos, analog feedback, delayed camera) across camera orientations,
servo directions, elbow angles and deliberately wrong calibration:

```sh
python tests/run_tests.py        # needs a C++ compiler; on Windows run it inside WSL
```

## Not yet proven on the real arm

The logic is simulated and the sketch compiles, but these depend on hardware
and should be watched on first power-up:

- The feedback voltage range of the FS5115M-FB through the board's divider
  (the sweep reports it and refuses a bad fit).
- Whether these servos hold or go limp when the signal stops (*Servos off*).
- Wi-Fi activity adding noise to the feedback readings (they are filtered).
