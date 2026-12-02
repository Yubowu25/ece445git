# arm_tracker_pretuned: hot-spot centring with nothing to calibrate

Same board, arm and firmware as [`../arm_tracker`](../arm_tracker/README.md), but
with the tuning procedure removed. There are no limits to jog, no feedback
sweep and no probe: flash it, plug into the 15 V wall charger, release the
E-stop and press **START**.

Everything it needs is a block of plain numbers at the top of
`arm_tracker_pretuned.ino` (link lengths, servo ranges, camera lens and
height). From those it works out how each servo moves the hot spot in the
image.

**Status: simulated only.** It passes `tests/test_arm_tracker_pretuned.cpp`
against the simulated arm and compiles for the board. It has not run on the
real arm yet, and several numbers in the sketch are estimates (see
[What is assumed](#what-is-assumed)).

## Flash

Arduino IDE: open `arm_tracker_pretuned.ino` with the same settings as
`arm_tracker` (ESP32S3 Dev Module, USB CDC On Boot Enabled, 16MB flash,
16M Flash (3MB APP/9.9MB FATFS), PSRAM Disabled). Keep this folder next to
`arm_tracker`: it uses its files. Or from the repository root:

```powershell
.\arm_tracker\build.ps1 -Pretuned -Upload -Port COM5
```

Then move the USB-C cable to the wall charger.

## What happens on START

1. **First START only: the arm jumps to the park pose.** Nothing has told the
   board where the arm is, so the first pulse goes to base 1500 us and the
   elbow in the middle of its range (about 55 degrees bent). Put the arm
   roughly there by hand first and keep clear. After that the board remembers
   where the arm last stopped and starts from there, so it only jumps if
   someone moved the arm by hand while it was off.
2. **Start-up test, about a second (LED blinking fast).** Both joints move
   about 4 degrees. This proves neither servo is pressed against something
   where it cannot be seen; if one does not answer, servo power is cut (six
   flashes) rather than leaving it stalled.
3. **Mounting check, about 5 s, first time only (LED blinking fast).** When a
   hot spot comes into view the arm hops one joint at a time by a degree or
   two and watches which way the spot goes. That settles which way round the
   camera and the two servos are mounted, and the scale of the image. Hold the
   iron still for it; if the iron moves it just takes more hops. The answer is
   saved in flash.
4. **Tracking (LED solid).** Same behaviour as `arm_tracker`: the arm brings
   the spot inside the inner circle, then stays completely still until the
   spot leaves the outer one.

Press START again to pause, again to resume. **Hold START for 3 s** to make it
check the mounting again (camera remounted, servo swapped). E-stop always cuts
servo power in hardware.

STATUS LED: as for `arm_tracker`, plus fast blink for the start-up test and
mounting check, and **seven flashes** when a joint's feedback wire reads
nothing (the servos are then not driven at all).

## Where the hood can reach

The elbow has to stay on one side of straight (at dead straight the arm cannot
be steered, and past it everything is mirrored), and stays 25 degrees clear of
it. With the arm straight at elbow pulse 1500 us, the servo then runs out at
90 degrees of bend. So as shipped the elbow works between 25 and 85 degrees,
and the camera can be between about **50 cm and 66 cm from the base pole**, over
170 degrees of sweep. An iron nearer or further than that is followed as far as
the limit and no further (the page says *at a travel limit*).

If the arm is actually straight at a different pulse, set `ELBOW_STRAIGHT_US`.
If straight is near one end of the servo's travel, `ELBOW_MAX_BEND_DEG` can go
to about 120, which brings the inner edge in to about 34 cm.

## What is assumed

| In the sketch | Shipped value | If it is wrong |
|---|---|---|
| Link lengths | 340 mm each | Off by 15% is fine: only the speed of correction changes |
| Camera rotation and mirror, servo directions | a guess | Nothing: the mounting check finds the real ones |
| Camera height and lens | 180 mm, 55 degree lens | The check measures the real scale within about a third to three times |
| `ELBOW_STRAIGHT_US` | 1500 | Up to about 30 degrees off still tracks. Further off, the arm may reach straight inside its range and stop steering there |
| `ELBOW_BEND_SIDE` | +1 (pulses above straight) | The arm bends the other way from what you wanted: set -1 |
| Elbow and base travel is free of obstructions | assumed | A joint that meets something stops pushing (after about a quarter of a second in simulation), backs off, and stays out of that region until the next START. The page says which pulse it stopped at |

The mounting check and the stall protection both rely on the servos' feedback
wires (J11, J12). With `REQUIRE_FEEDBACK` left on, the board refuses to drive a
servo whose feedback reads nothing.

## The page is optional

Join Wi-Fi **FumeArm** and open **http://192.168.4.1** for the live thermal
image, the values the mounting check settled on (so they can be copied back
into the sketch), and buttons to turn or mirror the camera, reverse a servo,
or run the check again. The numbered tuning sections of `arm_tracker` are still
there and still work; a probe saved from the page takes over from the built-in
geometry until it is cleared.

Changing any number in the sketch and re-flashing starts again from the sketch:
the remembered mounting, the remembered rest pose and anything changed on the
page are dropped.

## Tests

```sh
python tests/run_tests.py        # needs a C++ compiler; on Windows run it inside WSL
```

`tests/test_arm_tracker_pretuned.cpp` reads the constants straight out of the
`.ino` and runs the controller against the simulated arm bolted together all
32 ways (camera rotations and mirror, both servo directions), with the camera
height, straight-arm pulse and link lengths wrong, with sloppy and springy
joints, a hand-held iron, a hidden end stop, a jammed joint at start-up, and
no feedback voltage.
