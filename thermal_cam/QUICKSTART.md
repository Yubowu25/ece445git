# Start here: thermal tracking

This is the legacy C6 guide. For the S3 PCB use [PCB_S3.md](PCB_S3.md).

Follow the numbered steps in order. **Steps 1–2 work without hardware.**
Steps 3–7 are for the real camera and servos.

## 1. Open PowerShell in the project folder

In File Explorer, open the downloaded/cloned repository folder and choose
**Open in Terminal**. Use a PowerShell tab. You should see README.md, thermal_cam,
and tests in this folder.

The commands below need Python 3.11+, Arduino CLI, and the ESP32 core/libraries.
Install prerequisites using the [detailed README](README.md) if needed. The full
test run also requires a C++ compiler; without one, use `python thermal_cam/view.py --demo`
for a display preview.

Keep this window open. If you open another PowerShell window, repeat this setup there.

## 2. Try the simulation first

**PowerShell:**

```powershell
python tests/run_tests.py --simulate
python thermal_cam/view.py --replay .build/simulation.txt --replay-fps 7.142857 --replay-loop
```

Open http://127.0.0.1:8640/ in your browser.

You should see a thermal image, a cyan marker, and changing joint commands.
This is simulated input: no motors move and no physical joint angles are measured.
Press **Ctrl+C** in PowerShell when finished.

## 3. Connect the hardware

Keep servo power OFF while wiring and flashing.

| Connection | C6 GPIO |
| --- | --- |
| Camera SDA / SCL | 23 / 22 |
| Camera power / ground | 3V3 / GND |
| Shoulder / elbow PWM | 18 / 19 |
| Shoulder / elbow feedback, through separate circuits below | 0 / 1 |
| Normally closed stop sense | 20 to GND when healthy |

Use a suitable external regulated 5 V servo supply, common ground, and a physical
stop that cuts servo power. GPIO20 only senses the stop.

Build **one circuit per green feedback wire**:

    green wire -- 330 kohm --+-- GPIO0 or GPIO1
                            |
                            +-- 100 kohm -- common GND
                            |
                            +-- 100 nF --- common GND

Verify the divided voltage with a meter before connecting the ADC.
Do not connect a green wire directly to the C6. This input circuit still needs
bench verification; see the detailed wiring guide linked below.

## 4. Upload the firmware and open the viewer

Connect the C6's native USB port with a data cable. Leave servo power off.

**PowerShell:**

```powershell
arduino-cli board list
```

Find your board's COM port. Replace **COM5** below with that port.

```powershell
.\thermal_cam\build.ps1 -Board c6 -Upload -Port COM5
python -m pip install pyserial
python thermal_cam/view.py --port COM5 --console --record .build/bench-session.txt
```

Open http://127.0.0.1:8640/.

**This terminal now accepts controller commands, not PowerShell commands.**
Do not also open Arduino Serial Monitor on the same port.

## 5. Calibrate the two servo feedback channels

First unload/isolate the mechanism. Preserve a known horn/joint angle reference.
Keep the C6 powered, verify the stop, then enable the external servo supply.

**Viewer console:**

    stop
    source real
    bench shoulder 1500

Only the shoulder receives PWM. Use additional safe commands between 1000 and
2000 microseconds to establish two known positions. Record the displayed
**shoulder ADC millivolts** and independently measure the **physical shoulder angle**.

Repeat for the elbow with:

    bench elbow 1500

Bench output times out after 10 seconds; repeat the command if needed.
Do not force a powered servo by hand.

Enter the two measured pairs for each joint:

    stop
    fbcal shoulder MV1 DEG1 MV2 DEG2
    fbcal elbow MV1 DEG1 MV2 DEG2

**Replace MV1, DEG1, MV2, DEG2 with your measurements.**
For each command, both angle measurements belong to the named joint.
Choose positions spanning the intended operating range: at least 50 mV and
10 degrees apart. Check an additional known angle before tracking.

Success: the viewer shows measured angles, separate from commanded angles.

## 6. Calibrate the camera

Keep the hood stationary and the iron orientation fixed.
Collect at least six points spread in both directions (a 3 by 3 grid works).
At each point record:

- Raw thermal centroid coordinates: u and v.
- Actual working-tip displacement from hood center: x_mm and y_mm.
  Measure x along link 2 and y to its left in the top view.

Save a CSV with the header below and your measured rows:

    u,v,x_mm,y_mm

Call it measured-fit.csv. Collect separate check points in measured-check.csv.

The raw u,v values are in the recorded D diagnostic lines in
.build/bench-session.txt. In a second PowerShell window, repeat Step 1 and use
this while holding each known calibration position:

```powershell
$lastDiagnostic = Get-Content .build/bench-session.txt -Tail 30 | Where-Object { $_.StartsWith('D,') } | Select-Object -Last 1
$lastDiagnostic.Substring(2) | ConvertFrom-Json | Select-Object detection,u,v
```

Only record a point when detection says valid. Once both CSV files are filled,
run this in that **second PowerShell window**:

```powershell
python thermal_cam/calibrate.py --samples measured-fit.csv --check measured-check.csv
```

Return to the **viewer console**. Enter the tool's printed map command, then:

    yaw 0

Check that the displayed tip offset agrees with actual measured displacement.

## 7. Start and stop tracking

Keep the C6 powered, but turn servo power OFF before reassembling or positioning
the arm. Reassemble with the same horn indexing. Verify the servo directions,
pulse mapping, and measured joint angles before coupled motion. The default
pulse map still needs a physical check.

Manually place the arm in the default park pose:
hood at (275, 0) mm, shoulder about -56.633 degrees, elbow about 113.266 degrees
with the elbow on the negative-y side. Then enable the servo supply, check the
measured angles, and put the heated tip near camera center. Do not force a
powered servo into position.

**Viewer console:**

    park

Wait at least half a second for valid camera frames, then:

    calibrate
    arm

Success: the viewer says TRACK and Physical servo PWM: ON.
Begin with a stationary target and a small unloaded movement.

To stop:

    stop

Use the physical power cutoff when needed. Software stop disables PWM.

**Important:** park acknowledges a manually established pose; it does not home
the arm. calibrate confirms your measured maps; it does not generate them.

## After a reset

Both feedback maps and the thermal map are RAM-only. Save your measured fbcal,
map, and yaw commands in a text file. Re-enter those commands after a reset,
then establish park and use park, calibrate, arm again. Re-measure if the camera,
supply, divider, or horn indexing changes.

## If something does not work

| Problem | What to do |
| --- | --- |
| No COM port | Check the data cable/native USB port; rerun board list. |
| Measured angles unavailable | Check servo power, feedback wiring, and both fbcal maps. |
| Arm rejected | Type status. Check the stop input, real target, both calibrations, and actual park pose. |
| HOLD | Restore a valid target, wait briefly, then type arm. |
| FAULT | Fix the cause, reset the physical stop, type clear, then re-establish park and start again. |
| Bench stopped by itself | Its 10-second timeout expired; repeat the bench command. |
| Need to quit the viewer | Type stop first, then press Ctrl+C. |

The software has passed tests, but real-camera accuracy and loaded arm performance
still need bench testing. Keep the iron orientation fixed for initial tests.

Detailed setup, requirements, and wiring: [README.md](README.md).
