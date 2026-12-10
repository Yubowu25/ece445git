# Franklin Liu — ECE 445 Lab Notebook

**Project:** Automatic Solder Fume Extractor Positioning System (Team 12)  
**Semester:** Fall 2026 · **TA:** Pusong Li · **Role:** Sensing, control firmware, and testing  
**Team Repository:** `Yubowu25/ece445git`

---

## 2026-09-17 — Project proposal

**Objective.** Define the problem, sensing approach, and initial system requirements for the Team 12 project proposal (submitted September 18, 2026).

**Design options and decisions.**
- **Tip localization sensor:** Considered a visual-spectrum RGB camera vs. an IR thermal array. Rejected an RGB camera because ambient lighting, reflections, and nearby tools make soldering-iron tip segmentation unreliable and require higher resolution and compute on an ESP32. Selected the downward-looking **MLX90640** ($32 \times 24$ pixels, $55^\circ \times 35^\circ$ FOV, I²C) to detect the hot tip directly regardless of ambient lighting.
- **Actuation:** Considered stepper-driven joints vs. hobby servos. Rejected steppers because they add mechanical complexity, weight, and PCB driver footprint. Selected a two-link SCARA-style arm driven by servos on vertical axes.
- **Initial proposal scope:** Drafted initial targets of a $400 \times 300\,\mathrm{mm}$ workspace, a motorized height axis, and a particle-concentration comparison.

**Follow-up.** Refine workspace geometry, optical sizing, and control design for the Design Document.

---

## 2026-09-24 — TA meeting

**Objective.** Weekly Thursday TA meeting.

**TA meeting notes (TA: Pusong Li).** Discussed our PCB plan and component list.

**Follow-up.** Review component selections at the next meeting and complete Design Document sections.

---

## 2026-09-30 — Design document

**Objective.** Complete the sensing, kinematics, and system-architecture sections of the Design Document (submitted October 2, 2026).

**Design revisions.** Narrowed the planar workspace from $400 \times 300\,\mathrm{mm}$ to $250 \times 250\,\mathrm{mm}$, replaced motorized height control with manual height adjustment to cut moving mass and complexity, and specified two $250\,\mathrm{mm}$ links.

**Optical field-of-view calculation.** For the downward-looking MLX90640 mounted at height $h$ (mm) above a level workplane with horizontal FOV $\theta_h = 55^\circ$ and vertical FOV $\theta_v = 35^\circ$, the horizontal and vertical workplane spans $W$ (mm) and $H$ (mm) are:

$$
W = 2h\tan\!\left(\frac{55^\circ}{2}\right), \qquad
H = 2h\tan\!\left(\frac{35^\circ}{2}\right).
\tag{1}
$$

At nominal height $h = 100\,\mathrm{mm}$, Equation (1) gives $W = 104.1\,\mathrm{mm}$ and $H = 63.1\,\mathrm{mm}$ ($\approx 3.25 \times 2.63\,\mathrm{mm/px}$ across $32 \times 24$ pixels), which comfortably encloses our $40 \times 40\,\mathrm{mm}$ acquisition test field.

**Follow-up.** Prepare for Design Review next week.

---

## 2026-10-01 — TA meeting

**Objective.** Weekly Thursday TA meeting.

**TA meeting notes (TA: Pusong Li).** Reviewed PCB layout progress and component list before Design Review.

**Follow-up.** Finalize parts list after Design Review before submitting orders.

---

## 2026-10-06 — Design Review

**Objective.** Present Team 12's design at Design Review and lock actuator, power, and safety specifications.

**Design decisions and calculations.**
- **Servos (35 kgf·cm open-loop vs. FS5115M-FB with feedback):** Replaced the planned $3.43\,\mathrm{N\cdot m}$ ($35\,\mathrm{kgf\cdot cm}$) open-loop servos with **FEETECH FS5115M-FB** servos ($1.52\,\mathrm{N\cdot m}$ / $15\,\mathrm{kgf\cdot cm}$ stall at $6\,\mathrm{V}$) to gain integrated analog potentiometer position feedback on the fourth wire. Under the design load case, the shoulder requires $0.813\,\mathrm{N\cdot m}$ ($53\%$ of stall) and the elbow $0.371\,\mathrm{N\cdot m}$ ($24\%$ of stall).
- **Power (5 V USB-C vs. 15 V / 3 A USB-C PD + buck converters vs. linear regulators):** Because each servo can draw bursts above $3\,\mathrm{A}$ at $6\,\mathrm{V}$, the original $5\,\mathrm{V} / 3\,\mathrm{A}$ ($15\,\mathrm{W}$) input was insufficient. With combined servo current target $I_{\rm servo} = 6\,\mathrm{A}$ at $V_{\rm servo} = 6\,\mathrm{V}$, buck efficiency $\eta = 0.90$, and electronics allowance $P_{\rm electronics} = 3\,\mathrm{W}$:

$$
P_{\rm in} = \frac{V_{\rm servo} I_{\rm servo}}{\eta} + P_{\rm electronics}
= \frac{6\,\mathrm{V} \times 6\,\mathrm{A}}{0.90} + 3\,\mathrm{W} = 43\,\mathrm{W}.
\tag{2}
$$

A $15\,\mathrm{V} / 3\,\mathrm{A}$ ($45\,\mathrm{W}$) USB-C PD input meets this budget. Switching buck converters were chosen over linear regulators for the $6\,\mathrm{V}$ servo rail and $3.3\,\mathrm{V}$ logic rail, since a linear regulator dropping $15\,\mathrm{V}$ to $6\,\mathrm{V}$ at $I = 2\,\mathrm{A}$ would dissipate:

$$
P_{\rm loss} = (V_{\rm in} - V_{\rm out}) I = (15\,\mathrm{V} - 6\,\mathrm{V})(2\,\mathrm{A}) = 18\,\mathrm{W}.
\tag{3}
$$

- **Hardware E-stop:** Selected a normally closed E-stop loop interrupting the coil of a $6\,\mathrm{V}$ relay (`K1`) so servo power cuts off independently of firmware rather than relying on software PWM disable alone. Figure 1 summarizes the updated post-Design-Review system architecture.

![System block diagram](fig1_system_block_diagram.png)

*Figure 1. Updated post-Design-Review system block diagram showing 15 V USB-C PD power conversion, hardware E-stop relay cutoff, thermal sensing, ESP32-S3 control, and two-link arm interfaces.*

**Follow-up.** Confirm remaining parts orders and prepare for the October 14 breadboard demo.

---

## 2026-10-08 — TA meeting

**Objective.** Weekly Thursday TA meeting.

**TA meeting notes (TA: Pusong Li).** Reviewed updated PCB revisions and component list ahead of the breadboard demo and upcoming order submission.

**Follow-up.** Attend the October 14 breadboard demo and submit the PCB and component orders.

---

## 2026-10-14 — Breadboard demo

**Objective.** Show the TA a proof of concept for the thermal camera.

**Work completed and observations.** We discussed getting the thermal camera set up for the project. A teammate did the camera setup; I was there for the demo. We showed live output of what the MLX90640 thermal camera sees as a proof of concept, confirming clear contrast between a hot target and the ambient bench.

**TA feedback (TA: Pusong Li).** The TA approved the thermal camera and agreed with its use case.

**Follow-up.** Build the detection and tracking firmware around the camera.

---

## 2026-10-15 — TA meeting

**Objective.** Weekly Thursday TA meeting.

**TA meeting notes (TA: Pusong Li).** Confirmed and submitted our PCB and component orders.

**Follow-up.** Begin implementing the thermal tracking firmware while waiting for parts to arrive.

---

## 2026-10-16 — Initial thermal tracking firmware and weighted centroid

**Objective.** Start implementing the thermal tracking firmware to segment a heated soldering iron and compute its centroid in $32 \times 24$ MLX90640 frames.

**Work completed and algorithm pseudocode.** Began writing the hot-pixel segmentation and weighted-centroid detector so hotter tip pixels dominate the target estimate while ambient warming or stray warm objects are rejected:

```text
FUNCTION detect_hot_tip(frame[768]):
  IF any pixel in frame is NaN/Inf: RETURN InvalidFrame
  T_th <- max(80 °C, median(frame) + 40 °C)
  blobs <- 4-connected components with T_i > T_th
  IF count(blobs) == 0: RETURN NoTarget
  IF count(blobs) > 1:  RETURN Ambiguous
  IF size(blob) > max_pixels: RETURN TooLarge
  IF blob touches border AND edge_filter_on: RETURN Clipped
  (u_c, v_c) <- sum((T_i - T_th) * (u_i, v_i)) / sum(T_i - T_th)
  RETURN Valid(u_c, v_c)
```

*Figure 2. Pseudocode for background-adaptive hot-region segmentation and weighted centroid calculation.*

**Follow-up.** Implement the two-link planar inverse kinematics to map image offsets into servo commands.

---

## 2026-10-21 — Kinematics for initial two-servo tracking firmware

**Objective.** Implement the two-link planar inverse kinematics portion of the initial tracking firmware for the two-servo demo.

**Work completed and verification calculation.** Implemented forward and inverse kinematics for equal link lengths $L_1 = L_2 = 250\,\mathrm{mm}$ covering the $250 \times 250\,\mathrm{mm}$ workspace ($x \in [150, 400]\,\mathrm{mm}$, $y \in [-125, 125]\,\mathrm{mm}$). Checked the far workspace corner $(x, y) = (400, 125)\,\mathrm{mm}$:
- $c_2 = (400^2 + 125^2 - 250^2 - 250^2)/(2 \cdot 250 \cdot 250) = 0.405 \Rightarrow q_2 = 66.1^\circ$, $q_1 = -15.7^\circ$.
- Across the full workspace, $q_2$ stays between $66^\circ$ and $145^\circ$, keeping at least $30^\circ$ clear of the $0^\circ$ straight-arm singularity.
- Checked inlet error sensitivity $|\delta p| \le 500|\delta q_1| + 250|\delta q_2|$ (mm, with $\delta q_1, \delta q_2$ in rad): $\pm 0.5^\circ$ per joint yields up to $6.55\,\mathrm{mm}$ ($\approx 2\,\mathrm{px}$ at $\approx 3\,\mathrm{mm/px}$, inside HLR1's $3\,\mathrm{px}$ limit).

**Follow-up.** Check end-to-end arm/firmware readiness ahead of the progress demo.

---

## 2026-10-28 — Progress demo preparation

**Objective.** Verify that the sensing and tracking firmware components are integrated and ready for the progress demo.

**Work completed.** Checked frame ingestion, centroid output, inverse kinematics bounds, and servo PWM limit handling together to ensure the arm/firmware pipeline was ready for the progress demo.

**Follow-up.** Add analog joint-feedback calibration, host unit tests, and closed-loop simulation before energizing servos on the bench.

---

## 2026-11-02 — Thermal detection, kinematics, and feedback

**Objective.** Build the sensing and motion pipeline for a heated soldering iron, then check detection, reachability, and stop behavior before applying power to the assembled arm.

**Work completed.** I added software (`Yubowu25/ece445git`, commits `3ece635`, `6b29cb6`, `e415ae3`) to read MLX90640 frames, detect a hot region in the 32 × 24 array, transform its image coordinates to a planar offset, and compute joint targets. I implemented separate analog position calibrations for the two FS5115M-FB servos. The controller uses measured joint angles to estimate where the inlet actually is and supervises feedback validity, target loss, and the stop input. The commands and the measured joint positions are tracked separately.

![Controller signal flow](fig3_controller_signal_flow.png)

*Figure 3. Signal flow in the November 2 development controller. The output gate controls whether the firmware drives the computed PWM targets.*

I used a temperature threshold that adapts to the frame background. The detector evaluates connected regions above the threshold and rejects ambiguous or unsuitable blobs. For the selected blob $B$, hotter pixels receive more weight in the centroid $(u_c, v_c)$ (px), where $T_i$ ($^\circ\mathrm{C}$) is pixel temperature, $T_{\rm th}$ ($^\circ\mathrm{C}$) is the threshold, and $(u_i, v_i)$ (px) are column/row indices ($u \in [0,31]$, $v \in [0,23]$):

$$
T_{\rm th}=\max(80\ ^\circ\mathrm{C},\,\operatorname{median}(T)+40\ ^\circ\mathrm{C}),\qquad
(u_c,v_c)=\frac{\sum_{i\in B}(T_i-T_{\rm th})(u_i,v_i)}{\sum_{i\in B}(T_i-T_{\rm th})}.
\tag{4}
$$

The affine fit in Equation (5) maps raw pixel coordinates to a hood-relative displacement $(\Delta x, \Delta y)$ (mm), where $a, b, c, d$ ($\mathrm{mm/px}$) are scale/rotation terms and $(x_0, y_0)$ (mm) is the camera-to-inlet offset. The initial coefficients in firmware ($a = 104.1/32$, $d = 63.1/24$, $b = c = 0$) were preview values pending measurement on the mounted camera.

$$
\begin{bmatrix}\Delta x\\\Delta y\end{bmatrix}
=\begin{bmatrix}a&b\\c&d\end{bmatrix}
\begin{bmatrix}u_c-15.5\\v_c-11.5\end{bmatrix}
+\begin{bmatrix}x_0\\y_0\end{bmatrix}.
\tag{5}
$$

For the planar arm with joint-center link lengths $L_1 = L_2 = 250\,\mathrm{mm}$ and target position $(x, y)$ (mm), the law of cosines gives elbow angle $q_2$ (rad) and shoulder angle $q_1$ (rad) on the positive-elbow branch ($c_2 = \cos q_2$, $|c_2| \le 1$). At $(250, 250)\,\mathrm{mm}$, $q_1 = 0$ and $q_2 = \pi/2$ before hardware zero offsets.

$$
c_2=\frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2},\qquad
q_2=\arccos c_2,\qquad
q_1=\operatorname{atan2}(y,x)-\operatorname{atan2}(L_2\sin q_2,L_1+L_2c_2).
\tag{6}
$$

Each joint calibration takes two measured ADC-node voltages $V_a, V_b$ (mV, measured after the divider) and their corresponding physical joint angles $q_a, q_b$ (deg) to compute measured angle $q(V)$ for ADC reading $V$ (mV):

$$
q(V)=q_a+\frac{V-V_a}{V_b-V_a}(q_b-q_a).
\tag{7}
$$

The implementation enforces $V \in [50, 2200]\,\mathrm{mV}$, a $\pm 25\,\mathrm{mV}$ endpoint noise envelope, $|V_b - V_a| \ge 50\,\mathrm{mV}$, $|q_b - q_a| \ge 10^\circ$, and sample freshness $\le 100\,\mathrm{ms}$.

The 50 Hz motion update uses the joint angles to rotate the calibrated camera offset into bench axes. It requests a velocity of $v = K_p e$ ($K_p = 2\,\mathrm{s}^{-1}$) and freezes inside a $3\,\mathrm{mm}$ deadband. The Cartesian request is limited to $60\,\mathrm{mm/s}$ and $100\,\mathrm{mm/s}^2$; joint commands are limited to $0.75\,\mathrm{rad/s}$ and $1.5\,\mathrm{rad/s}^2$.

**Annotated code excerpt (adaptive detector).**
- **Origin:** `Yubowu25/ece445git`, `thermal_cam/tracking_core.h` (commit `3ece635`, 2026-11-02).
- **Purpose:** Reject torn/incomplete MLX90640 subpages containing non-finite values and compute the adaptive threshold in Equation (4) without heap allocation.
- **AI assistance:** AI coding tools assisted with drafting and structuring the C++ implementation and unit test cases; all logic and thresholds were reviewed and verified via the host test suite.

```cpp
for (int i = 0; i < Pixels; ++i) {
  if (!std::isfinite(frame[i])) {
    result.status = DetectionStatus::InvalidFrame;
    return result;
  }
  scratch.median[i] = frame[i];
  scratch.visited[i] = 0;
  result.peak = i == 0 ? frame[i] : (std::max)(result.peak, frame[i]);
}
std::sort(scratch.median, scratch.median + Pixels);
const float median = scratch.median[Pixels / 2 - 1] * 0.5f +
                     scratch.median[Pixels / 2] * 0.5f;
result.threshold = (std::max)(80.0f, median + 40.0f);
```

**Software verification.** I ran `python tests/run_tests.py --simulate` to build and execute all C++ and Python tests plus a 100-frame synthetic thermal replay (Table 1 and Figure 4).

| Table 1. Check | Result |
| --- | --- |
| Detector and arm geometry | 2,071 checks passed, including 676 sampled workspace points |
| Motion and watchdog | 1,200 checks passed, including exact 250 ms and 500 ms boundaries in the development controller |
| Joint feedback | 340 checks passed |
| Firmware functions with hardware interfaces stubbed | 141 checks passed |
| Python viewer and calibration | 41 tests passed |
| Thermal replay | 100 frames, 97 valid targets and 3 ambiguous frames. Simulated residuals were 2.931 mm static and 2.750 mm at the end of the moving case |
| ESP32-C6 compile | 387,082 bytes of flash and 55,128 bytes of static RAM reported |

![Simulated thermal replay](fig3_sim_replay.png)

*Figure 4. Output of `python tests/run_tests.py --simulate` (100 frames, 140 ms apart). (A) Valid single-target frame. (B) Two-source frame rejected as ambiguous. (C) Tracking error (mm) vs. time (s), with HOLD during frames 65–72. (D) Commanded joint angles (deg) vs. time (s).*

**Next bench check.** Flash the C6, check frame delivery for a continuous interval, and verify each servo direction with horns unloaded before enabling assembled-arm positioning.

---

## 2026-11-03 — USB stream debug and detached-servo demo

**Objective.** Verify a stable live thermal stream and isolate camera-to-servo response before connecting the arm links (`Yubowu25/ece445git`, commits `1a5d67e`, `7379b69`).

**Work completed, debugging, and observations.**
- **What was tried:** Flashed the ESP32-C6 and opened the live browser viewer over native USB-Serial/JTAG.
- **What happened:** The browser viewer froze during USB streaming.
- **What was inferred and fixed:** `pyserial`'s default `serial.Serial(port, ...)` asserts both `DTR` and `RTS` on open, stalling the ESP32-C6 native USB-Serial/JTAG link. Changing `reader()` in `thermal_cam/view.py` to de-assert `dtr` and `rts` before opening resolved the freeze. After the fix, the live feed stayed continuous at **7.9 frames/s** (~8 frames/s; 127 ms period) over a 90-second run.

**Annotated code excerpt (USB streaming fix).**
- **Origin:** `Yubowu25/ece445git`, `thermal_cam/view.py` (commit `1a5d67e`, 2026-11-03).
- **Purpose / modification:** Replaced single-step `serial.Serial(port, ...)` with pre-open `dtr = False` and `rts = False` so opening the port does not stall the C6 USB-Serial/JTAG stream.
- **AI assistance:** AI coding tools assisted with diagnosing the `pyserial` DTR/RTS stall and drafting the patch; verified on live ESP32-C6 hardware over a 90-second run.

```python
connection = serial.Serial(None, baud, timeout=0.1 if pending is not None else 1, write_timeout=0.5)
connection.dtr = False
connection.rts = False
connection.port = port
with connection as s:
    s.reset_input_buffer()
    discard_pending(pending)
```

I first issued fixed PWM commands to one detached servo on GPIO19, then tested two detached servos with the horizontal image coordinate driving GPIO19 and the vertical coordinate driving GPIO18 using 500–2500 µs commands centered at 1500 µs and an 80 µs/s slew limit (Figure 5).

![November 3 bench setup](fig5_nov3_bench_setup.png)

*Figure 5. November 3 bench setup with an external regulated 5 V servo supply, common ground, and unobstructed detached servo horns.*

**Debug and decision.** I disabled edge rejection for the demonstration and tested whether a heated region touching the image border could still drive motion. The visible centroid remained usable for demonstrating motion, though a partially cropped blob pulls the centroid inward and does not quantify working-tip accuracy at the boundary. The demo requires 0.4 s of usable target before moving and disables both PWM outputs on target loss. Stopping PWM and cutting servo supply remain separate actions.

**Reproduction.** Run `python thermal_cam/tip_servo_demo.py --port COM5` (setup documented in `thermal_cam/MOTOR_DEMO.md`) with other serial viewers closed. Rerunning the software checks passed; assembled arm and calibrated feedback remained pending.

---

## 2026-11-15 — PCB soldering

**Objective.** Solder components onto the mainboard v4 PCB.

**Work completed and observations.**
- **Expected rail targets (`board_v4`):** From the populated feedback dividers ($V_{\rm out} = V_{\rm ref}(1 + R_{\rm upper}/R_{\rm lower})$) on `U10` (`AP63200`, $V_{\rm ref} = 0.8\,\mathrm{V}$) and `U11` (`TPS56837`, $V_{\rm ref} = 0.6\,\mathrm{V}$), the expected bring-up rail voltages are:

$$
V_{\rm logic} = 0.8\,\mathrm{V}\left(1 + \frac{196\,\mathrm{k}\Omega}{62\,\mathrm{k}\Omega}\right) = 3.329\,\mathrm{V}, \qquad
V_{\rm servo} = 0.6\,\mathrm{V}\left(1 + \frac{90.0\,\mathrm{k}\Omega}{10.0\,\mathrm{k}\Omega}\right) = 6.000\,\mathrm{V}.
\tag{8}
$$

- **What was tried:** Helped solder the surface-mount and through-hole components onto the mainboard v4 PCB and checked initial bring-up.
- **What happened:** The board did not work after assembly.
- **What was inferred:** A soldering fault or bridge on one of the surface-mount ICs was preventing normal board power/operation.

**Follow-up.** Debug the soldered PCB by probing rail voltages and inspecting fine-pitch ICs to isolate the faulty circuit.

---

## 2026-11-16 — PCB debug and standalone ESP32-S3 board upload

**Objective.** Debug the soldered mainboard v4 PCB and bring up the standalone thermal demo with detached servos and the board's physical START and E-stop circuit.

**Debugging and rework.**
- **What was tried:** Probed voltages across the board to locate the faulty circuit and inspected the fine-pitch surface-mount chips.
- **What happened / inferred:** Identified a shorted chip, **`U7` (`TPS25730DREFR` USB-C PD controller)** in the top left of the board. We re-pasted `U7` and ran the board through the reflow oven, then re-tested voltages to verify the faulty circuit was resolved.
- **Result:** Board powered up and accepted native USB flashing; I uploaded the standalone tracking firmware to the ESP32-S3 (`U1`) and archived the four flashed binaries to commit to the repository once verified.

**Work recorded.** After programming, the ESP32-S3 runs standalone from the wall supply and performs its own target detection and servo commands. The application incorporates a stale-camera fix that disables PWM while retaining the relay latch so motion can resume when fresh frames and a stable target return. An E-stop or loss of motor power-good or relay sense ends the session and requires another physical START. Table 2 and Figure 6 document the v4 bench connections and power/control paths.

| Table 2. v4 bench connection | Pin or path | Purpose |
| --- | --- | --- |
| J4 | GPIO1 SDA, GPIO2 SCL, plus GND and 3.3 V | MLX90640 frame input |
| J8 | GPIO4 → U3 → J8 pin 3 | Detached servo 1 follows the vertical image axis |
| J9 | GPIO5 → U4 → J9 pin 3 | Detached servo 2 follows the horizontal image axis |
| J6 | Normally closed E-stop circuit | Breaks the hardware relay path |
| SW3 or dual-contact start at J7 | Hardware relay contact plus a GPIO6 start sense | Requests latch and tells firmware about a fresh press |
| Ready inputs | GPIO10 relay sense, GPIO21 motor power-good, GPIO13 E-stop | Conditions for enabling PWM |

![Mainboard v4 power and control paths](fig6_board_v4_power_control.png)

*Figure 6. Mainboard v4 power and control paths used in the standalone demo.*

**Result and follow-up.** Retained the four flashed images (`bootloader.bin`, `partitions.bin`, `boot_app0.bin`, `application.bin`) with their offsets and hashes. Commissioning sequence: verify rails and unobstructed horns with START released, press START, confirm relay and power-good, test 0.4 s target acquisition, then test target removal and physical E-stop separately (confirming E-stop release alone leaves the board idle until another START).

---

## 2026-11-18 — Upload snake-demo firmware to repo

**Objective.** Upload the working standalone snake-demo firmware, flashed binary archive, and host regression tests to the team repo.

**Work completed.** I uploaded the working snake-demo firmware code to `Yubowu25/ece445git` (commit `e37d887`), including the November 16 binaries, `manifest.json`, standalone sketch (`pcb_board_test/pcb_board_test.ino`), state-machine header (`pcb_board_test/board_test_control.h`), wiring instructions, and hardware-interface tests. The manifest specifies ESP32 core 3.3.12, native USB CDC, 16 MB flash, no PSRAM, and flash map `0x0` (bootloader), `0x8000` (partitions), `0xE000` (boot data), and `0x10000` (application).

I added host regression cases (`tests/test_board_test_control.cpp`, `tests/test_tracking_s3.cpp`) covering START held at boot, fresh START, relay readiness, target and camera loss, reacquisition, power loss, and E-stop release without restart. The standalone sketch keeps the 500–2500 µs pulse limits and 80 µs/s slew rate, removes the five-minute timeout, and uses the STATUS LED (`GPIO11`) to separate stale-camera warnings (code 5, relay kept latched) from hard stops (codes 2–4, 6).

**Annotated code excerpt (standalone safety interlock).**
- **Origin:** `Yubowu25/ece445git`, `pcb_board_test/board_test_control.h` (commit `e37d887`, 2026-11-18).
- **Purpose / modification:** Enforces physical START release-then-press debouncing (`30 ms`), relay confirmation (`1 s` timeout), immediate shutdown on E-stop or power-good loss, and recoverable PWM inhibit on camera/target loss.
- **AI assistance:** AI coding tools assisted with drafting the standalone state-machine structure and host regression tests; verified against hardware interlock behavior and unit tests.

```cpp
if (!in.estopHealthy || !in.powerGood) { stop(); return; }
if (state == State::ReleaseStart) {
  if (in.startPressed) timingRelease_ = false;
  else if (!timingRelease_) { timingRelease_ = true; releaseAt_ = now; }
  else if (now - releaseAt_ >= 30) { state = State::WaitStart; relayPermit = true; }
  return;
}
// In State::Active: target/camera loss disables PWM while keeping relay latched
if (!in.relayLatched) { stop(); return; }
const bool target = in.cameraFresh && in.targetValid && std::isfinite(in.u) &&
  std::isfinite(in.v) && in.u >= 0 && in.u <= 31 && in.v >= 0 && in.v <= 23;
if (!target || elapsed > 50) { pwm = false; timingTarget_ = false; return; }
```

**Next verification.** On the assembled arm, verify power rails under load, E-stop cutoff timing, `250 × 250 mm` tracking coverage, settled error, and settling time.

---

## 2026-12-03 — HLR verification testing and demo video

**Objective.** Test the assembled system against all high-level and subsystem requirements and record the demonstration video ahead of Final Demo.

**Work completed and raw observations.** Ran end-to-end bench tests on the fully assembled arm with `board_v4` and recorded the Team 12 demonstration video. Table 3 summarizes what was tested and the observed results.

| Table 3. Requirement | Test Procedure and Observed Result | Status |
| --- | --- | --- |
| `HLR1` / `S2` (≤ 3 px settled error) | Held heated iron stationary under the hood over 5 trials; dashboard showed **~2 px** settled error (~6 mm at ~3 mm/px) | Pass |
| `HLR2` / `M2` (250 × 250 mm coverage) | Moved heated iron along all four edges of a printed 250 × 250 mm square and along an inward spiral to center; inlet tracked the full path | Pass |
| `HLR3` (E-stop ≤ 100 ms, no firmware) | Probed switched servo rail with multimeter while tracking and pressed E-stop; rail dropped **< 0.1 V within 100 ms** (video-timed) and required releasing E-stop + pressing START to resume | Pass |
| `P1` / `P2` (Power rails) | Multimeter readings under operation: **14.9 V** USB-C PD (14.8–15.2 V spec), **6.02 V** servo rail (5.7–6.3 V spec; 6.000 V calc), **3.31 V** logic rail (3.20–3.40 V spec; 3.329 V calc) | Pass |
| `S1` / `S3` (Rate & acquisition) | **7.9 frames/s** over 90 s (127 ms period ≤ 250 ms); acquired heated iron in 40 × 40 mm field within **3 frames (~0.38 s ≤ 1 s)** | Pass |
| `M1` / `M3` (Target loss & settling) | Covering camera or pulling iron out of view stopped motion immediately until target returned; video-timed settling was **≤ 3 s** in all 5 trials | Pass |

![Populated mainboard v4 PCB fitted in enclosure with E-stop](photo_pcb_v4.jpg)

*Figure 7. Populated mainboard v4 PCB (`ECE 445 Group 12 Main Board v4.0`) mounted in the 3D-printed enclosure with the wired NC E-stop switch on the assembled base, showing USB-C PD controller `U7` (top left), buck converters `U10`/`U11`, 6 V relay `K1`, and ESP32-S3 module `U1`.*

![MLX90640 mounted on printed head piece](photo_mlx90640_head.jpg)

*Figure 8. Downward-looking MLX90640 thermal array mounted on the 3D-printed head piece beside the fume inlet.*

![Full assembled arm bench verification setup](photo_assembled_arm.jpg)

*Figure 9. Full assembled two-link arm clamped to the lab bench with the 250 × 250 mm printed test workspace, Weller soldering iron, fume hose, and E-stop enclosure used during HLR verification.*

**Design changes from Design Document to final control firmware.** Earlier entries (11/02–11/18) left camera affine calibration, mechanical horn zeros, and loaded-arm accuracy as open uncertainties. On the assembled arm, joint sag and mounting offsets made fixed analytical calibration sensitive to alignment, so the final `arm_tracker` firmware replaced fixed affine-plus-IK control with a **measured image Jacobian** $J$ ($\mathrm{px/\mu s}$, measured during `PROBE` by stepping one joint at a time across up to four elbow pulse widths) and damped least-squares pulse-width updates ($\lambda = 0.02$, image error $e = z - z_a$ in px, $I$ the $2\times2$ identity matrix):

$$
\Delta p = -(J^\mathsf{T} J + \lambda I)^{-1} J^\mathsf{T} e.
\tag{9}
$$

The final sensing and motion parameters also evolved from the Design Document baseline:
- **Detector:** switched from $\max(80\,^\circ\mathrm{C}, \operatorname{median} + 40\,^\circ\mathrm{C})$ to relative peak-above-background $A + b(P - A)$ ($70\,^\circ\mathrm{C}$ minimum peak $P$, background median $A$, $b = 0.50$, max 150 px) with a one-pixel rim included in the weighted centroid.
- **Motion shaping & centering:** `10 ms` updates capped at $v_{\max} = 140\,\mu\mathrm{s/s}$, $a_{\max} = 350\,\mu\mathrm{s/s}^2$, $k = 4\,\mathrm{s}^{-1}$, with `1.2 px` inner / `3.0 px` outer hysteresis centering zones and delayed pose lookup (`90 ms` camera lag, `70 ms` servo lag) or calibrated feedback.
- **Joint supervision:** added persistent calibrated-feedback mismatch protection (`60 µs` for `800 ms`) that withdraws the relay permit and enters `FAULT`.

**Remaining uncertainties and operating margins.** All three HLRs and supporting subsystem checks passed, leaving only quantified margins:
- **Positioning margin:** `~2 px` settled error leaves `1 px` (`~3 mm`) margin against `HLR1` (`3 px`); $\pm 0.5^\circ$ of joint play shifts the inlet by up to $6.55\,\mathrm{mm}$, which the head-mounted thermal array observes and corrects in closed loop.
- **Torque margin:** shoulder demand is $53\%$ of the FS5115M-FB $1.52\,\mathrm{N\cdot m}$ stall torque in the design load case ($36\%$ under the $140\,\mu\mathrm{s/s}$, $350\,\mu\mathrm{s/s}^2$ firmware limits), rising to $70\%$ ($1.06\,\mathrm{N\cdot m}$) under $1.0\,\mathrm{N}$ hose drag.
- **Mechanical & optical bounds:** full-extension sag against the $\pm 4\,\mathrm{mm}$ design allowance (reduced by moving to metal servo horns), elbow travel over $66^\circ\text{–}145^\circ$, and FOV sensitivity to manual sensor height $h$.

**Follow-up.** Present the working system at Final Demo.

---

## 2026-12-04 — Final Demo

**Objective.** Complete the ECE 445 Final Demo with the assembled Automatic Solder Fume Extractor Positioning System.

**Result.** Demonstrated live thermal tracking across the $250 \times 250\,\mathrm{mm}$ workspace, target-loss stopping, and hardware E-stop servo power cutoff. All three high-level requirements passed.

**Follow-up.** Finish the final presentation slides and final report.

---

## 2026-12-08 — Final presentation

**Objective.** Present Team 12's final design, sensing/control implementation, and verification results.

**Work completed.** Delivered Team 12's final presentation covering the sensing, control firmware, and verification testing sections.

**Follow-up.** Finalize and submit the written Final Report.

---

## 2026-12-09 — Final report

**Objective.** Finalize and submit the Team 12 ECE 445 Final Report.

**Work completed.** Submitted the Final Report (December 9, 2026), documenting our design evolution, sensing and control implementation, verification results, parts/labor costs, weekly schedule, and ethical/safety scope (IEEE Code of Ethics I.1 / I.5, ISO 13850, OSHA 29 CFR 1910.212 — reporting only measured positioning and electrical cutoff without unmeasured fume-capture health claims).

---

## References

1. Health and Safety Executive, "Controlling health risks from rosin (colophony)-based solder flux fume," INDG249. https://www.hse.gov.uk/pubns/indg249.htm
2. Adafruit Industries, "Adafruit MLX90640 IR Thermal Camera Breakout – 55 Degree," product 4407. https://www.adafruit.com/product/4407
3. Pololu Robotics and Electronics, "FEETECH High-Torque Servo FS5115M-FB with Position Feedback," item 3443. https://www.pololu.com/product/3443
4. Texas Instruments, "TPS25730D Highly Integrated Standalone USB Type-C and Power Delivery Controller," datasheet, Dec. 2022. https://www.ti.com/lit/ds/symlink/tps25730.pdf
5. Diodes Incorporated, "AP63200 3.8V to 32V Input, 2A Low IQ Synchronous Buck Converter," datasheet, Nov. 2019. https://www.diodes.com/assets/Datasheets/AP63200-AP63201-AP63203-AP63205.pdf
6. Texas Instruments, "TPS56837 4.5V to 28V Input, 8A Synchronous Buck Converter," datasheet, Jul. 2022. https://www.ti.com/lit/ds/symlink/tps56837.pdf
7. TE Connectivity, "RT2 Power PCB Relay RT424006 Datasheet." https://www.te.com/usa-en/product-1-1393243-3.html
8. Espressif Systems, "ESP32-S3 Hardware Design Guidelines," ver. 1.1. https://www.espressif.com/sites/default/files/documentation/esp32-s3_hardware_design_guidelines_en.pdf
9. IEEE, "IEEE Code of Ethics," IEEE Policies, sec. 7.8. https://www.ieee.org/about/corporate/governance/p7-8.html
10. ISO 13850:2015, *Safety of Machinery — Emergency Stop Function — Principles for Design*, Nov. 2015. https://www.iso.org/standard/59970.html
11. OSHA, "General requirements for all machines," 29 CFR 1910.212. https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.212
