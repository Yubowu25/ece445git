# ECE 445 Lab Notebook - Noah Zhang

Team 12: Automatic Solder Fume Extractor Positioning System

Fall 2026

# 2026-09-15

- Objective: finalize the project proposal with the team.
- Worked on the project proposal for the automatic solder fume extractor positioning system (two-link arm moves a fume hood to follow the soldering iron, thermal camera detects the hot tip).
- My focus areas going forward: mechanical arm design/printing and MCU + thermal camera bring-up.

# 2026-09-24

- TA meeting and discussion.

# 2026-09-29

- Objective: get mainboard v1.0 to a reviewable state and contribute to the design document.
- Drafted the mainboard v1.0 schematic and layout in KiCad (first board revision; reviewed by Yubo on 9/30 and submitted for ordering).
- Worked on my sections of the design document.

# 2026-10-01

- TA meeting and discussion.

# 2026-10-05

- Objective: prepare for the Design Review.
- Design Review preparations: went over the design document requirements and the arm/power numbers with the team.

# 2026-10-07 — Design Review

- Design Review with the team.
- Power budget (shared team result): with combined servo current 6 A at 6 V, buck efficiency 90%, and 3 W for other electronics, P_in = (6 * 6)/0.90 + 3 = 43 W, which fits the 15 V / 3 A = 45 W USB-C PD input.
- Linear regulator comparison: dropping 15 V to 6 V at 2 A would dissipate (15 - 6) * 2 = 18 W in the regulator, so switching bucks were chosen for the servo and logic rails.
- Servo decision: FEETECH FS5115M-FB (1.52 N·m stall at 6 V) with analog position feedback [R1]; estimated shoulder load 0.813 N·m, about 53% of stall. Full arm geometry, torque, and power calculations are in the team design document [R6].

![System block diagram](images/system_block_diagram.png)

Figure: post-Design-Review system block diagram (shared team figure).

# 2026-10-08

- TA meeting and discussion.

# 2026-10-10

- Objective: bring up the MCU toolchain and verify the thermal camera streams frames before starting mechanical design.
- Set up the ESP32-C6-DevKitC-1 toolchain (arduino-cli + esp32 core, esptool) [R3] and flashed a hello sketch over native USB.
- Wired the MLX90640 thermal camera [R2] over I2C (GPIO23/22) and got 32×24 frames streaming at 8 fps to a local web viewer: `thermal_cam/`.
- Data rate check: 32 x 24 = 768 pixels/frame, 2 bytes each, so 768 * 2 * 8 fps = ~12.3 kB/s — well within I2C fast-mode bandwidth.

# 2026-10-13

- Objective: design the first joint parts and check fit with the servos.
- Designed and started printing joint parts on the ECE open lab Prusa MK4 (PLA).
- Initial fitting of the joint design with the FS5115M servos and PVC links, prior to the breadboard demo.

![Prusa MK4 printing joint parts](images/prusa_mk4_printing.png)
![Initial joint and motor fitting](images/joint_motor_fitting_1.png)
![Initial joint and motor fitting, on link](images/joint_motor_fitting_2.png)

Parts printed in PLA [R4]; links are 1 in. schedule 40 PVC pipe [R5].

# 2026-10-14 — Breadboard Demo

- Objective: produce a first printable joint design to validate servo mounting dimensions and print tolerances.
- Created the first design for joints and printed them out. Referenced file(s) are labeled "Joint1"
- Assembly tested live with the ESP32 DevKit, developed and debugged.
- Breadboard demo with the TA: showed live MLX90640 thermal camera output as a proof of concept for iron detection — clear contrast between the hot target and the ambient bench.
- TA approved the thermal camera approach and use case.
- Shared sizing note from the demo discussion: each FS5115M-FB can burst above 3 A at 6 V, which drove the single USB-C PD input design (43 W estimate, see 10/7).

# 2026-10-15

- TA meeting and discussion. PCB and component orders confirmed and submitted.

# 2026-10-29

- Objective: revise Joint1 based on problems found during first assembly attempt.
- Fixed the first design issues (cables of the servos not accounted for, better tolerancing on washers) and printed and assembled
- Decision: added clearance channels for servo cables rather than rerouting wiring externally.

# 2026-11-02

- Objective: design the base and verify servos can actuate under the joint structure.
- Base design and base joint connector designed and printed
- Tested and verified the servos are able to move while attached to the joints
- Test: commanded each servo through its range while mounted; checked for binding or interference with the printed joints.

# 2026-11-03

- Objective: integrate all printed parts into a full arm assembly.
- Fixes for base and joint connector, designed and printed
- Assembled all existing parts of the arm

# 2026-11-04 — Progress Demo

- Objective: address joint sag and the weak servo-to-joint connection seen in the assembled arm.
- New design drafts for handling the sagging issue as well as improving the connection between servo and joint
- The new design has added rivets matching the servo's rivets, and have been live tested to be the strongest fit yet
- Note: sag worsens as the arm extends, since torque at a joint = load weight x horizontal distance from the joint, so the outer joints need the stiffest connections.
- Progress demo with the TA.
- Demoed the current state of the arm mechanics alongside the team's sensing and firmware progress.

# 2026-11-10

- Objective: size the head piece around the fume extractor.
- Measured the lab fume extractor unit and its hose to size the hood/head piece before designing it.

![Lab fume extractor unit](images/fume_extractor_unit.png)

# 2026-11-12

- Objective: further reduce sag with a redesigned joint geometry and mount the sensor head.
- New design, "fork" style connections for servo joints in order to reduce sag, design finished and printed
- Decision: the fork style supports the joint on both sides of the servo output, halving the bending load on any single connection point.
- Designed and printed the "head" piece that holds the thermal camera and fume hood
- Tested for style connections and deemed them not the right direction to go due to remaining instability and added friction to the joints.

# 2026-11-15

- Objective: check sag of the metal servo horn joints at full extension.
- Sag test of the metal servo horn design with the arm held at full extension; deflection visibly lower than the plastic-horn build.

![Metal servo horn sag test](images/metal_horn_sag_test.png)

# 2026-11-16

- Objective: final structural assembly and first full-system electrical test.
- Arm assembled with metal servo horns supporting the joints (lowest sag seen so far)
- Decision: metal horns replaced plastic ones to stiffen the servo-joint interface.
- PCB tested with fully assmbled and extended arm, all components work as expected
- Test: ran the PCB with the arm fully extended (worst-case load and wire reach); no failures observed.

# 2026-11-17

- Objective: clean up wiring for the final arm configuration and re-verify functionality.
- Designed and printed wire through holes for all joints
- Cut and crimped wires for the full final arm setup
- Assembled clean wire-routed arm and tested again with PCB for full functionality

# 2026-11-18

- Objective: finalize mounting hardware and calibrate tracking to the physical setup.
- Designed the new base, PCB, and E-stop mount
- The new base design has non-symmetrical legs that extend further in one direction (the intended working direction of the arm) to optimize the support it can provide (no longer tips over when arm is fully extended) while remaining within the limits of the PRUSA MK4S print bed size.
- Printed the new base, PCB case, and E-stop mount
- Fully assembled the arm with all elements (head, base, joints, PCB, etc.).
- Tuned the PCB to the physical setup of the arm and visual location of the soldering iron resulting in accurate tracking of the hot tip
- Test: verified the arm tracks the iron's hot tip across the workspace after tuning. Tuning not actually successful nor accurate due to faulty elbow servo.
- Debugging the elbow servo:
  - Symptom: the servo did not turn when given a command to turn, and got extremely hot when it did move.
  - Tested the servo moving with and without the wire extensions — behavior unchanged, ruling out signal integrity through the extended wiring.
  - Attached the servo to both servo ports on the PCB — the fault followed the servo to both ports, while the other servo worked fine. If software were the cause, switching the elbow servo onto the working servo's output port would have fixed it, so this ruled out software and the board's output channels.
  - Conclusion: fault is internal to the servo itself (mechanical), not the wiring, board, or firmware.
- Ordered an identical replacement FS5115M-FB [R1]. (The replacement worked perfectly with no software changes — see 11/30.)

# 2026-11-19 — Mock Demo

- Mock demo with the TA: showed the current prototype. TA meeting and discussion.
- My remaining work identified: wiring clean-up on the arm and supporting the tracking firmware tuning.
- Discussion on the mechanical failure in the first elbow servo
- Received advice on intertwining ground with signal wires for signal integrity

# 2026-11-30

- Objective: prepare mock presentation slides and start final firmware tuning.
- Prepared and practiced my mock presentation slides (arm mechanical design sections).
- Started final firmware tuning and debugging for tracking on the assembled arm.
- Re-assembled the entire arm with better signal integrity practices and the new servo that arrived over Thanksgiving break.

# 2026-12-01 — Mock Presentation

- Gave the mock presentation with the team.
- Feedback: cut down the technical depth to fit the time slot, and engage the audience more instead of reading slides.

# 2026-12-02

- Objective: finalize the firmware that accurately tracks the hot tip.
- Programmed and tuned the pre-tuned arm firmware: `arm_tracker_pretuned/arm_tracker_pretuned.ino` on the `temptuning` branch. It bakes in the measured mounting values (camera rotation/mirror, mm per pixel, straight-elbow pulse width) so the arm tracks without a calibration pass on boot.
- Verified on the bench through the web UI: spot held ~3 px from aim at ~230 °C peak, camera at 7.9 fps.
- Final mounting constants baked into the pre-tuned firmware: camera rotation 180° with mirror, BASE_DIRECTION +1, ELBOW_DIRECTION +1, 8.1 mm per pixel, arm straight at elbow 1589 µs.

![FumeArm web UI in pre-tuned mode](images/fumearm_ui_pretuned.png)
![Firmware tuning bench setup](images/firmware_tuning_bench.png)

# 2026-12-04 — Final Demo

- Final demo of the full system: live thermal tracking across the 250 x 250 mm workspace, target-loss stopping, and hardware E-stop servo power cutoff. All three high-level requirements passed.
- My part: the arm mechanics, setting up the demo space, answering questions on both mechanical and firmware subsystems.

![Final demo bench setup](images/final_demo_bench_setup.png)

# 2026-12-08

- Objective: deliver the final presentation and begin final documentation.
- Final presentation
- Final report writing and work

# 2026-12-09

- Objective: finish the final report.
- Finalized my sections of the final report (mechanical design) and archived the final arm STL models in the repo.
- Backfill and update on missing days in the notebook, also improving existing notebook entries with more updates.

# References

- **[R1]** FEETECH, *FS5115M-FB servo specification*; Pololu, *FEETECH High-Torque Servo FS5115M-FB with Position Feedback* (item 3443). [Specification](https://www.gotronic.fr/pj2-fs5115m-fb-specs-3236.pdf), [product page](https://www.pololu.com/product/3443).
- **[R2]** Melexis, *MLX90640 32×24 IR Array* datasheet; Adafruit, *MLX90640 IR Thermal Camera Breakout – 55 Degree* (product 4407). [Datasheet](https://www.melexis.com/en/documents/documentation/datasheets/datasheet-mlx90640), [breakout](https://www.adafruit.com/product/4407).
- **[R3]** Espressif Systems, *ESP32-C6-DevKitC-1 User Guide*. [User guide](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32c6/esp32-c6-devkitc-1/user_guide.html).
- **[R4]** Prusa Research, *PLA material guide* (parts printed on Prusa MK4 printers in the ECE open lab). [Material guide](https://help.prusa3d.com/article/pla_2062).
- **[R5]** ASTM D1785, *Standard Specification for Poly(Vinyl Chloride) (PVC) Plastic Pipe, Schedules 40, 80, and 120* — 1 in. schedule 40 PVC used for the arm links. [Standard](https://www.astm.org/d1785-21.html).
- **[R6]** Team 12, *ECE 445 Design Document: Two Servo PVC Arm* — arm geometry, torque, deflection, and power budget calculations. [Design document](<../../resources/ECE 445 Design Document_ Two Servo PVC Arm.pdf>).
