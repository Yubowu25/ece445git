# 2026-10-10

- Objective: bring up the MCU toolchain and verify the thermal camera streams frames before starting mechanical design.
- Set up the ESP32-C6-DevKitC-1 toolchain (arduino-cli + esp32 core, esptool) and flashed a hello sketch over native USB.
- Wired the MLX90640 thermal camera over I2C (GPIO23/22) and got 32×24 frames streaming at 8 fps to a local web viewer: `thermal_cam/`.
- Data rate check: 32 x 24 = 768 pixels/frame, 2 bytes each, so 768 * 2 * 8 fps = ~12.3 kB/s — well within I2C fast-mode bandwidth.

# 2026-10-14

- Objective: produce a first printable joint design to validate servo mounting dimensions and print tolerances.
- Created the first design for joints and printed them out. Referenced file(s) are labeled "Joint1"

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

# 2026-11-04

- Objective: address joint sag and the weak servo-to-joint connection seen in the assembled arm.
- New design drafts for handling the sagging issue as well as improving the connection between servo and joint
- The new design has added rivets matching the servo's rivets, and have been live tested to be the strongest fit yet
- Note: sag worsens as the arm extends, since torque at a joint = load weight x horizontal distance from the joint, so the outer joints need the stiffest connections.

# 2026-11-12

- Objective: further reduce sag with a redesigned joint geometry and mount the sensor head.
- New design, "fork" style connections for servo joints in order to reduce sag, design finished and printed
- Decision: the fork style supports the joint on both sides of the servo output, halving the bending load on any single connection point.
- Designed and printed the "head" piece that holds the thermal camera and fume hood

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
- Tuned the PCB to the physical setup of the arm and visual location of the soldering iron resulting in accurate tracking of the hot tip
- Test: verified the arm tracks the iron's hot tip across the workspace after tuning.

# 2026-12-08

- Objective: deliver the final presentation and begin final documentation.
- Final presentation
- Final report writing and work
