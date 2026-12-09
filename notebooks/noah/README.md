# 2026-10-10

- Set up the ESP32-C6-DevKitC-1 toolchain (arduino-cli + esp32 core, esptool) and flashed a hello sketch over native USB.
- Wired the MLX90640 thermal camera over I2C (GPIO23/22) and got 32×24 frames streaming at 8 fps to a local web viewer: `thermal_cam/`.

# 2026-10-14

- Created the first design for joints and printed them out. Referenced file(s) are labeled "Joint1"

# 2026-10-29

- Fixed the first design issues (cables of the servos not accounted for, better tolerancing on washers) and printed and assembled

# 2026-11-02

- Base design and base joint connector designed and printed
- Tested and verified the servos are able to move while attached to the joints

# 2026-11-03

- Fixes for base and joint connector, designed and printed
- Assembled all existing parts of the arm

# 2026-11-04

- New design drafts for handling the sagging issue as well as improving the connection between servo and joint
- The new design has added rivets matching the servo's rivets, and have been live tested to be the strongest fit yet

# 2026-11-12

- New design, "fork" style connections for servo joints in order to reduce sag, design finished and printed
- Designed and printed the "head" piece that holds the thermal camera and fume hood

# 2026-11-16

- Arm assembled with metal servo horns supporting the joints (lowest sag seen so far)
- PCB tested with fully assmbled and extended arm, all components work as expected

# 2026-11-17

- Designed and printed wire through holes for all joints
- Cut and crimped wires for the full final arm setup
- Assembled clean wire-routed arm and tested again with PCB for full functionality

# 2026-11-18

- Designed the new base, PCB, and E-stop mount
- Tuned the PCB to the physical setup of the arm and visual location of the soldering iron resulting in accurate tracking of the hot tip

# 2026-12-08

- Final presentation
- Final report writing and work