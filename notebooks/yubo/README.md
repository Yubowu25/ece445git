# ECE 445 Lab Notebook - Yubo Wu

Team 12: Automatic Solder Fume Extractor Positioning System

Fall 2026

Dates are in Central time.

## 8/27 - Project ideas

**Objective:** choose a project idea for senior design.

Discussed a pool cue aiming aid, active guidance cane, flying sunshade, self-balancing bicycle, and an automatic solder fume extractor. The professor had concerns about the safety and scope of the flying sunshade, so we dropped that idea.

Decided to work on the fume extractor. A stationary hood needs to be moved as the soldering location changes. Our idea is to have an arm move the hood to follow the soldering iron, using an external extractor for airflow.

Next step is figuring out how to detect the iron and what kind of arm to use.

## 8/28

**Objective:** simplify the project based on feedback.

The original camera/computer vision and robotic arm idea seems too complex for one semester. Discussed reducing the number of moving axes by dropping the vertical axis and using a thermal sensor instead of a laptop with a visible-light camera. Need to check if the thermal sensor can locate the soldering iron reliably, and identify potential sensor candidates.

## 9/1

**Objective:** choose an arm layout.

Discussed using a horizontal two-link SCARA arm design. Read a SCARA overview [R13](#r13) and looked at three example designs [R14](#r14), [R15](#r15), [R16](#r16).

Looked at adapting one of the existing designs instead of making everything from scratch.
Bearings would carry the arm weight rather than the motor shafts. Need motor and load estimates before choosing drivers and a supply.

## 9/3

**Objective:** work out an initial system design.

Considering an MLX90640 32 x 24 thermal camera, ESP32-S3, and three NEMA 17 stepper axes with TMC2209 drivers. Shoulder and elbow would move the hood horizontally, with a lead screw for height. Also considered a VL53L1X distance sensor for height measurement.

Discussed adapting a SCARA arm without the wrist/gripper. The electrical design would need homing switches, E-stop, and a way to prevent the vertical axis from dropping.

Need to check motor torque and whether the thermal camera can distinguish the iron from other hot objects. Worked on the initial system design for project approval. Sensor reference: [R7](#r7).

## 9/18

**Objective:** simplify the motor and mechanical design.

Compared NEMA 17 and NEMA 23 motors and the cost of motors/drivers/reductions to try and remain within budget. Discussed using two positional RC servos instead, with bearings and shafts supporting each joint. Considering RDS51150-class servos around 12 V and roughly 400 mm links.

Also discussed removing the motorized Z axis and adjusting the height manually. This would remove one motor and driver. Need to check torque and dimensions before deciding on these parts.

## 9/21

**Objective:** check MCU memory requirements.

Looked at using an STM32F103C8T6. It only has about 20 KB SRAM, so thermal frames and calibration data could use a large part of the available memory. Need to avoid keeping unnecessary copies of the frame data. ESP32-S3 is another option with more memory.

## 9/28

**Objective:** define the controller interfaces and draft the first KiCad schematic.

Specified two servo PWM outputs, an I²C interface for the MLX90640, protected input power, 3.3 V logic, servo supply monitoring, programming access, and test points. Reviewed which components could come from the ECE storeroom. Project chats report that the early schematic passed ERC and a pin-to-net audit. Those checks applied to that revision.

## 9/30

**Objective:** review board V1 and submit files for ordering.

Design review for board V1 design from Noah. Did some manual routing cleanup, generated Gerber files, checked PCBWay compatibility, and submitted files to the TA for ordering. Additionally Noah ordered PCBs for our sensor breakout boards.

The TA flagged that H1–H4 did not appear as drilled holes. The follow-up was to inspect the drill outputs alongside the copper layers and board outline before resubmitting. The correspondence does not confirm a corrected submission that day.

## References

<a id="r7"></a>
**[R7]** Melexis, *MLX90640 32 x 24 IR Array*, datasheet; Adafruit Industries, *MLX90640 IR Thermal Camera Breakout - 55 Degree*, product 4407. [Sensor datasheet](https://www.melexis.com/en/documents/documentation/datasheets/datasheet-mlx90640), [breakout](https://www.adafruit.com/product/4407).

<a id="r13"></a>
**[R13]** Wikipedia contributors, *SCARA*, Wikipedia, revision dated September 4, 2025. [Article revision](https://en.wikipedia.org/w/index.php?title=SCARA&oldid=1309512488).

<a id="r14"></a>
**[R14]** How To Mechatronics, *SCARA Robot | How To Build Your Own Arduino Based Robot*, YouTube video, October 2, 2020. [Video](https://www.youtube.com/watch?v=1QHJksTrk8s).

<a id="r15"></a>
**[R15]** Caden Kraft, *SCARA Robotic Arm*, project write-up, April 8, 2025. [Project page](https://cadenkraft.com/scara-robotic-arm/).

<a id="r16"></a>
**[R16]** u/Yoni_bravo, *Building a sub-$200, highly functional 3D-printed SCARA robotic arm*, Reddit, r/robotics, November 25, 2025. [Discussion post](https://www.reddit.com/r/robotics/comments/1p6gqan/building_a_sub200_highly_functional_3dprinted/).
