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

## 10/1-10/2

**Objective:** finish Design Document.

Worked on the design document. Discussed simplifying the system to two servo-driven PVC links with manual height adjustment. This removes the third motor and its driver from the electrical design.

Helped finish the [design document](<../../resources/ECE 445 Design Document_ Two Servo PVC Arm.pdf>). This design uses HPS-4518SG servos on a 5 V supply. The thermal sensor is mounted on the hood.

Design requirements:

- Detect the heated tip within 1 second of entering the central 40 x 40 mm camera field.
- Keep horizontal tracking error within 30 mm for iron motion up to 30 mm/s, after startup.
- Cover x = 150-400 mm and y = -125 to +125 mm from the shoulder.
- Keep inlet height at 80 +/- 10 mm above the work surface.
- Hardware E-stop should interrupt motor power within 100 ms, independently of firmware. Releasing it should require a new START before motion resumes.

These still need to be tested with the hood and hose installed.

The arm geometry, torque, and deflection calculations are in the design document. My PCB needs to supply the selected servos and keep logic power on when the E-stop cuts motor power.

The materials estimate is $241.17, above the roughly $150 parts budget we discussed. Need to use shop parts where possible and check distributor prices before ordering.

## 10/7 - Design Review

**Objective:** prepare for design review and check feasibility.

Discussed why an automatically positioned inlet is useful compared with a stationary hood or a reflow oven. Our project is about following the soldering location during hand soldering. We are not measuring filtration efficiency or exposure reduction.

Reviewed the power budget and E-stop behavior for the PCB redesign. Also discussed motor load and thermal sensing, since these affect the supply and camera connections.

## 10/13

**Objective:** redesign our PCB, based on feedback from the design review.

Reviewed schematic revision 3.2 and the initial layout, which had about 75 footprints but no routed tracks or copper zones yet. Disabling PWM does not cut power to the servos, so we need a hardware motor cutoff.

Compared 5 V USB-only power with USB for logic and a separate regulated servo supply. The USB input provided 15 W at 5 V and 3 A, and the earlier USB servo branch was limited to about 2 A. The review revision kept the external supply option.

Worked on a normally closed E-stop circuit with a relay. The relay keeps servo current out of the E-stop wiring. Opening the E-stop loop removes the coil supply, and a new START press should be required after release. The sense circuit monitors the coil supply node. To verify that the contacts opened, measure voltage at the servo outputs.

## 10/14 - Breadboard Demo

**Objective:** continue the PCB redesign work.

Compared a separate regulated 6 V adapter with a USB-PD design that could run the complete board from one source. The PD design would power 3.3 V logic from a 5 V connection for programming and enable the 6 V motor rail only when enough input voltage was available.

The project chats reported bursts above 3 A per FS5115M-FB servo at 6 V. The manufacturer lists 1.5 A stall current at 6 V [R9](#r9). The reported burst figure still needed a bench check. For sizing, we used an illustrative 6 A combined motor load. At 6 V that is 36 W of output. At 90% buck efficiency plus a 3 W allowance for other electronics, the input estimate was 43 W, leaving 2 W against the 45 W USB-PD budget. Simultaneous peak current and sustained thermal performance still needed testing.

**Equation (1):** linear-regulator comparison. At an illustrative 2 A load, dropping 15 V to 6 V with a linear regulator would dissipate $P = (15 - 6) \times 2 = 18\ \mathrm{W}$ in the regulator. That heat load favors a switching regulator for the servo rail.

The servo selection also compared an estimated 0.386 N·m shoulder load, including assumed hose drag, with a 0.49 N·m working torque assumption at 6 V. That gave a ratio of about 1.27. The FEETECH sheet quotes peak stall torque, so the working torque assumption still needed validation [R9](#r9). The fourth servo wire provides position feedback, which led to two analog conditioning channels for the ESP32.

**Equation (2):** feedback divider and input filter. R58/R59 and R61/R62 use 330 kΩ over 220 kΩ, giving a gain of $220/(330+220) = 0.40$. A hypothetical 6 V feedback input would produce 2.4 V. The divider's equivalent resistance is 132 kΩ. With 10 nF at each divider node (C42/C44), $\tau = RC = 1.32\ \mathrm{ms}$ and $f_c = 1/(2\pi RC) \approx 121\ \mathrm{Hz}$, assuming negligible servo source resistance and op-amp loading. The TLV9002 followers isolate the dividers from the ADC inputs [R11](#r11).

Rebuilt the KiCad hierarchy to group related circuits. Reviewed relay and connector placement, wider motor traces, separation of motor-current paths from logic, shorter switching loops, and a back-layer ground zone. Need to refill the zone and run KiCad checks after routing.

## 10/15-10/16

**Objective:** finish board V3.3 for the Round 3 order.

Reviewed the MCU placement and footprint, two-layer power routing and ground return, fine-pitch solder-mask and paste openings, PWM and relay states during reset, and the 2 oz copper assumption. This revision has about 138 footprints, with about 128 fitted parts. Load regulation, temperature rise, and startup behavior still needed bench checks.

Submitted the V3.3 Gerbers for Round 3 on October 15. V3.3 implemented the single-input USB-C PD design evaluated on October 14, with separate 3.3 V logic and 6 V motor supplies. It also included the relay/E-stop circuit, PWM buffers, and servo feedback conditioning. The TA confirmed adding the board to the order. Also submitted the ECE Services Shop order; TA said the shop parts were processed for the lab. Used free shop parts where available and requested inductor samples to reduce cost.

**PWM interlock.** Q2 and Q3 pull the active-low enable of U3/U4 low when both the firmware enable and voltage at the relay coil supply node are present [R11](#r11), [R19](#r19). When the buffers are disabled, the pull-downs on the servo command lines hold them low. Coil supply voltage and relay contact position are separate checks.

## 10/17

**Objective:** make PCB BOM, order components.

Identified components to source from Mouser or DigiKey based on stock. Reported placing the Mouser order and submitting the DigiKey request through CFOP. Reviewed the normally closed off-board E-stop connection through J6 and the K1 requirements for a 6 V coil and contacts sized for the combined servo load [R10](#r10).

The DigiKey order lists 39 lines and 103 parts, with a $58.16 subtotal. This does not include the Mouser order or other project costs. Tracking fitted quantities, spares, and sources in the [BOM](<../../resources/ECE445_board_BOM - MASTER BOM.csv>). Still need to track the Coilcraft samples and distributor shipments.

## References

<a id="r7"></a>
**[R7]** Melexis, *MLX90640 32 x 24 IR Array*, datasheet; Adafruit Industries, *MLX90640 IR Thermal Camera Breakout - 55 Degree*, product 4407. [Sensor datasheet](https://www.melexis.com/en/documents/documentation/datasheets/datasheet-mlx90640), [breakout](https://www.adafruit.com/product/4407).

<a id="r9"></a>
**[R9]** FEETECH, *FS5115M-FB Specification*; Pololu, *FEETECH High-Torque Servo FS5115M-FB with Position Feedback*. [Specification](https://www.gotronic.fr/pj2-fs5115m-fb-specs-3236.pdf), [product reference](https://www.pololu.com/product/3443). Other servo considered: Hiwonder, [HPS-4518SG specification](https://www.hiwonder.com/products/hps-4518sg), as used in the October 2 design document.

<a id="r10"></a>
**[R10]** TE Connectivity, *RT424006*, product 6-1393243-1. [Relay specification](https://www.te.com/en/product-6-1393243-1.html).

<a id="r11"></a>
**[R11]** Texas Instruments, *TLV900x Operational Amplifiers* and *SN74LVC1G125 Single Bus Buffer Gate*. [Designed op-amp](https://www.ti.com/lit/ds/symlink/tlv9002.pdf), [PWM buffer](https://www.ti.com/lit/ds/symlink/sn74lvc1g125.pdf).

<a id="r13"></a>
**[R13]** Wikipedia contributors, *SCARA*, Wikipedia, revision dated September 4, 2025. [Article revision](https://en.wikipedia.org/w/index.php?title=SCARA&oldid=1309512488).

<a id="r14"></a>
**[R14]** How To Mechatronics, *SCARA Robot | How To Build Your Own Arduino Based Robot*, YouTube video, October 2, 2020. [Video](https://www.youtube.com/watch?v=1QHJksTrk8s).

<a id="r15"></a>
**[R15]** Caden Kraft, *SCARA Robotic Arm*, project write-up, April 8, 2025. [Project page](https://cadenkraft.com/scara-robotic-arm/).

<a id="r16"></a>
**[R16]** u/Yoni_bravo, *Building a sub-$200, highly functional 3D-printed SCARA robotic arm*, Reddit, r/robotics, November 25, 2025. [Discussion post](https://www.reddit.com/r/robotics/comments/1p6gqan/building_a_sub200_highly_functional_3dprinted/).

<a id="r19"></a>
**[R19]** onsemi, *KST2222A NPN Epitaxial Silicon Transistor* (Q1) and *SS13FL/SS14FL Surface Mount Schottky Barrier Rectifier* (D1 and D3). [Transistor datasheet](https://www.onsemi.com/download/data-sheet/pdf/kst2222a-d.pdf), [Rectifier datasheet](https://www.onsemi.com/download/data-sheet/pdf/ss14fl-d.pdf).
