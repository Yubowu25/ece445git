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

## 10/22

**Objective:** adapt the V3.3 board for the free ESP32-S3-WROOM-1-N16 from the ECE Shop.

V4 was primarily a module swap from V3.3. Replaced the external-antenna ESP32-S3-WROOM-1U with the onboard-antenna ESP32-S3-WROOM-1-N16, updated the footprint, and moved nearby passives to give the antenna clearance [R5](#r5), [R6](#r6). Sent a Gerber package to the TA for the extra PCB ordering round. The correspondence confirms the handoff but does not identify the exact board revision in the attachment.

The layout has 732 tracks and 158 vias, with motor routes around 2-2.5 mm wide. Need to check copper thickness, connector ratings, and the rest of the motor power path too.

Also discussed a smaller backup board using USB for logic power and a separate 6 V bench supply for the motors. The backup remained unrouted.

## 10/26

**Objective:** plan board assembly.

Plan to stencil solder paste and reflow the SMD parts first, then hand solder the connectors, headers, and relay. Need to check diode polarity, IC pin 1, and connector orientation before reflow. The small USB/PD packages will be hard to inspect underneath.

## 10/29

**Objective:** review the board and make a bring-up plan.

Checked power distribution and whether the motor outputs stay off during reset. Plan to check for shorts before powering it, then test logic power and programming before enabling the motor rail. Relay, PWM, and individual servo tests should come before running the full arm.

Remaining checks included rail voltages under load, peak servo current, converter temperature, footprint fit, antenna clearance, and deliberate restart after an E-stop.

## 11/2

**Objective:** re-place Mouser order for our PCB components.

Our Mouser order, initially placed on October 17, had been stalled for weeks because the original D4 Schottky diode, BAT54WS-7-F [R17](#r17), went out of stock before the order could be placed. Placed a new Mouser order with BAT54WS-TP [R17](#r17), which was in stock.

## 11/3

**Objective:** collect free parts for the board from ECE Shop.

Following our BOM sheet, collected headers, LEDs, transistors, and terminals for board assembly from the free part drawers in the ECE shop.

## 11/4 - Progress Demo

**Objective:** finish individual progress report.

Finished my [individual progress report](<../../resources/Individual Progress Report.pdf>). Documented the USB-PD input, 3.3 V and 6 V converters, ESP32/camera connections, PWM buffers, feedback, and relay/E-stop. We have not assembled the PCB yet because of the parts delay. Need to get assembly and testing done before the mock demo.

The V3.3 design submitted in Round 3 uses a USB-C PD input of up to 15 V to feed separate logic and motor bucks. The relay switches servo power while the logic stays on. Figure 1 shows that design as carried forward into V4 with the onboard-antenna ESP32 module.

```mermaid
flowchart LR
    C[USB-C J5] --> P[U7 PD sink and power switch]
    P --> B[TP2 PD_BUS]
    B --> L[U10 logic buck]
    L --> M[TP3 3.3 V / ESP32 / camera]
    B --> V[U11 motor buck / TP4 raw 6 V]
    V --> F[F1 and K1 switched power]
    F --> S[J8/J9 servo power]
    E[NC E-stop / START / hold contact] --> K[K1 coil circuit]
    A[ESP32 ARM_PERMIT] --> Q[Q1 coil driver]
    Q --> K
    M --> W[U3/U4 PWM buffers]
    W --> S
    S --> D[Feedback divider and U12]
    D --> M
```

**Figure 1:** V3.3 controller architecture shown on V4, based on the V4 schematic and progress report. Ground connections omitted for clarity.

![Logic and motor power conversion schematic](figures/power-conversion.png)

**Figure 2:** power conversion carried over from V3.3, from progress report printed page 3, original Figure 3. Separate bucks supply 3.3 V logic and raw 6 V motor power.

For both bucks:

$$
V_{\mathrm{out}}=V_{\mathrm{ref}}\left(1+\frac{R_{\mathrm{top}}}{R_{\mathrm{bottom}}}\right)
$$

**Equation (3):** output setpoint [R3](#r3), [R4](#r4). U10 uses R49/R50 at 196 kΩ / 62 kΩ and a 0.8 V reference, giving 3.329 V. U11 uses R51/R52 at 90 kΩ / 10 kΩ and a 0.6 V reference, giving 6.00 V. U11's 10 kOhm MODE resistor selects 500 kHz and the lower current-limit setting. Its enable network should keep the motor buck off on a 5 V input. The schematic specifies Coilcraft XAL5050-682MEC (6.8 uH) for L1 and XAL7070-472MEC (4.7 uH) for L2. The BOM also lists XGL5050-682MEC as the sample substitute for L1 [R18](#r18). Bypass, soft-start, and feedforward parts follow the regulator guidance.

The progress report power budget below uses a 5 A motor load and 90% conversion efficiency. The October 14 sizing estimate used 6 A and included a 3 W allowance for other electronics.

$$
P_{\mathrm{source}}=15\times3=45\ \mathrm{W},\quad P_{\mathrm{motor}}=6\times5=30\ \mathrm{W},\quad P_{\mathrm{in}}=30/0.90=33.3\ \mathrm{W}
$$

**Equation (4):** power budget. Estimated converter loss is 3.3 W, leaving about 11.7 W for logic and other losses. Need to measure current, heating, and startup transients. The 90% efficiency is an estimate. Connectors, relay, fuse, and traces also need to handle the load.

![Relay and E-stop schematic](figures/relay-estop.png)

**Figure 3:** relay/E-stop circuit carried over from V3.3, from progress report printed page 6, original Figure 7. One relay pole switches servo power and the other holds the coil on after START is released. Pressing the NC E-stop opens the coil circuit without waiting for firmware.

The RT424006 relay has a 90 Ohm, 6 V coil [R10](#r10):

$$
I_{\mathrm{coil}}=6/90\approx67\ \mathrm{mA},\qquad P_{\mathrm{coil}}=6^2/90\approx0.40\ \mathrm{W}
$$

**Equation (5):** relay coil load. Q1 (KST2222AMTF) carries the coil current. D1 (SS14FL) handles flyback [R19](#r19). Need to check the time-current curve for F1, the 7 A Littelfuse 0451007.MRL [R20](#r20), against servo startup and the rest of the power path. Firmware also needs to handle START held during E-stop release: require release and a new press before re-arming.

For the thermal camera, each float frame needs:

$$
32\times24\times4=3072\ \mathrm{bytes/frame};\qquad2\ \mathrm{frames}=6144\ \mathrm{bytes}
$$

**Equation (6):** frame-buffer memory [R5](#r5), [R7](#r7). Two frames plus about 2 KiB raw data and 2 KiB calibration storage total roughly 10 KiB, around 2% of 512 KiB SRAM. This does not include the rest of the program's memory use. The N16 module has 16 MB flash and no PSRAM.

For I2C pull-ups [R8](#r8):

$$
t_r\approx0.8473R_PC_B,\qquad C_{B,\max}=\frac{t_{r,\max}}{0.8473R_P}
$$

**Equation (7):** bus rise time. With 4.7 kOhm pull-ups, the capacitance limit is about 251 pF for a 1 us rise time, or 75 pF for 300 ns. Need to include cable and breakout capacitance and any parallel pull-ups. Reading 832 words x 2 bytes x 9 clocks x 16 subpages/s takes about 239,616 clocks/s before overhead, about 60% of a 400 kHz bus. Need to measure actual complete-frame rate with the final cable.

For the servo feedback divider:

$$
V_{\mathrm{ADC}}\approx0.4V_{\mathrm{feedback}}
$$

**Equation (8):** feedback scaling. A 6 V input becomes about 2.4 V. The feedback circuit carried over from V3.3 uses a TLV9002 at U12 to buffer the divided signals [R11](#r11). The ADC inputs have 47 Ohm/100 nF filtering. Need to measure voltages and calibrate each joint at known angles.

![V4 board layout](figures/pcb-layout.png)

**Figure 4:** 100 x 100 mm, two-layer V4 layout, from progress report printed page 7, original Figure 8. Kept connectors near the edges and bulk capacitance near the converters. Need to check ground returns, antenna clearance, and motor-current paths during testing.

Planned test order: inspect the unpowered board and check for shorts, test 5 V logic startup, program the ESP32 and check camera communication, verify 15 V PD negotiation, and test the 6 V rail with a dummy load before connecting both servos. Then check relay, PWM, feedback, and E-stop operation. Probe switched power at J8/J9 during E-stop and check that releasing the button or resetting the MCU leaves the servo outputs off until a new START press.

If the PCB does not work, we can use a development board and lab 6 V supply as a backup. Need to keep a hardware motor cutoff and repeat the E-stop tests. The arm could pinch someone or knock the hot iron, so motor power must be cut without waiting for software. References: [R12](#r12).

## References

<a id="r3"></a>
**[R3]** Diodes Incorporated, *AP63200/AP63201/AP63203/AP63205*, DS41326. [Datasheet](https://www.diodes.com/datasheet/download/AP63200-AP63201-AP63203-AP63205.pdf).

<a id="r4"></a>
**[R4]** Texas Instruments, *TPS5683x 4.5 V to 28 V Input, 8 A Synchronous Buck Converter*; B. Hauke, *Basic Calculation of a Buck Converter's Power Stage*, SLVA477; B. Butterfield, *Optimizing Transient Response of Internally Compensated DC-DC Converters With Feedforward Capacitor*, SLVA289. [Regulator datasheet](https://www.ti.com/lit/ds/symlink/tps56837.pdf), [power-stage analysis](https://www.ti.com/lit/an/slva477b/slva477b.pdf), [feedforward analysis](https://www.ti.com/lit/an/slva289b/slva289b.pdf).

<a id="r5"></a>
**[R5]** Espressif Systems, *ESP32-S3-WROOM-1 & ESP32-S3-WROOM-1U Datasheet*. [Module datasheet](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf).

<a id="r6"></a>
**[R6]** Espressif Systems, *ESP32-S3 Hardware Design Guidelines*, schematic checklist and USB layout guidance; Arduino-ESP32 USB CDC tutorial and esptool boot-mode documentation. [Schematic checklist](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html), [USB layout](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/pcb-layout-design.html#usb), [CDC upload](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html), [boot mode](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/advanced-topics/boot-mode-selection.html).

<a id="r7"></a>
**[R7]** Melexis, *MLX90640 32 x 24 IR Array*, datasheet; Adafruit Industries, *MLX90640 IR Thermal Camera Breakout - 55 Degree*, product 4407. [Sensor datasheet](https://www.melexis.com/en/documents/documentation/datasheets/datasheet-mlx90640), [breakout](https://www.adafruit.com/product/4407).

<a id="r8"></a>
**[R8]** R. Arora, Texas Instruments, *I2C Bus Pullup Resistor Calculation*, SLVA689; NXP, *I2C-bus Specification and User Manual*, UM10204. [Pull-up calculation](https://www.ti.com/lit/pdf/slva689), [bus specification](https://www.nxp.com/docs/en/user-guide/UM10204.pdf).

<a id="r9"></a>
**[R9]** FEETECH, *FS5115M-FB Specification*; Pololu, *FEETECH High-Torque Servo FS5115M-FB with Position Feedback*. [Specification](https://www.gotronic.fr/pj2-fs5115m-fb-specs-3236.pdf), [product reference](https://www.pololu.com/product/3443). Other servo considered: Hiwonder, [HPS-4518SG specification](https://www.hiwonder.com/products/hps-4518sg), as used in the October 2 design document.

<a id="r10"></a>
**[R10]** TE Connectivity, *RT424006*, product 6-1393243-1. [Relay specification](https://www.te.com/en/product-6-1393243-1.html).

<a id="r11"></a>
**[R11]** Texas Instruments, *TLV900x Operational Amplifiers* and *SN74LVC1G125 Single Bus Buffer Gate*. [Designed op-amp](https://www.ti.com/lit/ds/symlink/tlv9002.pdf), [PWM buffer](https://www.ti.com/lit/ds/symlink/sn74lvc1g125.pdf).

<a id="r12"></a>
**[R12]** ACM, *Code of Ethics and Professional Conduct*, section 1.2; IEEE code of ethics as cited in the design document; UIUC Division of Research Safety, *Soldering Safety*. [ACM code](https://www.acm.org/binaries/content/assets/about/acm-code-of-ethics-booklet.pdf), [IEEE reference](https://spectrum.ieee.org/board-of-directors-approves-revisions-to-the-ieee-code-of-ethics), [UIUC soldering guidance](https://drs.illinois.edu/Page/SafetyLibrary/SolderingSafety).

<a id="r13"></a>
**[R13]** Wikipedia contributors, *SCARA*, Wikipedia, revision dated September 4, 2025. [Article revision](https://en.wikipedia.org/w/index.php?title=SCARA&oldid=1309512488).

<a id="r14"></a>
**[R14]** How To Mechatronics, *SCARA Robot | How To Build Your Own Arduino Based Robot*, YouTube video, October 2, 2020. [Video](https://www.youtube.com/watch?v=1QHJksTrk8s).

<a id="r15"></a>
**[R15]** Caden Kraft, *SCARA Robotic Arm*, project write-up, April 8, 2025. [Project page](https://cadenkraft.com/scara-robotic-arm/).

<a id="r16"></a>
**[R16]** u/Yoni_bravo, *Building a sub-$200, highly functional 3D-printed SCARA robotic arm*, Reddit, r/robotics, November 25, 2025. [Discussion post](https://www.reddit.com/r/robotics/comments/1p6gqan/building_a_sub200_highly_functional_3dprinted/).

<a id="r17"></a>
**[R17]** Diodes Incorporated, *BAT54WS Surface Mount Schottky Barrier Diode* (original D4, BAT54WS-7-F). Micro Commercial Components, *BAT54WS Schottky Barrier Diode* (ordered substitute, BAT54WS-TP). [Diodes Incorporated datasheet](https://www.diodes.com/datasheet/download/BAT54WS.pdf), [MCC datasheet](https://www.mccsemi.com/pdf/Products/BAT54WS%28SOD-323%29.pdf).

<a id="r18"></a>
**[R18]** Coilcraft, shielded power inductor specifications for L1 and L2. [XAL5050-682](https://www.coilcraft.com/en-us/products/power/shielded-inductors/molded-inductor/xal/xal50xx/xal5050-682/), [XGL5050 series datasheet](https://www.coilcraft.com/getmedia/348b2df6-54b3-4579-8737-e8367b6fa367/xgl5050.pdf), [XAL7070-472](https://www.coilcraft.com/en-us/products/power/high-voltage-inductors/xal/xal7070/xal7070-472/).

<a id="r19"></a>
**[R19]** onsemi, *KST2222A NPN Epitaxial Silicon Transistor* (Q1) and *SS13FL/SS14FL Surface Mount Schottky Barrier Rectifier* (D1 and D3). [Transistor datasheet](https://www.onsemi.com/download/data-sheet/pdf/kst2222a-d.pdf), [Rectifier datasheet](https://www.onsemi.com/download/data-sheet/pdf/ss14fl-d.pdf).

<a id="r20"></a>
**[R20]** Littelfuse, *451/453 Series NANO² Surface Mount Fuses*, including time-current curves for the 7 A rating (F1, 0451007.MRL). [Datasheet](https://www.littelfuse.com/assetdocs/fuse-451-and-453-datasheet?assetguid=533cd5cc-956c-4243-867f-6ab5a62f6ba1).
