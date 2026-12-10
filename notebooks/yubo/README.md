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

## 11/11

**Objective:** assemble the PCB (w/ Franklin).

Planned to assemble one board first and hand-solder the USB-C connector. An early placement aid used an older board layout, so we requested a guide based on the actual V4 PCB and schematic.

Applied solder paste with the stencil, placed the surface-mount components, and put the board in the reflow oven. Checked component values, diode direction, and IC pin 1 against the BOM/assembly guide. The small packages around the USB-C port are difficult to inspect.

![Board after 11/11](Nov11board.png)

**Figure 5:** board after the initial SMD assembly. Still need to hand solder the USB-C connector, relay, and headers, then check for shorts before powering it.

## 11/13

**Objective:** finish assembling the board and conduct bring-up tests.

Assembled the remaining parts: USB-C port, headers, relay, E-stop connector, and E-stop button wiring.

Checked ground, input power, and 3.3 V connections with power removed. PD_BUS and 3V3 resistance readings changed but stayed above about 50 kOhm. No obvious short. Used the Keysight E3631A supply and Keysight 34461A meter for bring-up; also used the DSO7104B for scope checks. Did not record meter ranges or scope captures.

For the first power test, disconnected USB and servos. Connected supply positive to TP1/VBUS and negative to TP11/TP12 GND. Set 5 V with a 100 mA limit. Current was about 0.01 A, but 3.3 V was not coming up.

**Table 1:** initial power measurements, all relative to board ground.

| Test | TP1 / VBUS | TP2 / PD_BUS | TP3 / 3V3 |
| --- | --- | --- | --- |
| Bench supply into TP1, 5 V / 100 mA limit | 5 V | About 7.7 mV | About 0.25 V |
| Apple USB-C wall charger, bench supply disconnected | About 15.1 V | About 0.25-0.36 V | About 0.7 V |

The charger is rated 15 V / 3 A. It negotiated 15 V at VBUS, but power is not getting through to PD_BUS. This points toward U7 or its connections/load rather than just the 3.3 V regulator.

U7 is TPS25730DREFR, the PD sink controller with an integrated power switch. Checked its local supplies and resistor straps:

**Table 2:** U7 measurements during the power fault.

| Probe point | Voltage |
| --- | --- |
| Internal 3.3 V supply | About 3.43-3.47 V |
| C24 / internal 1.5 V | 1.58 V |
| R43 / ADCIN3 | 0.65 V |
| R45 / ADCIN4 | 0.163 V |
| Both ends of R46 / FAULT_IN pull-up | About 3.47 V |

R45 was initially read as 1.63 V; corrected to 0.163 V. The local supplies are present, but that does not tell us whether the hidden power/ground joints are soldered correctly.

Reviewed U7 against the TI datasheet [R1](#r1) and the board files. The straps select 5-15 V and 3 A. It should not need MCU firmware to enable the normal power path, and this variant has its power switch built in. Checked all 40 U7 pad/net assignments against the schematic and Gerber; no mismatch found. DRC shows zero unconnected items and 113 footprint-library warnings, with no reported copper short. Did not find a design fault explaining the missing PD_BUS. Still need to check the solder joints.

Possible causes are open/poor U7 power joints, local capacitor or ground connections, incorrect/open straps, damaged U7, or a downstream fault that only appears under power. Need to check capacitor connections and the polarity of C25, a Panasonic 35SVPK47M polymer capacitor [R21](#r21). High unpowered resistance does not rule out a startup or voltage-dependent fault.

Could not get a probe onto SINK_EN at pin 19. It is too small and has no test point or pull-up. PD I2C pull-ups go to the main 3.3 V rail, which is off. Tried the scope but did not get a useful startup trace. Still not sure what is causing the fault. Next step is to isolate the downstream rails and inspect/rework U7.

## 11/14

**Objective:** debug the power delivery issue on the board (w/ Franklin).

Reviewed U7, its resistors/caps, and continuity. No obvious visual fault. Tested the downstream circuit by applying bench power directly to TP2/PD_BUS, with USB completely disconnected. This bypasses U7, so it only tests what is after it.

```mermaid
flowchart LR
    subgraph Original["11/13: Bench supply into TP1"]
        A["Bench supply +"] --> B["TP1 / VBUS"] --> C["U7"] --> D["TP2 / PD_BUS"]
        G1["Bench supply −"] --> H1["TP11/TP12 GND"]
    end
    subgraph Revised["11/14: Bench supply into TP2"]
        E["Bench supply +"] --> F["TP2 / PD_BUS"] --> I["Downstream converters"]
        G2["Bench supply −"] --> H2["Board ground"]
    end
```

**Figure 6:** changed the power test from TP1 to TP2 to isolate U7 from the downstream converters. Only one power source connected at a time.

**Table 3:** downstream power tests.

| Test | Result |
| --- | --- |
| About 5 V directly into TP2 | TP3 about 3.3 V, PWR LED on, current about 0.02 A |
| 15 V directly into TP2 | 3.3 V stays correct; raw 6 V is 0 V before enable |
| Motor-enable divider | R55 input side about 15 V; R56 node about 0.3 V |

The 3.3 V converter works when powered from TP2. The motor converter is not enabled yet, so raw 6 V being off is expected for this test. Did not record the current limit for every TP2 test.

Tried reflowing U7 first, with no improvement. Then removed and resoldered the same chip. After reinstalling it, the 3.3 V supply worked and the PWR LED lit. Charger-powered testing also worked. The BOM lists a spare U7, but we do not have it here.

Discussed Chip Quik TS391LT250 paste, the Metcal hot-air station, and bottom preheat. The hot-air dial is 1-10; did not record an actual temperature or dwell time. Reusing the full stencil is difficult with the other components already on the board.

May have fixed a hidden solder joint. We reused the same chip, so it does not seem to be permanently damaged. Not sure which connection was bad. Need better access to SINK_EN and the other diagnostic signals if we were to redesign board.

Tried connecting the board to the Mac with USB-C to USB-C. 3.3 V stays on, but Arduino IDE does not show a new port. Next step is checking BOOT/RESET and the USB data connections.

## 11/16

**Objective:** debug the ESP32 connection issue and test the rest of the board (w/ Franklin).

### USB programming

Checked the module marking: ESP32-S3-WROOM-1, N16. Arduino settings are ESP32S3 Dev Module, 16 MB flash, PSRAM disabled, 115200 upload speed, Hardware CDC and JTAG, USB CDC on boot enabled. Tried allowing the accessory in macOS and entering download mode by holding BOOT, pressing/releasing RESET, then releasing BOOT. Still no new port with the direct C-to-C cable.

Checked 3.3 V, EN, and GPIO0 at the module. Readings and button transitions were as expected. Each full USB data path measured about 22 Ohm. D+ to ground, D- to ground, and D+ to D- were around 1 MOhm but fluctuating. No obvious hard short.

Checked the USB design against the module datasheet and Espressif guidance [R5](#r5), [R6](#r6). The S3 has native USB on GPIO19/20, so it does not need a separate USB-to-UART chip. R9/R10 are 22 Ohm series resistors. The BOM specifies a GCT USB4085-GF-A receptacle for J5 [R22](#r22). D+ goes from J5 A6/B6 through R10 to module pad 14/GPIO20; D- goes from A7/B7 through R9 to pad 13/GPIO19. U5 (TPD2EUSB30A) connects the data lines to ESD clamps [R2](#r2) rather than sitting in series. A bridge or damaged clamp could load a line. Discussed removing it for testing; no replacement jumpers would be needed.

The data traces are not routed as a close differential pair. The long sections have about 1.825 mm center spacing over 39 mm; D+/D- lengths are about 67.41/61.14 mm, or 6.27 mm mismatch. Resistors are about 15 mm from the module. Need to route these closer together on another revision. We have not measured impedance or signal quality, so this may or may not explain the connection issue. Also need to clean up the old WROOM-1U value still in the schematic.

With help from the TA, connected through a USB-A dongle/cable path. The board appeared and programming worked. So the ESP32 and native USB can work, but the direct C-to-C issue is still unexplained. Could be the cable, host, CC connection, or USB routing/soldering. U7 handles power and CC, not D+/D-. It has sink detection built in, so adding a 5.1 kOhm resistor without finding the fault may not help.

Considered programming through UART at J10 if native USB still failed, but the USB-A connection worked so we did not need it.

### Power, relay, PWM, and servo tests

Disconnected the computer and powered from the wall charger alone. Left servos disconnected for the first output checks. Used TP11/TP12 as measurement ground.

**Table 4:** board output tests.

| Check | Result |
| --- | --- |
| GPIO18 enables U11 | About 6 V at TP4, before the relay |
| GPIO12 relay permission, then START | Relay latches and stays on after releasing START |
| E-stop, measuring servo output voltage | Drops from 6 V to 0 V in less than 0.5 s |
| GPIO8 enables the SN74LVC1G125 buffers [R11](#r11); GPIO4/GPIO5 PWM at J8/J9 | About 0-3.3 V, 50 Hz, 20 ms period, 1.5 ms HIGH |
| One unloaded servo, fixed 1500 us command | Servo moves to commanded position |
| Camera and second servo, adapted progress-demo program | Acquires/tracks iron visually and moves both servos with its position |

E-stop cuts power, but we still need a scope measurement to verify the 100 ms requirement. Did not save a cutoff waveform or timing resolution. PWM scope readings matched the intended values on both outputs, but did not save the scope settings/captures. Camera communication and both servo outputs work together. We have not measured tracking error with the arm loaded.

Changed the diagnostic program to allow 6 V enable and relay permission, then added PWM. Removed repeated BOOT gating for the already-tested supply and relay stages. It now prepares 6 V and relay permission automatically after PG/E-stop/START checks, but the physical START still latches the relay. Holding BOOT for two seconds toggles midpoint PWM. Serial is 115200 baud. The diagnostic has a 60 s timeout that intentionally shuts outputs off. An E-stop/PG trip also clears permission and requires a new preparation cycle; signal recovery alone does not restart it.

Used the fixed-midpoint program for PWM checks, then a version of the progress-demo program for the camera and both servos. Did not record the exact demo version. Diagnostic source and settings are linked below.

Discussed testing feedback from the servo's green wire against the ADC input. Expected ratio is about 0.4 from Equation (8), so 1.64 V raw would give about 0.656 V at the ADC. This is the expected value; need to measure both points together. Still need a voltage/angle calibration table for each joint.

Checked the installed U12 substitution, LMV922MX [R23](#r23) in place of TLV9002IDR [R11](#r11). It is a pin-compatible dual SOIC-8 op-amp on 3.3 V for this use, but need to verify the actual feedback range and accuracy. The U10 purchasing selection is AP63201WU-7 rather than the schematic's AP63200WU-7; the family shares the adjustable pinout, but AP63201 uses forced PWM. Need to record the installed marking. See [R3](#r3) and the BOM.

Also checked why both D3 and D7 are on the input. D3 (SS14FL) clamps negative voltage [R19](#r19). D7 (SMAJ16A) clamps positive surges [R24](#r24). Littelfuse lists a maximum clamping voltage of 26.0 V at 15.4 A for D7, close to U7's 28 V absolute maximum [R1](#r1). We have not tested transient margin.

**Next tests:**

- Capture raw/switched 6 V, 3.3 V, PG, and coil/E-stop sense around START, first with one servo and then two. Save the serial fault reason too.
- Measure feedback at the header and ADC input while moving each servo through known positions.
- Measure E-stop to rail-off time on both outputs, including held START, release/reset without restart, and mechanical coast/drop.
- Check I2C rise time and camera reads with the final cable while both servos run.

The board runs the camera and both servos now. Need to finish the feedback checks, measure E-stop timing, and find the cause of the START dropout.

## 11/19 - Mock Demo

**Objective:** demonstrate the current prototype and identify remaining work.

Showed TA our project as it stands. My part was mainly discussing the PCB itself. Main work left on the project is to get the system wiring cleaned up and to iterate on the firmware, tracking algorithm tuning.

## 11/30

**Objective:** finalize and practice my mock presentation slides.

Prepared for Mock Presentation. Mainly finalizing and practicing my 5 slides, focusing on the block diagram and PCB design (power + safety).

## 12/1 - Mock Presentation

**Objective:** give the mock presentation and record feedback.

Gave the Mock Presentation. Main feedback is to tone down the technical side of things, since we ran out of time partway through our presentation. Also to stand more spaced out instead of cramming the podium, to do more audience engagement/eye contact instead of reading slides off of the laptop.

## 12/4 - Final Demo

**Objective:** finish wiring, test the arm and PCB, and demonstrate the system.

Came into the lab after lunch to do final wiring clean-up and testing of the arm before the final demo. Mainly was making sure that everything worked as expected, setting up the demo space, and using some headshrink from the lab to make our wiring look cleaner.

Also checked the Power and Safety subsystem requirements from our final report. We measured voltage with the lab multimeter at the PCB's built-in test points and used video playback to estimate the E-stop cutoff time.

**Table 5:** final-demo PCB measurements.

| Check | Recorded result |
| --- | --- |
| 15 V test point | 14.9 V |
| 6 V test point | 6.01 V |
| 3.3 V test point | 3.31 V |
| E-stop cutoff at servo power output | The multimeter reading dropped below 0.1 V within 2 video frames (~0.0667 sec), timed using video playback. |
| Restart after E-stop release | The servos stayed off after we released the E-stop and activated only after we pressed START again. |

For the final demo, I mainly focused on explaining the PCB, since that was my main design responsibility.

## 12/8 - Final Presentation

**Objective:** deliver the final presentation and draft my report sections.

In the morning, did some slide clean-up. We made sure to add all of our functional requirements, add more visuals/diagrams to the slides, and to cut down on the technical details. Did some practice as well.

Came into the lab after lunch to do final practice runs, and then did the presentation. I focused on the same slides as the mock presentation, the overall block diagram and the PCB design.

Wrote my sections of the final report. Mainly worked on Section 2.1 Design Procedure and Details of Power and Safety subsystem, also contributed PCB schematics to the appendix, as well as PCB specific details for the Sensing and Control subsystem.

## 12/9 - Final Report

**Objective:** finalize my report sections and proofread the team report.

Finalized my parts of the final report. Did formatting checks, and proofread sections that my teammates wrote.

## Project files

- [Design document, October 2](<../../resources/ECE 445 Design Document_ Two Servo PVC Arm.pdf>)
- [Individual progress report, November 4](<../../resources/Individual Progress Report.pdf>)
- [Master BOM and purchasing information](<../../resources/ECE445_board_BOM - MASTER BOM.csv>)
- [V4 schematic](../../resources/ECE445_mainboard_v4/board_v4.kicad_sch), [PCB](../../resources/ECE445_mainboard_v4/board_v4.kicad_pcb), [KiCad project](../../resources/ECE445_mainboard_v4/board_v4.kicad_pro), [Gerbers](../../resources/ECE445_mainboard_v4/team12_mainboard_v4_gerbers.zip)
- [Power-path design review](../../resources/ECE445_mainboard_v4/design-review/power-path-review.md), [USB review](../../resources/ECE445_mainboard_v4/design-review/usb-data-path-review.md), [ESP32 startup review](../../resources/ECE445_mainboard_v4/design-review/esp32-startup-review.md)
- [Diagnostic firmware](../../resources/ECE445_mainboard_v4/firmware/board_diagnostic/board_diagnostic.ino), [settings and test procedure](../../resources/ECE445_mainboard_v4/firmware/README.md)
- [Progress-demo program reference](../../thermal_servo_demo/README.md)

## References

<a id="r1"></a>
**[R1]** Texas Instruments, *TPS25730 USB Type-C and USB PD Controller*, datasheet SLVSGP9; and *TPS25730 Technical Reference Manual*. [Datasheet](https://www.ti.com/lit/ds/symlink/tps25730.pdf), [interface manual](https://www.ti.com/lit/ug/slvucj7/slvucj7.pdf).

<a id="r2"></a>
**[R2]** Texas Instruments, *TPD2EUSB30A ESD Protection*. [Datasheet](https://www.ti.com/lit/ds/symlink/tpd2eusb30a.pdf).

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

<a id="r21"></a>
**[R21]** Panasonic Industry, *SVPK Series Conductive Polymer Aluminum Solid Capacitors*, model 35SVPK47M (C25). [Series datasheet and polarity marking](https://industrial.panasonic.com/cdbs/www-data/pdf/AAB8000/AAB8000C226.pdf).

<a id="r22"></a>
**[R22]** Global Connector Technology, *USB4085 USB 2.0 Type-C Receptacle*, USB4085-GF-A (J5). [Manufacturer specifications and drawing](https://gct.co/connector/usb4085).

<a id="r23"></a>
**[R23]** National Semiconductor, *LMV921/LMV922/LMV924 Rail-to-Rail Operational Amplifiers*, including the LMV922MX SOIC-8 ordering option (installed U12 substitute). [Manufacturer datasheet, hosted by Farnell](https://www.farnell.com/datasheets/82244.pdf).

<a id="r24"></a>
**[R24]** Littelfuse, *SMAJ Series Surface-Mount TVS Diodes*, SMAJ16A (D7). [Datasheet](https://www.littelfuse.com/assetdocs/tvs-diodes-smaj-datasheet?assetguid=13c2a823-03b8-4d1f-9ddc-9b44670aed9d).
