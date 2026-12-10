# Mainboard v4: PD power-path review

Date: 2026-11-13. Scope: the observed 15 V VBUS / near-zero PD_BUS symptom, with downstream assembly faults considered. This is a file review and interpretation of reported measurements, not inspection of the physical assembly.

## Result

No definite schematic or routing defect was identified that explains the symptom. U7 power-path soldering remains a leading hypothesis, not a verified cause. A disabled or damaged internal switch, open local power/ground connections, and voltage-dependent downstream faults remain possible. Do not replace parts or bridge VBUS to PD_BUS based only on this review.

## Files and verification

Reviewed board_v4.kicad_pcb, the flattened board_v4.kicad_sch netlist, the selected-part information in assembly-guide/master-bom.csv, and U7 attributes/coordinates in the archived team12_mainboard_v4_gerbers.zip.

- Read-only KiCad DRC: zero reported unconnected items; all 113 main violations were footprint-library warnings (109 mismatch and four missing-library configuration warnings). No reported copper clearance or short violations. This is subject to the saved rule configuration and filled-zone data, not a fabrication inspection.
- All 40 numbered U7 pads have matching schematic/PCB net assignments.
- All 40 U7 copper pad positions and net attributes match the archived front-copper Gerber. This is not a whole-board Gerber connectivity validation.
- The 185 schematic-parity messages consist of 134 field warnings, 49 hierarchical-to-flat net-name differences, and two U1 value/footprint discrepancies. None is a U7 pin-net conflict. The schematic still references WROOM-1U while the PCB uses WROOM-1; this needs project cleanup but does not explain absent PD_BUS.
- No source board or schematic was changed. DRC output is retained in drc.json; exported schematic netlist in schematic.net.xml.

## Circuit findings

| Item | Saved design | Assessment |
|---|---|---|
| U7 | TPS25730DREFR, REF0038A custom footprint | Correct D variant selected; no external power MOSFET is expected for this variant |
| Input power | U7 23/24/25 and 32/33 to USB_VBUS | Intended power inputs and controller supply are on the input rail |
| Output power | U7 20/21/22 to PD_BUS | Output goes to TP2, C25 and both converter inputs |
| Exposed pads | 39 = GND; 40 = PD_DRAIN | Separate; PD_DRAIN only joins U7 15/30/40 |
| Fault input | R46, 10 kOhm, from PD_LDO_3V3 to pin 18 | Pull-up has no intentional external pull-down |
| Minimum voltage strap | Pin 2 to GND | Decoded 0: 5 V minimum |
| Maximum voltage strap | Pin 3 to internal 1.5 V | Decoded 5: 15 V maximum |
| Current straps | R42/R43 = 162 k/38.3 k; R44/R45 = 191 k/9.53 k | Decoded 3/1: 3 A operating and maximum current |
| Local capacitors | C22 4.7 uF VBUS; C23 10 uF internal 3.3 V; C24 8.2 uF internal 1.5 V | Nominal values are plausible; soldering, actual values and effective capacitance are unverified |
| Direct PD_BUS capacitance | C25 47 uF plus C26/C32/C33 10 uF each and C27/C34 0.1 uF each | Nominal sum 77.2 uF, not an obvious excessive-capacitance problem |
| U10 output divider | R49 196 k / R50 62 k | Nominal output about 3.33 V |
| U11 output divider | R51 90 k / R52 10 k | Nominal output 6 V |

Pin, configuration and capacitor requirements were compared against [TI TPS25730 datasheet](https://www.ti.com/lit/ds/symlink/tps25730.pdf), particularly sections 5, 6.4 and 8.3.6–8.3.13. The optional external VIN_3V3 is grounded in this design; U7 operates from VBUS. This is not evidence that external MCU firmware must first supply its power.

The footprint includes custom solder-mask/paste graphics for merged power lands. The absence of F.Mask/F.Paste on their numbered copper pads alone is not an omitted opening: separate graphics provide those openings. Hidden-joint quality and actual stencil/paste deposition remain unverified. Thermal-pad and power-land soldering deserve attention during rework.

## Confirmed diagnostic weaknesses

SINK_EN and CAP_MIS are intentionally unconnected and lack test points/pull-ups. R47/R48 pull PD_SDA/SCL to the main +3V3 rail, which is currently off. Thus startup I2C diagnostics require separate attention to pull-ups and the unpowered MCU; directly attaching an adapter is not a verified setup. This does not establish that the I2C wiring causes U7 to keep its switch off.

The public [TI interface manual](https://www.ti.com/lit/ug/slvucj7/slvucj7.pdf) documents active-contract registers. The prior suggestion of simply reading an explicit switch-status register was too broad: SINK_EN is the documented direct hardware indication available here, while I2C can verify the negotiated contract.

## Physical causes, in investigation order

1. **Open or high-resistance U7 power terminals.** Controller-supply and CC joints may work while VBUS_IN or PPHV contacts do not. PCB net names and DRC cannot verify solder wetting. Inspect input/output power lands and ground connections, not just the low-current perimeter signals.
2. **Open trace, via, test-point joint, or local ground.** Confirm the measurement represents the whole PD_BUS net rather than one isolated point.
3. **C25 reversed, damaged or poorly soldered; defective PD_BUS MLCC.** C25 is polarized. A stable DC reading on an internal supply does not prove its decoupling capacitor is connected. A voltage-dependent leakage fault may not appear in a low-voltage ohmmeter check.
4. **Damaged U7 internal switch.** Heat, ESD or a previous bridge could affect the power section while leaving PD logic functional. Reflow cannot repair silicon damage.
5. **An open configuration or FAULT_IN joint at the chip.** Correct resistor-pad voltages do not prove those voltages reach the silicon. Startup glitches are also not ruled out by steady multimeter readings.
6. **U10/U11 input fault that appears only under voltage or startup.** These converters directly load PD_BUS. Normal unpowered resistance does not rule out a damaged semiconductor or transient fault. An ordinary open L1 or bad output-feedback resistor alone does not explain PD_BUS near zero, though it could cause a later rail problem.
7. **Intermittent J5 power/ground contact, cable or source interaction.** Stable 15 V negotiation makes a totally failed CC path unlikely. It does not prove every connector power joint carries current correctly. Check charger label for its actual 15 V current rating; wattage alone is insufficient.

Lower-priority explanations for this particular symptom: absent firmware/status LED activity, an unpressed START button, open E-stop wiring, an open fuse/relay contact, or an open servo header. These can prevent later functions, but do not intentionally disable the PD_BUS connection. The LMV922 substitution is on the downstream main 3.3 V rail; it is not a leading independent explanation without evidence of excessive loading or a solder bridge.

U10's purchasing sheet selects AP63201WU-7 rather than the schematic's AP63200WU-7. The [manufacturer's shared datasheet](https://www.diodes.com/datasheet/download/AP63200-AP63201-AP63203-AP63205.pdf) identifies the PWM-mode difference. This substitution is not itself proof of a fault, but the installed marking should be recorded.

## Checks before reflow

All resistance/continuity checks below require every source disconnected and discharged rails.

- TP1 to C22 pad 1: approximately lead resistance.
- TP2 to C25 positive/pad 1, then to C26/C32/C33 pad 1: approximately lead resistance.
- C25 negative/pad 2 to TP11/TP12: approximately lead resistance.
- C22/C23/C24 ground pads to TP11/TP12: approximately lead resistance.
- Verify C25 polarity against its marking. Saved-board orientation: pad 2/GND is the upper pad at (118, 67.7 mm); pad 1/PD_BUS is the lower pad at (118, 73.3 mm), with the board oriented as in the guide. The [Panasonic SVPK catalog](https://industrial.panasonic.com/cdbs/www-data/pdf/AAB8000/AAB8000C226.pdf) labels the shaded marking as negative. Other capacitor families may mark polarity differently.
- Do not assume a beep between a PCB pad and its test point verifies the component's terminal-to-pad solder joint.

If these checks pass and precise SINK_EN access is impractical, one controlled QFN rework attempt is a reasonable next repair step, with appropriate equipment. If it changes nothing, avoid repeated heating: isolate/diagnose the downstream load and evaluate replacing U7. Do not simply bridge around the protected power path.
