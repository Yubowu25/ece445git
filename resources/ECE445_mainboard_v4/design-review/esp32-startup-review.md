# ESP32 startup, reset and boot review

Reviewed 2026-11-15 against board_v4.kicad_pcb, a fresh schematic export
esp32-schematic.net.xml, the purchasing CSV and Espressif's ESP32-S3 documents.
No source schematic, board or firmware was changed for this review.

## Result

The intended reset/boot circuit uses the correct module pins. No definite
startup-blocking schematic error was identified. This does not establish that
the physical module is soldered correctly, running, or undamaged. Absence of
native USB enumeration alone is not evidence that the CPU is dead.

| Function | Saved connection | Assessment |
| --- | --- | --- |
| RESET, SW1 | Module pin 3 / EN to GND when pressed | Correct active-low reset function |
| EN bias/delay | R3 10 kohm to +3V3, C8 1 uF to GND | Matches Espressif's usual recommended values; nominal RC time constant 10 ms |
| BOOT, SW2 | Module pin 27 / GPIO0 to GND when pressed | Correct download strap |
| BOOT bias | R4 10 kohm to +3V3 | Normal boot when released; button overrides it when pressed |
| GPIO46 | Module pin 16, intentionally unconnected | Allowed for download mode; internal weak pull-down supplies the default low |
| GPIO45 | Module pin 26, intentionally unconnected | Internal weak pull-down supplies default low; no external circuit intentionally requests 1.8 V flash operation |
| GPIO3 | Module pin 15, intentionally unconnected | No external JTAG-source selection; with default eFuses this pin is ignored for that selection |
| Power | Module pin 2 to +3V3 | Correct supply net; measure at the actual module terminal |
| Ground | Module pins 1, 40 and underside pad 41 to GND | Correct intended nets; solder quality unverified |
| USB | Pin 13/GPIO19 D-; pin 14/GPIO20 D+ | Correct assignments, reviewed separately |
| UART | Module pin 37/GPIO43 TX to J10.3; pin 36/GPIO44 RX to J10.4 | Correct UART0 service connection |

All 53 numbered module pad instances in the saved PCB (including repeated
underside pad 41 lands) have net assignments matching the fresh schematic after
normalizing hierarchical net names. The prior fresh DRC has zero unconnected
items and only library-related warnings. These checks do not verify the
manufactured board, pad-to-module wetting, or transient behavior.

Sources: [Espressif module datasheet, chapters 3 and 4](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf),
[Espressif boot-mode guide](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/advanced-topics/boot-mode-selection.html),
[Espressif reset/power guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html).

SW1/SW2 are four-land TL3305A footprints with two lands per electrical contact.
The selected part is TL3305AF160QG, a normally-open momentary switch. User-reported
released/pressed voltage changes agree with the intended contact function at
the measured points. They do not prove those signals reach the module itself.
Manufacturer reference: https://www.e-switch.com/wp-content/uploads/2023/01/TL3305.pdf

## Module substitution

The schematic still names WROOM-1U-N8R8, while the saved PCB footprint/value is
WROOM-1 / WROOM-1-N16. The user reports WROOM-1 and an N16 shield marking. Reset,
boot, power, ground, USB and UART pad numbers remain compatible. N16 has 16 MB
flash and no PSRAM, so firmware must not assume the original N8R8 PSRAM.
This software mismatch would matter after flashing; it does not explain an
absent ROM download USB device before the initial upload. The module includes
its flash and 40 MHz crystal; the carrier does not need another main crystal.

## Remaining explanations

1. **Power/reset/BOOT/ground solder joints at U1.** TP3 and switch-pad readings
   do not establish that actual module terminals see the same voltage. An open
   or resistive power/ground joint can coexist with a lit power LED. An open
   BOOT or EN joint can defeat the button sequence while switch measurements
   remain correct.
2. **Native USB fault with an otherwise running CPU.** End-to-end 22 ohm DC
   readings and no hard shorts are encouraging but cannot validate dynamic
   USB waveforms. U5 leakage under bias, connector contacts, cable, and module
   USB terminals remain possible. See usb-data-path-review.md for the verified
   connections and the poorly paired route/length mismatch concern.
3. **Supply/EN transients.** A multimeter can miss short supply collapses or
   resets. The reset network is nominally appropriate, but the total EN copper
   segment length is about 33.5 mm, spanning two layers. That is a noise
   susceptibility consideration, not an identified cause. Nominal decoupling
   is present: C4/C6 10 uF, C7/C9 100 nF; actual installation and stability are
   unverified. Some of those capacitors also serve the broader 3.3 V rail.
4. **An unintended strap level.** A solder bridge or contamination around
   GPIO46 could defeat download boot; GPIO45 high can select the wrong flash
   voltage under default eFuses. Neither is intended by this design. Measure
   before adding resistors or changing anything; do not program eFuses as a
   diagnostic workaround.
5. **Damaged or previously configured module.** ESD/overvoltage/thermal damage,
   or non-default USB/download eFuses in a previously used module, remain
   possibilities. There is no measurement establishing these conditions.

The ARM/START/E-stop logic has no intentional connection that holds EN or BOOT
low. It is not necessary to arm the motor relay to program the ESP32.

## Most useful next measurements

Use module terminal numbers from the datasheet/assembly guide, not GPIO numbers
as if they were physical pad numbers. Probe the module's exposed metal terminal
where feasible, rather than only the adjacent PCB copper. Avoid bridging
adjacent pads. PCB coordinates for selected points are in esp32-probe-points.json.

With all power removed:

- Verify actual U1 pins 1 and 40 to TP11/TP12: approximately probe-lead resistance.
- Verify U1 pin 2 to TP3, pin 3 to the EN side of R3/C8, and pin 27 to SW2's
  signal contact: approximately probe-lead resistance. This must include the
  component terminal-to-board joint to be informative.

With a single power source and motors disconnected:

| Module terminal | Expected measurement relative to board GND |
| --- | --- |
| 2 / 3V3 | Approximately 3.3 V, including while releasing RESET |
| 3 / EN | Near 3.3 V released; near 0 V while RESET is pressed |
| 27 / GPIO0 | Near 3.3 V released; near 0 V while BOOT is pressed |
| 16 / GPIO46 | Low at reset for download boot; do not drive high |
| 26 / GPIO45 | Low at reset under the intended default configuration |

Hold BOOT low before releasing RESET and keep it held briefly afterward, so
the chip samples the download strap correctly. A scope at local 3V3 and EN
can distinguish short collapses/reset pulses from a steady startup state.
Use a short GND connection; never attach the scope ground to a signal or VBUS.

Connect a 3.3 V logic UART adapter to J10 GND/TX/RX with adapter VCC disconnected
and read at 115200 while resetting. Readable reset logs establish a functioning
CPU/clock/UART path. A successful ROM connection or flash-ID read narrows the
remaining problem substantially. No output alone is not conclusive: first
check adapter loopback, TX/RX crossing, ground, baud, and download mode. For
the ROM test, no application firmware or functioning camera/servo is required.

A scope on J10 pin 3, triggering on a falling edge after RESET release, can
also look for UART TX activity before an adapter is available. Pulses support
CPU activity but do not replace decoding; a flat signal does not prove a dead
module. Use 3.3 V-compatible probing and common board GND.

The 100 mA bench limit used earlier is a conservative diagnostic setting,
not a guaranteed operating-current budget. A supply entering current limit
and causing resets must not be misdiagnosed as a failed CPU. ESPressif calls
for a 3.3 V supply capable of at least 500 mA in its hardware guidance; the
required bench input current depends on input voltage and converter losses.
