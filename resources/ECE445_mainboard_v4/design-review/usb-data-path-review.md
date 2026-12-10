# USB data-path review — mainboard v4

Reviewed 2026-11-14. Files: saved board_v4.kicad_pcb, exported
schematic.net.xml, and archived team12_mainboard_v4_gerbers.zip. This is a design
review, not a physical-board inspection or USB compliance measurement.

## Finding

No definite pin-mapping or schematic connectivity error was found in the USB
data path. Both cable orientations are connected, D+ and D- reach the correct
module pins, and U5 has the correct shunt-protection pin assignments. There is
a real PCB-layout weakness: the data traces are not routed as a close,
length-matched differential pair. That is a signal-integrity concern, but this
review cannot establish it as the reason the board does not enumerate.

## Verified connections

| Signal | Connector | Protection branch | Series component | MCU destination |
| --- | --- | --- | --- | --- |
| D+ | J5 A6 and B6, USB_DP_CONN | U5 pin 1 | R10, 22 ohms | U1 module pad 14, GPIO20 |
| D- | J5 A7 and B7, USB_DM_CONN | U5 pin 2 | R9, 22 ohms | U1 module pad 13, GPIO19 |
| Protection ground | Board GND | U5 pin 3 | None | Board GND |

The saved PCB and exported schematic agree on these connections. Connector
pin names and data-pin center spacing agree with the GCT drawing; this is not
a full connector mechanical/fabrication validation. U5's Texas_DRT-3 footprint
places pads 1/2 on one side and pad 3 opposite, consistent with the TI package.
U1's saved footprint is WROOM-1, matching the reported installed module; the
older schematic value still says WROOM-1U-N8R8. Its USB pin numbers are the same.

Sources: [GCT USB4085 manufacturer drawing, hosted by Mouser](https://www.mouser.com/catalog/specsheets/GCT_usb4085.pdf),
[TI TPD2EUSB30/A datasheet, Table 5-1](https://www.ti.com/lit/ds/symlink/tpd2eusb30.pdf),
[Espressif module datasheet, Table 3-1](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf).

U7 controls power and communicates on CC1/CC2. It is not in series with USB D+
or D-. Negotiating charger voltage and obtaining 3.3 V do not prove USB data
continuity or that the ESP32 is running.

U5 is not a series device or a required USB pull-up. It may be omitted for a
temporary diagnostic with no replacement jumpers, sacrificing ESD protection.
A missing/open U5 joint alone does not open the intended PCB data route. A
bridge, misplaced chip or failed clamp could load or short a data line. Do not
bridge any of its pads together.

## Copper checks and limitations

Fresh KiCad DRC: zero unconnected items, and 113 reported violations consisting
only of 109 footprint-library mismatches and four library-configuration issues.
No reported copper clearance/short violations under the saved rule set. See
usb-drc.json for the full report and ignored-check configuration. This does not
validate impedance, fabrication, assembly, or signal quality.

An endpoint graph found a connected route from each of J5's four data pads to
the appropriate module pad, with each series resistor modeled as a connection.
All 27 USB data segment centerlines and their net labels are also present in
the archived front/back copper Gerbers. This comparison does not validate the
entire Gerber image, aperture widths, or manufactured copper.

Calculated copper centerline lengths, excluding resistor bodies and via barrels:

| Route | Length |
| --- | --- |
| J5 A6 to U1 pad 14 (D+) | 67.41 mm |
| J5 A7 to U1 pad 13 (D-) | 61.14 mm |
| J5 B6 to U1 pad 14 (D+) | 69.12 mm |
| J5 B7 to U1 pad 13 (D-) | 62.84 mm |

Both lines use 0.20 mm tracks and two discrete vias each. The long bottom-layer
sections are at x=88.000 mm and x=86.175 mm: 1.825 mm center spacing, or about
1.625 mm edge spacing, over approximately 39 mm of overlapping length. D+ is
about 6.27 mm longer than D-. The resistor-to-module copper lengths are about
15.15 mm (D+) and 14.60 mm (D-). These are saved-design measurements, not
measurements on the physical board. Details are in usb-path-audit.json.

Espressif recommends paired, parallel, equal-length routing, 90-ohm differential
impedance, a continuous reference plane and ground-return vias at necessary
layer transitions. The saved layout does not follow the paired/equal-length
routing guidance. No field solver, TDR, eye diagram or reference-plane
continuity analysis was performed, so no actual differential impedance or
compliance claim is made. Full-speed USB may work despite imperfect routing;
the observed absence of enumeration alone does not identify a layout fault.

Sources: [Espressif USB schematic guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html#usb)
and [USB layout guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/pcb-layout-design.html#usb).

## Practical checks on the assembled board

Disconnect all power before resistance/continuity checks. Probe actual component
terminals where feasible, not only the connected bare PCB pad.

1. Check R9 and R10 each read approximately 22 ohms.
2. Check J5 A6 and B6 to the module's actual pad-14 terminal: approximately
   22 ohms plus probe/trace resistance. Check J5 A7 and B7 to actual pad 13 in
   the same way. This tests more of the chain than measuring only to R9/R10.
3. Check D+ to GND, D- to GND, and D+ to D- for persistent near-zero shorts.
   Semiconductor junctions and charging effects mean an arbitrary nonzero
   resistance or momentary continuity beep is not a definitive pass/fail test.
4. Inspect U5's placement/ground-pad orientation and any bridges. If data routes
   are continuous but USB still fails, temporarily removing the difficult-to-
   assemble U5 is a possible isolation test; do not add jumpers. A failure after
   removal would not automatically prove the MCU is damaged.
5. Confirm BOOT/RESET states reach the actual module terminals if feasible.
   Button-pad readings alone cannot exclude an open module solder joint.
6. Use a 3.3 V logic UART adapter on J10 to read reset boot messages and attempt
   programming. Board TX (J10.3) goes to adapter RX, board RX (J10.4) to adapter
   TX, and J10.1 to GND. Leave adapter VCC and J10.2 disconnected when the board
   has its own power. UART can establish whether the CPU/ROM is running while
   avoiding the questionable native USB path.

Check a known data-capable cable and both connector orientations before board
rework. None of these findings justifies swapping D+ and D-, shorting R9/R10,
adding external USB pull-ups, or reflashing eFuses without additional evidence.
