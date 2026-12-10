# Mainboard v4 diagnostic v4 — automatic preparation, manual PWM

This revision removes the repeated BOOT stages for the already-tested 6 V
supply and relay permission. It is diagnostic firmware, not application or
validated safety firmware. Keep servos disconnected for the first scope test.
The earlier raw-6 V and relay tests were reported as working on the board;
this revision still needs physical verification.

## Normal standalone procedure

1. Upload `board_diagnostic/board_diagnostic.ino` using the working USB-A dongle
   connection. Disconnect the computer and all other power sources, then power
   the board from only the USB-C wall charger. Verify TP2 around 15 V and TP3
   around 3.3 V. Alternatively, bench-power TP2 with J5 completely disconnected.
2. Raw 6 V now turns on automatically after startup. Relay permission is granted
   once power-good is HIGH, the E-stop chain is closed (ESTOP_OK_N LOW), and
   START is released (START_N HIGH). There are no BOOT holds for these steps.
   If E-stop is pressed at startup, raw 6 V is enabled while permission waits.
3. Release E-stop if needed, then press and release physical START. The relay
   should latch. Verify about 6 V at J8/J9 pin 2 relative to GND. The automatic
   permission does not bypass the physical START or E-stop contacts.
4. Hold BOOT for two seconds and release to turn PWM ON. Scope J8/J9 pin 3
   relative to TP11/TP12 GND. Expect roughly 0–3.3 V, a 20 ms period (50 Hz),
   and a 1.5 ms HIGH pulse on BOTH channels. No sweep is generated. A connected
   servo can move toward its midpoint, so initially leave servos disconnected.
5. Another two-second BOOT hold turns PWM OFF only. It leaves raw 6 V and relay
   permission enabled. Release BOOT between holds; a continuous hold performs
   only one action. BOOT no longer cycles supply/relay stages or turns all off.
6. Press E-stop to interrupt relay power and disable PWM. Permission is revoked
   in software too. Releasing E-stop does not automatically restore permission
   after a trip. RESET or serial `e` starts a new preparation cycle; then press
   and release START again and explicitly enable PWM.

**RESET now starts a new automatic preparation cycle; it is not a persistent
all-off command.** Use E-stop for immediate physical relay interruption and
serial `x` for all diagnostic outputs OFF.

The 60-second diagnostic timeout remains. It turns PWM, relay permission and
raw 6 V OFF. Time starts when raw 6 V is enabled and is refreshed when relay
permission or PWM is enabled. RESET / serial `e` restarts after timeout. There
is no automatic restart after timeout, manual shutdown, or an interlock trip.

## Serial controls (115200 baud)

| Command | Action |
| --- | --- |
| `e` | Restart automatic 6 V / relay preparation; PWM remains OFF |
| `b` | Manual raw 6 V ON, automatic preparation canceled, relay permission/PWM OFF |
| `a` | Manual relay permission if checks pass; PWM OFF |
| `p` | Both PWM outputs ON at 50 Hz / 1500 us if checks pass |
| `q` | PWM OFF only |
| `r` | Relay permission/PWM OFF, automatic preparation canceled; retain raw 6 V |
| `x` | ALL outputs OFF, automatic preparation canceled |
| `s` | Print status immediately |
| `i` | Scan camera and PD I2C buses; requires raw 6 V OFF, so send `x` first |
| `h` | Help |

PWM requires 6 V enabled, relay permission, PG HIGH, ESTOP_OK_N LOW,
COIL_TOP_SENSE_N LOW and START released. PWM initialization failures leave both
outputs disabled. E-stop or power-good loss revokes permission and PWM; losing
coil-feed feedback while PWM is active does the same. Signal recovery does not
restart them automatically. These software checks supplement the physical
circuit and do not validate its E-stop behavior.

The schematic's ARMED_SENSE_N monitors COIL_TOP through Q5, not actual relay
contact closure. The program prints it as COIL_TOP_SENSE_N. Verify switched
voltage with a meter; the signal can go low while START is pressed even if the
relay did not energize. STATUS blink rate increases with commanded 6 V, relay
permission and PWM. PWR only indicates the 3.3 V rail is present.

The ADC-derived `VBUS` estimate is connector VBUS, not TP2. `switched_motor` is
after the relay, not TP4/raw 6 V. Feedback inputs can float without servos.
No Wi-Fi, Bluetooth, camera capture, sweep or adjustable positions are enabled.
The initial 100 mA bench input limit is a conservative unloaded diagnostic
setting, not a guaranteed servo operating budget. Power down before connecting
one unloaded servo and remove its linkage for a first midpoint test.

## Arduino upload settings

The physical module is reported as ESP32-S3-WROOM-1 with N16 marking. The saved
PCB agrees; the older schematic value WROOM-1U-N8R8 is stale.

- Board: ESP32S3 Dev Module.
- Flash size: 16 MB; PSRAM: Disabled for WROOM-1-N16.
- Upload speed: 115200 for initial bring-up.
- Native USB (including the working USB-A dongle route): USB Mode = Hardware
  CDC and JTAG; USB CDC On Boot = Enabled; Upload Mode = UART0 / Hardware CDC.
- External UART adapter: USB CDC On Boot = Disabled; select its serial port.

Use only the computer connection as board power while uploading through J5.
Disconnect bench/charger first. Hold BOOT, press/release RESET, then release
BOOT to enter ROM download mode. Upload and press RESET afterward. The test
application then automatically enables raw 6 V, so do not connect servos for
uploading. A 5 V computer connection cannot supply the intended 6 V output;
relay permission waits for power-good. Use the wall charger alone for the
standalone power/PWM test. Native USB can acquire a new serial port after reset.

For UART, connect only adapter GND/TX/RX with 3.3 V logic and power the board
separately. J10.1 = GND, J10.3 = board TX / GPIO43 to adapter RX, J10.4 = board
RX / GPIO44 to adapter TX. Leave J10.2 (+3V3), adapter VCC, RTS and DTR
unconnected. Identify pads by numbers, not assumed left-to-right order. No
UART auto-reset circuit is fitted. Do not connect the computer to J5 at the
same time as a separate bench supply.

## Verification

V4 is compiled with Arduino-ESP32 3.3.2 for ESP32S3 Dev Module / 16 MB / no
PSRAM in native USB and UART console configurations. Host control simulations
cover automatic preparation, all startup readiness inputs, cancellation by
manual controls, no automatic rearm after a fault or timeout, manual PWM/BOOT
behavior, 50 Hz/1500 us setup, partial LEDC initialization failures, shutdown
paths and clock wraparound. Simulation does not establish physical timing,
waveform quality, relay contact operation or E-stop performance.

## References

- https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html
- https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html
- https://docs.espressif.com/projects/esptool/en/latest/esp32s3/advanced-topics/boot-mode-selection.html
- https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html
- FEETECH FS5115M-FB specification (1500 us neutral command):
  https://www.gotronic.fr/pj2-fs5115m-fb-specs-3236.pdf
