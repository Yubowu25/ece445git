# Standalone mainboard v4 test — unfinished arm

This is the program for **testing the populated PCB and detached servos**.
It runs on the board's ESP32-S3-WROOM-1-N16 from a suitable wall supply.
A computer is only needed to flash firmware or optionally inspect diagnostics.
There is no Python controller, required web preview, serial command stream,
or five-minute timer during operation.

## Physical controls are part of the circuit

The board's transistors, relay, and switches are not bypassed:

- GPIO18 releases the motor-converter enable clamp so the motor rail and its
  E-stop/power-good signals can become ready. This is not a servo-motion command.
- GPIO12 permits coil current through Q1. START's separate hardware contact
  must energize K1, which then latches through its own contact.
- The other START contact signals GPIO6. Firmware requires a released button,
  then a fresh debounced press. Holding START at power-up cannot start motion.
- GPIO10 must confirm the relay is latched, GPIO21 must confirm motor power
  good, and GPIO13 must indicate a closed E-stop before PWM is enabled.
- GPIO8 enables the U3/U4 PWM buffers through the PCB transistor gating.
- Opening E-stop drops physical motor power. Firmware disables PWM and removes
  the relay permit. Releasing E-stop alone does not restart the demo.

Use SW3 START, or the correctly wired dual-contact switch on J7, and the actual
NC E-stop circuit on J6. **Do not jumper GPIO20 to ground**: on the S3 it is USB
D+. BOOT and RESET are programming controls, not motor START controls.

## Build and flash

From the repository root, with motors disconnected during flashing:

```sh
arduino-cli board list
make -C pcb_board_test build
make -C pcb_board_test flash PORT=/dev/cu.usbmodemYOUR_PORT
```

This defaults to native USB CDC, 16 MB flash, and no PSRAM. Replace the port.
Hold BOOT, press/release RESET, then release BOOT if download mode is needed.
After upload, release BOOT and press RESET if necessary.

For the J10 UART alternative:

```sh
make -C pcb_board_test flash TRANSPORT=uart PORT=/dev/cu.YOUR_UART_ADAPTER
```

J10 uses 3.3 V logic: adapter RX to pin 3, adapter TX to pin 4, common GND to
pin 1. Leave adapter power disconnected when the PCB has its verified supply.
See ../thermal_cam/PCB_S3.md for the full pin mapping and power requirements.

## Operate without a computer

1. Verify PCB supply rails and motor supply before connecting detached servos.
   Keep horns free across their full travel. Connect the camera on J4, servo 1
   on J8, and servo 2 on J9. This is not for an assembled arm.
2. Connect the intended wall supply. The camera initializes automatically.
   The converter is enabled, but servo PWM and the relay permit start off.
3. Release START, reset/close the E-stop, and allow power to stabilize.
4. Press START. Firmware requires a fresh press and waits up to one second
   for the relay-latched signal. There is no computer command to bypass this.
5. Hold one heated target in view for at least 0.4 seconds. Servo 1 (GPIO4)
   follows vertical image position; servo 2 (GPIO5) follows horizontal position
   in the same mirrored coordinate convention as the previous viewer demo.
6. Press E-stop to stop. Release START and restore E-stop, then press START
   again to restart. Power cycling also requires a new START press.

The demonstration retains 500–2500 us command limits and an 80 us/s slew limit.
Its first command starts near nominal center, not a measured pose. Feedback is
not required for this detached demo. It tracks the hot-region centroid, not a
validated orientation-independent working-tip endpoint. Edge rejection remains
off for this requested experiment; ambiguous and oversized regions are rejected.

Target loss disables PWM. Within an active session, a stable target can resume
motion. A stale camera disables PWM but keeps the relay latched; fresh frames and a
stable target for 0.4 seconds allow the demo to resume. Lost relay/power-good
or an E-stop event stops the session and requires another physical START. There is no auto-restart on E-stop release.
PWM driver or camera-task allocation faults require inspection and board reset.

## Status LED

D2 (STATUS, GPIO11) blinks continuously: 0.5 seconds on, 0.5 seconds off.
It indicates that the main firmware loop is running, including while waiting
for START or with E-stop pressed. It does not confirm camera detection or motor
power readiness. The blink uses a nonblocking timer and adds no session timeout.

After a session stops, the LED repeats a group of short flashes followed by a
pause: **2 = E-stop signal, 3 = motor power-good, 4 = relay sense/latch timeout,
5 = stale camera, 6 = software stop/other fault**. Stop codes stay until the next
accepted START press or reset. Code 5 is a camera-wait warning: PWM is disabled,
the relay stays latched, and the warning clears when fresh frames return. It reports the firmware's observed stop reason,
not a diagnosis of the underlying electrical cause. A reset clears the code.
The optional serial diagnostics also report the individual input states.

## Optional diagnostics

The same thermal/diagnostic serial packets can be viewed at 921600 baud. A host
is optional; the firmware never waits for USB to connect. `status` prints state;
`stop` stops the session and requires a new physical START. Other serial motion
commands are rejected in this sketch. Do not run tip_servo_demo.py to control
this firmware: the controller now lives on the ESP32.

## Validation and next stage

Software checks cover the physical-start sequence, button held at boot, relay
confirmation, target loss/reacquisition, E-stop release without restart, power
loss, camera loss, rate/pulse bounds, and operation beyond five minutes without
host commands. The actual PCB power, relay, buttons, USB link, and motor travel
still require hardware verification. No physical test is implied by compilation.

For the eventual assembled arm, use calibrated thermal mapping, joint feedback,
and arm kinematics. Direct independent image-axis-to-servo motion is only a
board/servo demonstration. Do not attach the arm and treat this demo as the
finished positioning controller.
