# Mainboard v4: ESP32-S3 demo

For **wall-powered operation without a computer**, use
[the standalone PCB board-test firmware](../pcb_board_test/README.md).
The instructions below describe the older computer-driven demo.

This build targets **ESP32-S3-WROOM-1-N16**, as labeled on U1 in
`board_v4.kicad_pcb`: 16 MB flash, no PSRAM. Verify the module fitted to your
assembled PCB matches. It preserves the detached two-servo image-following demo;
it is not calibrated control of the assembled arm.

## Wiring and power

| Function | GPIO / connection |
|---|---|
| Camera SDA / SCL | GPIO1 / GPIO2, J4 pins 3 / 4 |
| Camera GND / 3V3 | J4 pins 1 / 2 |
| Servo 1, vertical image position | GPIO4 via U3 to J8 pin 3 |
| Servo 2, horizontal image position | GPIO5 via U4 to J9 pin 3 |
| Servo connector GND / switched power | J8/J9 pins 1 / 2 |
| Feedback ADC 1 / 2 | GPIO7 / GPIO9, through PCB conditioning |
| E-stop healthy, active low | GPIO13, ESTOP_OK_N |
| Relay latched, active low | GPIO10, ARMED_SENSE_N |
| Motor converter power good | GPIO21, MOTOR_BUCK_PG |
| Motor-converter clamp release | GPIO18, PD_BUCK_EN |
| Relay coil permit | GPIO12, ARM_PERMIT |
| PWM buffer enable | GPIO8, PWM_ENABLE |
| Native USB D− / D+ | GPIO19 / GPIO20 (not demo GPIOs) |
| UART RX / TX | GPIO44 / GPIO43, J10 pins 4 / 3 |

The PCB uses its motor power converter and relay, not the old GPIO20 jumper.
Do not ground GPIO20. Keep the servos mechanically detached, with free horn
travel for the 500–2500 us demo. Verify board supply voltages and motor rail
before connecting servos. A good 3V3 rail alone does not establish motor power.

On boot the converter clamp, relay permit, and PWM buffer enable are off.
`pcbpower on` releases the converter clamp and permits relay-coil current.
Close the real NC E-stop and press physical START (SW3 or J7's correctly wired
switch) to latch K1. Motion requires E-stop healthy, relay latched, and motor
power-good simultaneously. A fault drops both power permits. PWM starts only
when a valid target is present and movement commands arrive.

`stop` disables PWM but leaves the relay permit available, allowing target loss
and reacquisition without repeated physical START. `pcbpower off` also drops
the relay permit and converter enable. These software actions supplement the
physical power cutoff; they do not validate the assembled safety circuit.

## Build and upload through J10 UART (default)

Use a 3.3 V logic USB-to-UART adapter. Connect adapter RX to J10 pin 3, TX to
J10 pin 4, and GND to J10 pin 1. Leave J10 pin 2 disconnected when the PCB is
powered by its verified supply. Keep motors disconnected while flashing.
Hold BOOT, press/release RESET, then release BOOT to enter the ROM downloader.

From the repository root on macOS/Linux:

```sh
arduino-cli board list
make -C thermal_cam build
make -C thermal_cam flash PORT=/dev/cu.YOUR_UART_ADAPTER
```

Windows PowerShell:

```powershell
.\thermal_cam\build.ps1 -Board s3 -Transport uart -Upload -Port COM5
```

Replace the port. UART firmware sends diagnostics and accepts commands on J10
at **921600 baud**; its boot ROM messages may still be at 115200 baud.
The higher application baud rate is needed for thermal images and diagnostics.
After flashing, release BOOT and press RESET if the program does not start.

## Optional native USB build

Once J5 USB data communication is working, select the USB console build:

```sh
make -C thermal_cam flash BOARD=s3 TRANSPORT=usb PORT=/dev/cu.usbmodemYOUR_PORT
```

PowerShell: `-Board s3 -Transport usb`. This changes the application's console
from UART0 to native USB CDC. Use the same transport for the viewer as selected
at build time. Neither build repairs a USB hardware enumeration problem.

## Run the demo — no five-minute limit

Install `pyserial` in Python 3.11+ (or use the existing `.venv`). With the PCB's
power circuit verified and the servos detached:

```sh
.venv/bin/python thermal_cam/tip_servo_demo.py --board s3 --port /dev/cu.YOUR_UART_ADAPTER
```

On another computer: `python -m pip install pyserial`, then
`python thermal_cam/tip_servo_demo.py --board s3 --port COM5`.
Close other serial monitors/viewers first. Open http://127.0.0.1:8640/.
The script requests `edgefilter off`, waits for confirmation, then sends
`pcbpower on`. Close E-stop and press START. Hold one heated target steady in
view, then move it left/right or up/down.

The demo runs until `stop`, `quit`, `exit`, Ctrl+C, or a connection/error exit.
There is **no five-minute session timeout**. Target loss still disables PWM.
The **ten-second firmware command-loss watchdog remains**: if commands stop
while demo PWM is active, both PWM and PCB power permits are disabled.
On normal exit the script sends `stop`, `edgefilter on`, and `pcbpower off`.
After a watchdog or fault, fix the cause, clear the fault if needed, restart the
demo, and press physical START again. There is no automatic fault restart.

## Legacy C6

For the original development board use `BOARD=c6` when building (PowerShell
`-Board c6`) and `--board c6` in the demo command. That retains GPIO23/22 for the
camera, GPIO18/19 for servos, GPIO20 stop sense, and 115200 baud. Never apply
that wiring to the S3 PCB.

## Validation boundary

Software tests cover S3 pin selection, power permits, relay/power-good gating,
E-stop shutdown, command timeout, and removal of the host session deadline.
Successful compilation does not verify the soldered PCB, USB enumeration,
actual servo travel, relay operation, supply capacity, or tracking accuracy.
