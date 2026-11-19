# Flashed standalone PCB demo — 2026-11-16

These are the exact four images retained from the successful USB upload, not a
new rebuild. `manifest.json` records flash offsets, SHA-256 hashes, build settings,
and source hashes. The application includes the final camera-stale fix: PWM stops
while the relay remains latched, with automatic recovery after stable detection.
It includes the STATUS LED heartbeat/fault codes and has no five-minute timeout.

Source and operating instructions: [pcb_board_test](../../pcb_board_test/README.md).
This is the detached-servo demo for mainboard v4, not calibrated arm control.

To restore these exact images using esptool (replace PORT), from this directory:

```sh
python -m esptool --chip esp32s3 --port PORT write-flash 0x0 bootloader.bin 0x8000 partitions.bin 0xe000 boot_app0.bin 0x10000 application.bin
```

Use the physical START and E-stop controls as documented. Upload verification does
not establish that the camera and motors work on every power supply.
