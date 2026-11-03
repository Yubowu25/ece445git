# Unloaded camera-to-servo demo

Open `thermal_servo_demo.ino` in Arduino IDE. This is a separate sketch: uploading
it replaces the tracking firmware on the board. Re-upload `thermal_cam.ino` to
restore the arm controller. No changes to the arm controller are needed.

This demo is for detached/unloaded servos during the arm redesign. It ignores
feedback wires and has no GPIO20 stop interlock, arm geometry, or calibrated
joint limits. Keep horns/links removed and a servo-power cutoff accessible.
Software stop disables PWM; it does not disconnect servo power.

## Wiring

- MLX90640: VCC to 3V3, GND to GND, SDA to GPIO23, SCL to GPIO22.
- Shoulder signal to GPIO18; elbow signal to GPIO19.
- Servo power from a suitable external regulated 5 V supply. Join supply ground,
  both servo grounds, and ESP32 GND. Do not power servos from 3V3.
- Leave both green feedback wires disconnected and insulated. No GPIO20 jumper
  is needed for this separate demo.
- Power the ESP32 before enabling servo power; turn servo power off before
  unplugging the ESP32. Use the native USB port and a data cable.

## Arduino IDE

Install esp32 by Espressif Systems 3.3.2, Adafruit MLX90640 1.1.2, and Adafruit
BusIO 1.17.4. Select ESP32C6 Dev Module, USB CDC On Boot Enabled, Flash Size 8MB,
and the default 8MB partition scheme. Select the board's port and upload.

## Run

1. Open Serial Monitor at 115200 baud, with Newline selected. Close other serial
   applications using the port.
2. With the servos unloaded, enable their external power supply.
3. Hold one hot tool in the camera view. The monitor must show `target=yes`.
   The detector requires at least two hot pixels above its threshold, which is
   the larger of 80 C and peak minus 30 C. A hand normally will not qualify.
4. Send `start`. Both servos initially receive 1500 us, which may cause an
   immediate move from their previous positions.
5. Move the tool left/right to change shoulder position; up/down changes elbow.
   Commands stay within 1350–1650 us and slew by at most 5 us per 20 ms tick
   after the initial midpoint command. Image coordinates are raw, unmirrored.
6. Send `stop` to disable PWM. Invalid target frames or frames older than 750 ms
   also disable PWM. Restore the target and explicitly send `start` to resume.

Edit `X_DIRECTION` or `Y_DIRECTION` to -1 if you want the opposite response.
`RANGE_US` controls travel around `CENTER_US`; start with the supplied small range.

This demonstrates thermal input driving two servo outputs, not closed-loop arm
tracking. Multiple hot objects can bias the simple weighted centroid. The camera
uses the existing short-cable 1 MHz I2C setting. Camera initialization failure
requires a reset; if no diagnostics appear, check wiring and reset the board.
