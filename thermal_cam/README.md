# thermal_cam

ESP32-C6-DevKitC-1 + MLX90640 thermal camera, streamed over USB to a web page.

## Wiring

| Camera | DevKit pin |
|---|---|
| SDA | 23 |
| SCL | 22 |
| GND | G |
| VCC | 3V3 |

## Run

Needs `arduino-cli` with the `esp32:esp32` core (3.x) and the "Adafruit MLX90640" library, plus `uv`.
Board plugged into its USB port (shows up as `/dev/ttyACM0`).

```
make flash   # build + flash
make view    # open http://127.0.0.1:8640/
```

LED: red = camera not found, green = streaming.
