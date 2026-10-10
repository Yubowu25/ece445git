// MLX90640 -> USB serial frame streamer for the ESP32-C6-DevKitC-1.
// Wiring: SDA -> 23, SCL -> 22, GND -> G, VCC -> 3V3.
// Prints one line per frame: T,<ambient C>,<768 pixel temps C, row-major, top-left first>
// Lines starting with '#' are status. LED: red = camera not found, amber = read failed, green = streaming.
#include <Wire.h>
#include <Adafruit_MLX90640.h>

static const int PIN_SDA = 23, PIN_SCL = 22;
static const uint32_t I2C_HZ = 1000000;  // 1 MHz gives ~8 full frames/s; 400 kHz caps at ~4

Adafruit_MLX90640 mlx;
static float frame[32 * 24];
static char line[32 * 24 * 8 + 64];
static bool ready = false;
static int failures = 0;

static void led(uint8_t r, uint8_t g, uint8_t b) { rgbLedWrite(RGB_BUILTIN, r, g, b); }

static void i2cScan() {
  Serial.print("# i2c scan:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
  }
  if (n == 0) Serial.print(" nothing answered (check SDA->23, SCL->22, GND, VCC)");
  Serial.println();
}

static bool cameraInit() {
  Wire.setClock(100000);  // slow while the calibration EEPROM is read
  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) return false;
  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(MLX90640_16_HZ);  // 16 Hz subpages = 8 full frames/s
  Wire.setClock(I2C_HZ);
  Serial.printf("# MLX90640 found, serial %04X%04X%04X\n", mlx.serialNumber[0], mlx.serialNumber[1], mlx.serialNumber[2]);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL);
  Serial.println("# thermal_cam");
}

void loop() {
  if (!ready) {
    ready = cameraInit();
    if (!ready) {
      led(60, 0, 0);
      Serial.println("# MLX90640 not found at 0x33, retrying in 2 s");
      i2cScan();
      delay(2000);
      return;
    }
    failures = 0;
    led(0, 25, 0);
  }
  if (mlx.getFrame(frame) != 0) {
    led(60, 20, 0);
    Serial.println("# frame read failed");
    if (++failures >= 10) ready = false;  // camera unplugged: start over
    delay(50);
    return;
  }
  failures = 0;
  int n = snprintf(line, sizeof line, "T,%.1f", mlx.getTa(false));
  for (int i = 0; i < 32 * 24 && n < (int)sizeof line - 10; i++) n += snprintf(line + n, sizeof line - n, ",%.1f", frame[i]);
  line[n++] = '\n';
  Serial.write((const uint8_t *)line, n);
}
