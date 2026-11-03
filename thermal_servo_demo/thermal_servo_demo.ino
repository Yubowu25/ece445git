// Unloaded servo demonstration ONLY. No arm geometry or feedback control.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <cmath>

constexpr int SHOULDER = 18, ELBOW = 19;
constexpr int CENTER_US = 1500, RANGE_US = 150; // 1350..1650 us only
constexpr float MIN_HOT_C = 80; // Intended for a hot tool, not a hand.
constexpr int X_DIRECTION = 1, Y_DIRECTION = 1; // Change to -1 to reverse.
constexpr uint32_t STALE_MS = 750;
struct Observation { uint32_t at; bool valid; float u, v, peak; };
QueueHandle_t observations;
Adafruit_MLX90640 camera;
bool active = false, validTarget = false;
uint32_t lastFrame = 0, lastStep = 0;
float u = 15.5f, v = 11.5f;
int shoulderUs = CENTER_US, elbowUs = CENTER_US;
char command[24];
size_t commandLength = 0;

void stopOutputs() {
  if (active) { ledcDetach(SHOULDER); ledcDetach(ELBOW); }
  active = false;
  pinMode(SHOULDER, OUTPUT); digitalWrite(SHOULDER, LOW);
  pinMode(ELBOW, OUTPUT); digitalWrite(ELBOW, LOW);
}
bool writePulse(int pin, int us) {
  return ledcWrite(pin, (uint32_t)lroundf(us * 16383.0f / 20000.0f));
}

void cameraTask(void*) {
  static float frame[768];
  Wire.begin(23, 22);
  Wire.setTimeOut(30);
  Wire.setClock(100000);
  if (!camera.begin(0x33, &Wire)) { vTaskDelete(nullptr); return; }
  camera.setMode(MLX90640_CHESS);
  camera.setResolution(MLX90640_ADC_18BIT);
  camera.setRefreshRate(MLX90640_16_HZ);
  Wire.setClock(1000000); // Existing short-cable camera wiring.
  for (;;) {
    for (float &t : frame) t = NAN;
    Observation o = {millis(), false, 0, 0, -273};
    const int result = camera.getFrame(frame);
    bool finite = result == 0;
    float sum = 0, sx = 0, sy = 0;
    int count = 0;
    for (int i = 0; i < 768; ++i) {
      if (!std::isfinite(frame[i])) { finite = false; continue; }
      if (frame[i] > o.peak) o.peak = frame[i];
    }
    // Weighted hot-region centroid. Multiple hot objects can bias this demo.
    const float threshold = fmaxf(MIN_HOT_C, o.peak - 30);
    for (int i = 0; i < 768; ++i) {
      if (std::isfinite(frame[i]) && frame[i] > threshold) {
        const float weight = frame[i] - threshold;
        sum += weight; sx += weight * (i % 32); sy += weight * (i / 32);
        ++count;
      }
    }
    o.valid = finite && count >= 2 && count <= 120 && sum > 0;
    if (o.valid) { o.u = sx / sum; o.v = sy / sum; }
    xQueueOverwrite(observations, &o);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void handleCommand() {
  if (!strcmp(command, "stop")) {
    stopOutputs(); Serial.println("STOP: PWM off");
  } else if (!strcmp(command, "start")) {
    if (!validTarget || millis() - lastFrame > STALE_MS) {
      Serial.println("Need a fresh hot target (>=80 C, >=2 pixels). PWM stays off.");
      return;
    }
    stopOutputs();
    if (!ledcAttach(SHOULDER, 50, 14)) { Serial.println("PWM attach failed"); return; }
    if (!ledcAttach(ELBOW, 50, 14)) {
      ledcDetach(SHOULDER); Serial.println("PWM attach failed"); return;
    }
    active = true;
    shoulderUs = elbowUs = CENTER_US;
    if (!writePulse(SHOULDER, shoulderUs) || !writePulse(ELBOW, elbowUs)) {
      stopOutputs(); Serial.println("PWM write failed"); return;
    }
    Serial.println("START: unloaded servos only; initial move to 1500 us");
  } else {
    Serial.println("Commands: start, stop, help. Re-enter start after target loss.");
  }
}

void setup() {
  stopOutputs();
  Serial.begin(115200);
  observations = xQueueCreate(1, sizeof(Observation));
  if (!observations || xTaskCreate(cameraTask, "camera", 12288, nullptr, 1, nullptr) != pdPASS) {
    Serial.println("Camera task failed; reset board");
    return;
  }
  // Supervision remains responsive even if camera acquisition blocks.
  vTaskPrioritySet(nullptr, 2);
  Serial.println("DEMO: PWM off. Hold hot tool in view, then send start. stop disables PWM.");
}
void loop() {
  Observation o;
  if (observations && xQueueReceive(observations, &o, 0) == pdTRUE) {
    lastFrame = o.at; validTarget = o.valid; u = o.u; v = o.v;
    Serial.printf("target=%s u=%.1f v=%.1f peak=%.1fC PWM=%s pulses=%d,%d\n",
                  o.valid ? "yes" : "no", u, v, o.peak, active ? "ON" : "off", shoulderUs, elbowUs);
  }
  if (active && (!validTarget || millis() - lastFrame > STALE_MS)) {
    stopOutputs(); Serial.println("Target lost/stale: PWM off. Send start to restart.");
  }
  // Limit serial work so a continuous input stream cannot starve supervision.
  for (int n = 0; n < 64 && Serial.available(); ++n) {
    const char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { command[commandLength] = 0; handleCommand(); commandLength = 0; }
    else if (commandLength < sizeof(command) - 1) command[commandLength++] = c;
  }
  if (active && millis() - lastStep >= 20) {
    lastStep = millis();
    // Absolute image-position mapping, not an integrating arm controller.
    const int s = CENTER_US + X_DIRECTION * lroundf(RANGE_US * (u - 15.5f) / 15.5f);
    const int e = CENTER_US + Y_DIRECTION * lroundf(RANGE_US * (v - 11.5f) / 11.5f);
    shoulderUs += constrain(s - shoulderUs, -5, 5);
    elbowUs += constrain(e - elbowUs, -5, 5);
    shoulderUs = constrain(shoulderUs, CENTER_US - RANGE_US, CENTER_US + RANGE_US);
    elbowUs = constrain(elbowUs, CENTER_US - RANGE_US, CENTER_US + RANGE_US);
    if (!writePulse(SHOULDER, shoulderUs) || !writePulse(ELBOW, elbowUs)) {
      stopOutputs(); Serial.println("PWM write failed");
    }
  }
  delay(1);
}
