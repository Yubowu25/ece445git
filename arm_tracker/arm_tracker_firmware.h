#pragma once
// Board V4 (ESP32-S3) fume-hood arm firmware, shared by the sketches that
// include it:
//   arm_tracker/arm_tracker.ino                            normal build
//   arm_tracker_coarse_elbow/arm_tracker_coarse_elbow.ino  damaged elbow servo
//   arm_tracker_pretuned/arm_tracker_pretuned.ino          no calibration: arm geometry built in
// A sketch may define ARM_TRACKER_ELBOW_STEP_US before including this file to
// build the damaged-elbow variant, or ARM_TRACKER_PRETUNED (after the constants
// listed in pretuned_sketch.h) to build the pre-tuned one. Each variant keeps
// its own saved settings, so flashing one sketch never disturbs another's.
//
// This file is only hardware plumbing. Every decision (start gate, tracking,
// calibration, motion smoothing, servo protection) is in tracker_core.h and is
// exercised against a simulated arm by tests/test_arm_tracker.cpp.

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_MLX90640.h>
#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "tracker_core.h"
#ifdef ARM_TRACKER_PRETUNED
#include "pretuned_sketch.h"
#endif
#include "web_ui.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select an ESP32-S3 board (ESP32S3 Dev Module): this sketch is for mainboard v4."
#endif

namespace at = armtracker;

// ------------------------------------------------------------------ settings
static const char* WIFI_SSID = "FumeArm";
static const char* WIFI_PASSWORD = "solder445";  // at least 8 characters
static const int WIFI_CHANNEL = 6;
// Camera bus speed and frame rate proven on this arm's cable by pcb_board_test.
static const uint32_t CAMERA_I2C_HZ = 1000000;
#define CAMERA_REFRESH MLX90640_16_HZ  // 16 sub-pages per second = 8 full frames

// ------------------------------------------- board v4 nets -> ESP32-S3 GPIOs
static const int PIN_SDA = 1, PIN_SCL = 2;  // J4 camera
static const int PIN_PWM_ELBOW = 4;         // PWM1 -> U3 -> J8 "SERVO 1": inverted elbow servo
static const int PIN_PWM_BASE = 5;          // PWM2 -> U4 -> J9 "SERVO 2": upright base servo
static const int PIN_START = 6;             // START_N, low while pressed
static const int PIN_FB_ELBOW = 7;          // J11 servo 1 feedback after the 330k/220k divider and buffer
static const int PIN_PWM_ENABLE = 8;        // enables the U3/U4 buffers (hardware also requires the relay)
static const int PIN_FB_BASE = 9;           // J12 servo 2 feedback
static const int PIN_ARMED_SENSE = 10;      // ARMED_SENSE_N, low while relay K1 is latched
static const int PIN_STATUS_LED = 11;
static const int PIN_ARM_PERMIT = 12;       // lets START energise K1; dropping it opens K1
static const int PIN_ESTOP_OK = 13;         // ESTOP_OK_N, low while the E-stop loop is closed
static const int PIN_BUCK_EN = 18;          // releases the 6 V servo converter's enable clamp
static const int PIN_MOTOR_PG = 21;         // servo converter power-good
// Both feedback inputs are on ADC1. The board's VBUS and motor-rail dividers are
// on ADC2, which the Wi-Fi radio takes over, so they are deliberately not read:
// the digital power-good and relay-sense signals cover the same ground.

static const int PWM_BITS = 14;

#if defined(ARM_TRACKER_PRETUNED)
static const char* const SETTINGS_KEY = "pre";
typedef at::PretunedController CoreType;
#elif defined(ARM_TRACKER_ELBOW_STEP_US)
static const char* const SETTINGS_KEY = "coarse";
typedef at::Controller CoreType;
#else
static const char* const SETTINGS_KEY = "params";
typedef at::Controller CoreType;
#endif

// Starting values (and factory-reset values) for this build. The pre-tuned
// build takes its own from the sketch's constants instead (pretuned_sketch.h).
#ifndef ARM_TRACKER_PRETUNED
static at::Params variantDefaults() {
  at::Params p = at::defaultParams();
#ifdef ARM_TRACKER_ELBOW_STEP_US
  p.elbowStepUs = ARM_TRACKER_ELBOW_STEP_US;  // elbow pulse only ever changes in jumps this big
  p.zoneOut = 6.0f;                           // rest zone has to cover one elbow jump
  p.zoneIn = 3.0f;
  p.probeMaxUs = 100.0f;                      // a sticky servo needs bigger probe moves
#endif
  return p;
}
#endif

struct FrameMsg {
  uint32_t tEnd;
  at::Blob blob;
};
struct Command {
  char action[12];
  char key[16];
  float x, y;
  int j, m;
};

static CoreType core;
static Adafruit_MLX90640 mlx;
static QueueHandle_t frameQueue = nullptr, commandQueue = nullptr;

// Everything shared between the control loop (core 1), the camera task and the
// web server task (core 0). Copy in and out under shareLock; never hold it long.
static portMUX_TYPE shareLock = portMUX_INITIALIZER_UNLOCKED;
static char sharedStatus[2200];
static at::Params sharedParams;
static uint8_t sharedImage[at::ImgN];
static bool sharedHaveImage = false;
static volatile float cameraFps = 0.0f;
static const char* volatile cameraState = "starting";

static bool pwmAttached = false;
static float feedbackMv[2] = {0.0f, 0.0f};
static uint32_t lastTickAt = 0, lastPublishAt = 0, lastSaveTryAt = 0, loggedMessages = 0, publishedParams = 0;
#ifdef ARM_TRACKER_PRETUNED
static uint32_t savedOrientation = 0;
#endif

// ------------------------------------------------------------------- servos
static bool interlockHealthy() {
  return digitalRead(PIN_ESTOP_OK) == LOW && digitalRead(PIN_ARMED_SENSE) == LOW && digitalRead(PIN_MOTOR_PG) == HIGH;
}

static void pwmOff() {
  static bool parked = false;
  digitalWrite(PIN_PWM_ENABLE, LOW);
  if (parked && !pwmAttached) return;  // already off: called every tick while idle
  parked = true;
  if (pwmAttached) {
    ledcDetach(PIN_PWM_BASE);
    ledcDetach(PIN_PWM_ELBOW);
    pwmAttached = false;
  }
  pinMode(PIN_PWM_BASE, OUTPUT);
  pinMode(PIN_PWM_ELBOW, OUTPUT);
  digitalWrite(PIN_PWM_BASE, LOW);
  digitalWrite(PIN_PWM_ELBOW, LOW);
}

static uint32_t dutyFor(float us) {
  return static_cast<uint32_t>(lroundf(us * ((1u << PWM_BITS) - 1) / 20000.0f));
}

static bool pwmDrive(float baseUs, float elbowUs) {
  if (!pwmAttached) {
    if (!ledcAttach(PIN_PWM_BASE, 50, PWM_BITS)) return false;
    if (!ledcAttach(PIN_PWM_ELBOW, 50, PWM_BITS)) { ledcDetach(PIN_PWM_BASE); return false; }
    pwmAttached = true;
  }
  return ledcWrite(PIN_PWM_BASE, dutyFor(baseUs)) && ledcWrite(PIN_PWM_ELBOW, dutyFor(elbowUs));
}

// Eight samples with the highest and lowest dropped: Wi-Fi bursts put spikes on
// the ESP32 ADC.
static float readFeedbackMv(int pin) {
  uint32_t sum = 0, low = UINT32_MAX, high = 0;
  for (int i = 0; i < 8; ++i) {
    const uint32_t mv = analogReadMilliVolts(pin);
    sum += mv;
    if (mv < low) low = mv;
    if (mv > high) high = mv;
  }
  return static_cast<float>(sum - low - high) / 6.0f;
}

// ------------------------------------------------------------------- camera
// Sole owner of the I2C bus. getFrame() blocks for two sub-pages (about 125 ms),
// so it lives in its own task and never delays the control loop.
static void cameraTask(void*) {
  static float frame[at::ImgN];
  static at::DetectScratch scratch;
  static uint8_t pixels[at::ImgN];

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(30);
  for (;;) {
    Wire.beginTransmission(MLX90640_I2CADDR_DEFAULT);
    if (Wire.endTransmission() == 0) break;
    cameraState = "camera not answering (check J4: GND, 3V3, SDA, SCL)";
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  Wire.setClock(100000);
  // begin() allocates on every call, so a failure here waits for a reset
  // rather than retrying and leaking.
  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
    cameraState = "camera answered but failed to start: press RESET";
    vTaskDelete(nullptr);
    return;
  }
  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(CAMERA_REFRESH);
  Wire.setClock(CAMERA_I2C_HZ);
  // The buffer persists between reads: each read refreshes whichever sub-pages
  // arrived, so a repeated sub-page costs freshness on half the pixels instead
  // of the whole frame.
  for (int i = 0; i < at::ImgN; ++i) frame[i] = NAN;
  cameraState = "waiting for the first frame";

  uint32_t windowAt = millis();
  int windowFrames = 0;
  for (;;) {
    const int error = mlx.getFrame(frame);
    const uint32_t tEnd = millis();
    if (error != 0) {
      cameraState = "camera read errors (cable?)";
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }
    float minTemp, blobFrac, maxPixels;
    portENTER_CRITICAL(&shareLock);
    minTemp = sharedParams.minTempC;
    blobFrac = sharedParams.blobFrac;
    maxPixels = sharedParams.maxPixels;
    portEXIT_CRITICAL(&shareLock);

    FrameMsg msg;
    msg.tEnd = tEnd;
    msg.blob = at::detectHotSpot(frame, minTemp, blobFrac, static_cast<int>(maxPixels), scratch);
    xQueueOverwrite(frameQueue, &msg);
    cameraState = msg.blob.frameOk ? "streaming" : "incomplete frame";

    // 8-bit copy for the page, scaled to this frame's own range.
    float coldest = 1.0e9f, hottest = -1.0e9f;
    for (int i = 0; i < at::ImgN; ++i) {
      if (!isfinite(frame[i])) continue;
      if (frame[i] < coldest) coldest = frame[i];
      if (frame[i] > hottest) hottest = frame[i];
    }
    if (hottest - coldest < 10.0f) hottest = coldest + 10.0f;
    for (int i = 0; i < at::ImgN; ++i) {
      const float scaled = isfinite(frame[i]) ? (frame[i] - coldest) / (hottest - coldest) : 0.0f;
      pixels[i] = static_cast<uint8_t>(at::clampf(scaled, 0.0f, 1.0f) * 255.0f);
    }
    portENTER_CRITICAL(&shareLock);
    memcpy(sharedImage, pixels, sizeof sharedImage);
    sharedHaveImage = true;
    portEXIT_CRITICAL(&shareLock);

    ++windowFrames;
    if (tEnd - windowAt >= 2000) {
      cameraFps = 1000.0f * windowFrames / static_cast<float>(tEnd - windowAt);
      windowFrames = 0;
      windowAt = tEnd;
    }
    vTaskDelay(1);
  }
}

// ----------------------------------------------------------- saved settings
struct StoredParams {
  uint32_t magic;
  uint32_t size;
  at::Params params;
  uint32_t sum;
};
static const uint32_t STORE_MAGIC = 0x314B5441;  // "ATK1"

#ifdef ARM_TRACKER_PRETUNED
// The pre-tuned build also remembers which way round the camera and servos
// turned out to be. Everything it has saved belongs to one set of sketch
// constants: change a constant, re-flash, and it starts again from the sketch.
struct StoredOrientation {
  uint32_t magic;
  at::Orientation orientation;
};
static const uint32_t ORIENT_MAGIC = 0x3154504F;  // "OPT1"
static const char* const HASH_KEY = "prehash";
static const char* const ORIENT_KEY = "preori";
#endif

static void loadSettings() {
  static StoredParams stored;
  Preferences prefs;
  if (!prefs.begin("armtracker", true)) return;  // first boot: nothing saved yet
#ifdef ARM_TRACKER_PRETUNED
  if (prefs.getUInt(HASH_KEY, 0) != sketchPretunedHash()) {
    // Saved under different sketch constants: drop it all, so that nothing
    // stale can come back once the new hash is written.
    prefs.end();
    if (prefs.begin("armtracker", false)) {
      prefs.remove(SETTINGS_KEY);
      prefs.remove(ORIENT_KEY);
      prefs.putUInt(HASH_KEY, sketchPretunedHash());
      prefs.end();
    }
    return;
  }
  StoredOrientation remembered;
  if (prefs.getBytesLength(ORIENT_KEY) == sizeof remembered &&
      prefs.getBytes(ORIENT_KEY, &remembered, sizeof remembered) == sizeof remembered && remembered.magic == ORIENT_MAGIC)
    core.loadOrientation(remembered.orientation);
#endif
  const bool ok = prefs.getBytesLength(SETTINGS_KEY) == sizeof stored &&
                  prefs.getBytes(SETTINGS_KEY, &stored, sizeof stored) == sizeof stored &&
                  stored.magic == STORE_MAGIC && stored.size == sizeof(at::Params) &&
                  stored.sum == at::checksum(stored.params);
  prefs.end();
  if (ok) core.loadParams(stored.params);
}

static bool saveSettings() {
  static StoredParams stored;
  memset(&stored, 0, sizeof stored);
  stored.magic = STORE_MAGIC;
  stored.size = sizeof(at::Params);
  stored.params = core.P;
  stored.sum = at::checksum(stored.params);
  Preferences prefs;
  if (!prefs.begin("armtracker", false)) return false;
  bool ok = prefs.putBytes(SETTINGS_KEY, &stored, sizeof stored) == sizeof stored;
#ifdef ARM_TRACKER_PRETUNED
  ok = ok && prefs.putUInt(HASH_KEY, sketchPretunedHash()) == sizeof(uint32_t);
#endif
  prefs.end();
  return ok;
}

#ifdef ARM_TRACKER_PRETUNED
static bool saveOrientation() {
  StoredOrientation remembered;
  memset(&remembered, 0, sizeof remembered);
  remembered.magic = ORIENT_MAGIC;
  remembered.orientation = core.orientation();
  Preferences prefs;
  if (!prefs.begin("armtracker", false)) return false;
  const bool ok = prefs.putBytes(ORIENT_KEY, &remembered, sizeof remembered) == sizeof remembered &&
                  prefs.putUInt(HASH_KEY, sketchPretunedHash()) == sizeof(uint32_t);
  prefs.end();
  return ok;
}
#endif

// --------------------------------------------------------------- web server
static esp_err_t reply(httpd_req_t* request, const char* type, const char* body, size_t length) {
  httpd_resp_set_type(request, type);
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  return httpd_resp_send(request, body, static_cast<ssize_t>(length));
}

static esp_err_t handlePage(httpd_req_t* request) {
  return reply(request, "text/html; charset=utf-8", WEB_UI, sizeof(WEB_UI) - 1);
}

static void base64(const uint8_t* in, size_t count, char* out) {
  static const char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t o = 0;
  for (size_t i = 0; i < count; i += 3) {
    const uint32_t b0 = in[i], b1 = i + 1 < count ? in[i + 1] : 0, b2 = i + 2 < count ? in[i + 2] : 0;
    const uint32_t triple = (b0 << 16) | (b1 << 8) | b2;
    out[o++] = table[(triple >> 18) & 63];
    out[o++] = table[(triple >> 12) & 63];
    out[o++] = i + 1 < count ? table[(triple >> 6) & 63] : '=';
    out[o++] = i + 2 < count ? table[triple & 63] : '=';
  }
  out[o] = '\0';
}

// The server runs its handlers one at a time on a single task, so these
// static buffers are never shared.
static esp_err_t handleStatus(httpd_req_t* request) {
  static char status[sizeof sharedStatus];
  static uint8_t image[at::ImgN];
  static char encoded[at::ImgN / 3 * 4 + 8];
  static char body[sizeof sharedStatus + sizeof encoded + 160];
  bool haveImage;
  portENTER_CRITICAL(&shareLock);
  memcpy(status, sharedStatus, sizeof status);
  memcpy(image, sharedImage, sizeof image);
  haveImage = sharedHaveImage;
  portEXIT_CRITICAL(&shareLock);
  status[sizeof status - 1] = '\0';

  at::JsonOut out(body, sizeof body);
  out.raw("{\"s\":");
  out.raw(status[0] ? status : "null");
  out.raw(",\"fps\":");
  out.num(cameraFps, 1);
  out.raw(",\"camst\":");
  out.str(cameraState);
  if (haveImage) {
    base64(image, sizeof image, encoded);
    out.raw(",\"img\":\"");
    out.raw(encoded);
    out.raw("\"");
  }
  out.raw("}");
  if (!out.ok()) return httpd_resp_send_500(request);
  return reply(request, "application/json", body, out.size());
}

static esp_err_t handleParams(httpd_req_t* request) {
  static at::Params params;
  static char body[6144];
  portENTER_CRITICAL(&shareLock);
  params = sharedParams;
  portEXIT_CRITICAL(&shareLock);
  const size_t length = at::paramsJson(params, body, sizeof body);
  if (length == 0) return httpd_resp_send_500(request);
  return reply(request, "application/json", body, length);
}

// Commands are only queued here. The control loop applies them, so the
// controller is never touched from two tasks.
static esp_err_t handleCommand(httpd_req_t* request) {
  char query[160], value[24];
  Command command;
  memset(&command, 0, sizeof command);
  if (httpd_req_get_url_query_str(request, query, sizeof query) == ESP_OK) {
    httpd_query_key_value(query, "a", command.action, sizeof command.action);
    httpd_query_key_value(query, "k", command.key, sizeof command.key);
    if (httpd_query_key_value(query, "j", value, sizeof value) == ESP_OK) command.j = atoi(value);
    if (httpd_query_key_value(query, "m", value, sizeof value) == ESP_OK) command.m = atoi(value);
    if (httpd_query_key_value(query, "d", value, sizeof value) == ESP_OK) command.x = strtof(value, nullptr);
    if (httpd_query_key_value(query, "u", value, sizeof value) == ESP_OK) command.x = strtof(value, nullptr);
    if (httpd_query_key_value(query, "v", value, sizeof value) == ESP_OK) command.y = strtof(value, nullptr);
  }
  const bool queued = command.action[0] != '\0' && xQueueSend(commandQueue, &command, 0) == pdTRUE;
  return reply(request, "application/json", queued ? "{\"ok\":1}" : "{\"ok\":0}", 8);
}

static esp_err_t handleNothing(httpd_req_t* request) {
  httpd_resp_set_status(request, "204 No Content");
  return httpd_resp_send(request, nullptr, 0);
}

static void startServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.stack_size = 8192;
  config.core_id = 0;              // keep page traffic off the control loop's core
  config.lru_purge_enable = true;  // browsers hoard connections; recycle the oldest
  httpd_handle_t server = nullptr;
  if (httpd_start(&server, &config) != ESP_OK) return;
  static httpd_uri_t routes[5];
  const char* paths[5] = {"/", "/s", "/p", "/c", "/favicon.ico"};
  esp_err_t (*handlers[5])(httpd_req_t*) = {handlePage, handleStatus, handleParams, handleCommand, handleNothing};
  for (int i = 0; i < 5; ++i) {
    memset(&routes[i], 0, sizeof routes[i]);
    routes[i].uri = paths[i];
    routes[i].method = HTTP_GET;
    routes[i].handler = handlers[i];
    httpd_register_uri_handler(server, &routes[i]);
  }
}

static void dispatch(const Command& command) {
  const char* a = command.action;
  if (!strcmp(a, "track")) core.track();
  else if (!strcmp(a, "hold")) core.hold();
  else if (!strcmp(a, "relax")) core.relax();
  else if (!strcmp(a, "clear")) core.clearFault();
  else if (!strcmp(a, "jog")) core.jog(command.j, at::clampf(command.x, -50.0f, 50.0f));
  else if (!strcmp(a, "lim")) core.setLimitHere(command.j, command.m != 0);
  else if (!strcmp(a, "park")) core.setParkHere();
  else if (!strcmp(a, "fbcal")) core.startFeedbackCal();
  else if (!strcmp(a, "probe")) core.startProbe();
  else if (!strcmp(a, "clrprobes")) core.clearProbes();
  else if (!strcmp(a, "aim")) core.setAim(command.x, command.y);
  else if (!strcmp(a, "aimhere")) core.aimAtSpot();
  else if (!strcmp(a, "set")) core.setParam(command.key, command.y);
#ifdef ARM_TRACKER_PRETUNED
  else if (!strcmp(a, "defaults")) { if (core.factoryReset()) core.forgetOrientation(); }
  else if (!strcmp(a, "recheck")) core.recheck();
  else if (!strcmp(a, "orient")) core.adjustOrientation(command.j);
#else
  else if (!strcmp(a, "defaults")) core.factoryReset();
#endif
}

// ---------------------------------------------------------------- publishing
static void publishParams() {
  portENTER_CRITICAL(&shareLock);
  sharedParams = core.P;
  portEXIT_CRITICAL(&shareLock);
  publishedParams = core.paramVersion();
}

static void publishStatus() {
  static char buffer[sizeof sharedStatus];
  const size_t length = core.statusJson(buffer, sizeof buffer);
  if (length == 0) return;
  portENTER_CRITICAL(&shareLock);
  memcpy(sharedStatus, buffer, length + 1);
  portEXIT_CRITICAL(&shareLock);
}

static void logLine(const char* text) {
#if ARDUINO_USB_CDC_ON_BOOT
  if (!Serial) return;  // on the wall charger there is no USB host: drop, never block
#else
  if (Serial.availableForWrite() < static_cast<int>(strlen(text)) + 2) return;
#endif
  Serial.println(text);
}

void setup() {
  // Drive every power-related output low before it becomes an output.
  digitalWrite(PIN_PWM_ENABLE, LOW); pinMode(PIN_PWM_ENABLE, OUTPUT);
  digitalWrite(PIN_ARM_PERMIT, LOW); pinMode(PIN_ARM_PERMIT, OUTPUT);
  digitalWrite(PIN_BUCK_EN, LOW); pinMode(PIN_BUCK_EN, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW); pinMode(PIN_STATUS_LED, OUTPUT);
  pwmOff();
  pinMode(PIN_ESTOP_OK, INPUT_PULLUP);
  pinMode(PIN_ARMED_SENSE, INPUT_PULLUP);
  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_MOTOR_PG, INPUT);
  pinMode(PIN_FB_BASE, INPUT);
  pinMode(PIN_FB_ELBOW, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_FB_BASE, ADC_11db);
  analogSetPinAttenuation(PIN_FB_ELBOW, ADC_11db);

  Serial.begin(115200);  // optional log only; nothing waits for a host
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif

#ifdef ARM_TRACKER_PRETUNED
  core.configure(sketchPretunedConfig(), sketchPretunedTuning());
#else
  core.setDefaults(variantDefaults());
#endif
  loadSettings();
#ifdef ARM_TRACKER_PRETUNED
  savedOrientation = core.orientationVersion();
#endif
  publishParams();
  publishStatus();

  frameQueue = xQueueCreate(1, sizeof(FrameMsg));
  commandQueue = xQueueCreate(8, sizeof(Command));
  if (!frameQueue || !commandQueue ||
      xTaskCreatePinnedToCore(cameraTask, "camera", 12288, nullptr, 1, nullptr, ARDUINO_RUNNING_CORE) != pdPASS) {
    cameraState = "camera task could not start: press RESET";
  }
  vTaskPrioritySet(nullptr, 2);  // control loop outranks the camera maths on this core

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD, WIFI_CHANNEL, 0, 4);
  startServer();

  // The 6 V converter has to run for the E-stop and power-good signals to
  // exist. This does not power the servos: relay K1 still needs the physical
  // START button, and the PWM buffers stay disabled until the controller arms.
  digitalWrite(PIN_BUCK_EN, HIGH);
  lastTickAt = millis();
}

void loop() {
  const uint32_t now = millis();

  // E-stop, relay or power lost: stop pulses now, not at the next tick.
  if (pwmAttached && !interlockHealthy()) pwmOff();

  FrameMsg frame;
  if (frameQueue && xQueueReceive(frameQueue, &frame, 0) == pdTRUE) core.onFrame(frame.tEnd, frame.blob);
  Command command;
  while (commandQueue && xQueueReceive(commandQueue, &command, 0) == pdTRUE) dispatch(command);

  if (now - lastTickAt >= 10) {
    lastTickAt = now;
    feedbackMv[at::Base] += 0.5f * (readFeedbackMv(PIN_FB_BASE) - feedbackMv[at::Base]);
    feedbackMv[at::Elbow] += 0.5f * (readFeedbackMv(PIN_FB_ELBOW) - feedbackMv[at::Elbow]);
    at::Inputs in;
    in.estopOk = digitalRead(PIN_ESTOP_OK) == LOW;
    in.powerGood = digitalRead(PIN_MOTOR_PG) == HIGH;
    in.relayLatched = digitalRead(PIN_ARMED_SENSE) == LOW;
    in.startPressed = digitalRead(PIN_START) == LOW;
    in.fbMv[at::Base] = feedbackMv[at::Base];
    in.fbMv[at::Elbow] = feedbackMv[at::Elbow];
    core.tick(millis(), in);

    digitalWrite(PIN_ARM_PERMIT, core.relayPermit() ? HIGH : LOW);
    if (core.pwmOn() && interlockHealthy()) {
      if (!pwmDrive(core.pulseUs(at::Base), core.pulseUs(at::Elbow))) {
        pwmOff();
        core.reportPwmFailure();
      }
    } else {
      pwmOff();
    }
    digitalWrite(PIN_PWM_ENABLE, pwmAttached && interlockHealthy() ? HIGH : LOW);
  }

  digitalWrite(PIN_STATUS_LED, core.ledOn(now) ? HIGH : LOW);

  if (core.paramVersion() != publishedParams) publishParams();
  if (now - lastPublishAt >= 100) {
    lastPublishAt = now;
    publishStatus();
  }
  if (core.messageCount() != loggedMessages) {
    loggedMessages = core.messageCount();
    logLine(core.message());
  }
  // Writing flash stalls the loop for a few tens of milliseconds, so settings
  // are saved only while the arm is standing still.
  if (core.dirty() && core.atRest() && !core.busy() && now - core.dirtySince() >= 1500 && now - lastSaveTryAt >= 1500) {
    lastSaveTryAt = now;
    if (saveSettings()) core.clearDirty();
  }
#ifdef ARM_TRACKER_PRETUNED
  if (core.orientationVersion() != savedOrientation && core.atRest() && !core.busy() && now - lastSaveTryAt >= 1500) {
    lastSaveTryAt = now;
    const uint32_t version = core.orientationVersion();
    if (saveOrientation()) savedOrientation = version;
  }
#endif

  delay(1);
}
