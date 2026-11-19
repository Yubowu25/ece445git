#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <cstdlib>
#include <cstring>

#include "../thermal_cam/board_config.h"
#include "../thermal_cam/tracking_core.h"
#include "direct_centering.h"
#include "start_gate.h"
#include "visual_servo.h"

#if !TRACKING_PCB_S3
#error Select ESP32S3 Dev Module for the Board V4 tracker.
#endif

namespace {

using visual_servo::Jacobian;
using visual_servo::Pair;
using visual_servo::length;

constexpr int Sda = PIN_SDA, Scl = PIN_SCL;
// The installed base uses servo 2 (J9) and the elbow uses servo 1 (J8).
constexpr int BasePwm = PIN_ELBOW, ElbowPwm = PIN_SHOULDER;
constexpr int BaseFeedback = PIN_FB_ELBOW, ElbowFeedback = PIN_FB_SHOULDER;
constexpr int StartButton = PIN_START, BuckEnable = PIN_PD_BUCK_EN, PwmEnable = PIN_PWM_ENABLE;
constexpr int StatusLed = PIN_STATUS_LED, ArmPermit = PIN_ARM_PERMIT;
constexpr int ArmedSense = PIN_ARMED_SENSE, EstopSense = PIN_STOP, BuckGood = PIN_MOTOR_PG;
constexpr int VbusSense = 17, MotorSense = 14;

constexpr uint32_t FrameTimeoutMs = 650, SettleMs = 300, TrackSettleMs = 140;
constexpr uint32_t StartTimeoutMs = 15000, LearnTimeoutMs = 14000;
constexpr float ProbeUs = 12.0f, LocalTravelUs = 60.0f, JogUs = 20.0f;
constexpr float Gain = 0.30f, MaxTrackStepUs = 6.0f, DeadbandPx = 0.65f;
#if defined(TRACKER_QUICK_BASE_US) && defined(TRACKER_QUICK_ELBOW_US)
constexpr bool QuickStart = true;
constexpr Pair QuickPark{TRACKER_QUICK_BASE_US, TRACKER_QUICK_ELBOW_US};
#else
constexpr bool QuickStart = false;
constexpr Pair QuickPark{};
#endif
constexpr Pair QuickRadius{40.0f, 40.0f};
#if defined(TRACKER_DIRECT_BASE_US) && defined(TRACKER_DIRECT_ELBOW_US)
constexpr bool DirectStart = true;
constexpr Pair DirectPark{TRACKER_DIRECT_BASE_US, TRACKER_DIRECT_ELBOW_US};
#else
constexpr bool DirectStart = false;
constexpr Pair DirectPark{};
#endif
constexpr Pair DirectRadius{60.0f, 60.0f};
constexpr Pair DirectGoal{(tracking::Width - 1) * 0.5f, (tracking::Height - 1) * 0.5f};
constexpr const char* CalibrationKey = QuickStart ? "quick-cal" : "cal";
constexpr int ProbeSamples = 3;
constexpr Pair ProbeOffsets[] = {{0, 0}, {ProbeUs, 0}, {-ProbeUs, 0},
                                {0, ProbeUs}, {0, -ProbeUs}, {0, 0}};
constexpr int ProbeCount = sizeof ProbeOffsets / sizeof ProbeOffsets[0];

enum class Mode { Off, Standby, WaitingForStart, Manual, Learning, Tracking, Centering };
enum class CameraState { Starting, TaskFailed, BusFailed, Probing, Initializing,
                         InitFailed, FirstFrame, ReadFailed, Incomplete, Streaming };

struct Observation {
  uint32_t acquiredAt;
  tracking::DetectionStatus status;
  Pair pixel;
  CameraState cameraState;
  int cameraError;
};

struct Travel {
  Pair low;
  Pair high;

  bool valid() const {
    return low.x >= 500 && low.y >= 500 && high.x <= 2500 && high.y <= 2500 &&
           high.x - low.x >= 2 * ProbeUs && high.y - low.y >= 2 * ProbeUs;
  }

  bool contains(Pair pulse) const {
    return pulse.x >= low.x && pulse.x <= high.x && pulse.y >= low.y && pulse.y <= high.y;
  }

  Pair clamp(Pair pulse) const {
    return {std::fmax(low.x, std::fmin(high.x, pulse.x)),
            std::fmax(low.y, std::fmin(high.y, pulse.y))};
  }
};

struct Calibration {
  uint32_t version;
  Travel travel;
  Pair home;
  Pair goal;
  Jacobian jacobian;

  Travel localTravel() const {
    const Pair radius{LocalTravelUs, LocalTravelUs};
    return {travel.clamp(home - radius), travel.clamp(home + radius)};
  }

  bool valid() const {
    return version == 1 && travel.valid() && travel.contains(home) &&
           goal.x >= 1 && goal.x <= tracking::Width - 2 &&
           goal.y >= 1 && goal.y <= tracking::Height - 2 && jacobian.usable();
  }
};

struct Learning {
  Pair home;
  Pair mean[ProbeCount];
  Pair sum, first;
  int probe, count;
  uint32_t startedAt;
};

Adafruit_MLX90640 camera;
QueueHandle_t observations = nullptr;
Mode mode = Mode::Off;
Observation latest{};
Travel travel{};
Calibration calibration{};
Learning learning{};
Pair commanded{};
visual_servo::DirectCentering centering;
uint32_t waitingSince = 0, lastMove = 0, lastRailSample = 0, lastStatus = 0;
int stableFrames = 0;
float vbus = 0, motorVoltage = 0;
bool pwmAttached = false, travelLimited = false;
bool standaloneEnabled = false, teachingAutomatically = false;
visual_servo::StartGate startGate;
char line[80];
size_t lineLength = 0;
bool lineOverflow = false;

const char* modeName() {
  switch (mode) {
    case Mode::Standby: return startGate.relayPermit() ? "READY" : "STANDBY";
    case Mode::WaitingForStart: return "WAIT_START";
    case Mode::Manual: return "MANUAL";
    case Mode::Learning: return "LEARNING";
    case Mode::Tracking: return "TRACKING";
    case Mode::Centering: return "CENTERING";
    default: return "OFF";
  }
}

const char* cameraStateName() {
  switch (latest.cameraState) {
    case CameraState::TaskFailed: return "task_failed";
    case CameraState::BusFailed: return "bus_failed";
    case CameraState::Probing: return "probe_failed";
    case CameraState::Initializing: return "initializing";
    case CameraState::InitFailed: return "init_failed";
    case CameraState::FirstFrame: return "waiting_for_frame";
    case CameraState::ReadFailed: return "read_failed";
    case CameraState::Incomplete: return "incomplete_frame";
    case CameraState::Streaming:
      return millis() - latest.acquiredAt > FrameTimeoutMs ? "frame_stalled" : "streaming";
    default: return "starting";
  }
}

void reportCamera(CameraState state, int error = 0) {
  const Observation sample{millis(), tracking::DetectionStatus::InvalidFrame, {0, 0}, state, error};
  xQueueOverwrite(observations, &sample);
}

void cameraTask(void*) {
  static float frame[tracking::Pixels];
  static tracking::DetectionWorkspace workspace;
  static const tracking::Calibration preview;
  if (!Wire.begin(Sda, Scl, 100000)) {
    reportCamera(CameraState::BusFailed);
    vTaskDelete(nullptr);
    return;
  }
  Wire.setTimeOut(30);
  for (;;) {
    Wire.beginTransmission(MLX90640_I2CADDR_DEFAULT);
    const int error = Wire.endTransmission();
    if (error == 0) break;
    reportCamera(CameraState::Probing, error);
    vTaskDelay(pdMS_TO_TICKS(500));
  }

  reportCamera(CameraState::Initializing);
  // The Adafruit driver allocates on begin(). After a responding device fails
  // initialization, report the failure and wait for a reset instead of leaking.
  if (!camera.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
    reportCamera(CameraState::InitFailed);
    vTaskDelete(nullptr);
    return;
  }
  camera.setMode(MLX90640_CHESS);
  camera.setResolution(MLX90640_ADC_18BIT);
  camera.setRefreshRate(MLX90640_16_HZ);
  Wire.setClock(400000);
  reportCamera(CameraState::FirstFrame);
  for (;;) {
    for (float& temperature : frame) temperature = NAN;
    Observation sample{millis(), tracking::DetectionStatus::InvalidFrame, {0, 0}, CameraState::ReadFailed, 0};
    sample.cameraError = camera.getFrame(frame);
    if (sample.cameraError == 0) {
      const auto detection = tracking::detect(frame, preview, workspace);
      sample.status = detection.status;
      sample.pixel = {detection.u, detection.v};
      sample.cameraState = detection.status == tracking::DetectionStatus::InvalidFrame
                           ? CameraState::Incomplete : CameraState::Streaming;
    }
    xQueueOverwrite(observations, &sample);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void stopMotion(const char* reason) {
  digitalWrite(PwmEnable, LOW);
  digitalWrite(ArmPermit, LOW);
  if (pwmAttached) {
    ledcDetach(BasePwm);
    ledcDetach(ElbowPwm);
    pwmAttached = false;
  }
  pinMode(BasePwm, OUTPUT);
  pinMode(ElbowPwm, OUTPUT);
  digitalWrite(BasePwm, LOW);
  digitalWrite(ElbowPwm, LOW);
  mode = Mode::Off;
  travelLimited = false;
  teachingAutomatically = false;
  startGate.reset();
  if (reason) Serial.println(reason);
}

bool setPulses(Pair pulse) {
  constexpr float dutyPerUs = 16383.0f / 20000.0f;
  if (!travel.contains(pulse) ||
      !ledcWrite(BasePwm, std::lround(pulse.x * dutyPerUs)) ||
      !ledcWrite(ElbowPwm, std::lround(pulse.y * dutyPerUs))) {
    stopMotion("STOP: PWM write or travel limit");
    return false;
  }
  commanded = pulse;
  lastMove = millis();
  return true;
}

bool vbusReady() { return vbus >= 13.5f && vbus <= 16.5f; }
bool upstreamReady() { return digitalRead(EstopSense) == LOW && digitalRead(BuckGood) == HIGH; }
bool motorReady() {
  return upstreamReady() && digitalRead(ArmedSense) == LOW &&
         motorVoltage >= 4.8f && motorVoltage <= 6.5f;
}

bool freshTarget(uint32_t now, int requiredFrames = 3) {
  return stableFrames >= requiredFrames && now - latest.acquiredAt <= FrameTimeoutMs;
}

bool startMotion(Pair initial, Mode activeMode) {
  if (!ledcAttach(BasePwm, 50, 14)) {
    stopMotion("STOP: base PWM attach failed");
    return false;
  }
  if (!ledcAttach(ElbowPwm, 50, 14)) {
    ledcDetach(BasePwm);
    stopMotion("STOP: elbow PWM attach failed");
    return false;
  }
  pwmAttached = true;
  if (!setPulses(initial)) return false;
  digitalWrite(PwmEnable, HIGH);
  mode = activeMode;
  return true;
}

void beginLearning(bool automatic) {
  learning = {};
  learning.home = commanded;
  learning.startedAt = millis();
  lastMove = learning.startedAt;
  teachingAutomatically = automatic;
  mode = Mode::Learning;
  Serial.println("Learning: keep the tip fixed under the taught hood position.");
}

void waitForPhysicalStart(uint32_t now) {
  const bool automatic = mode == Mode::Standby;
  const bool eligible = upstreamReady() && (!automatic || freshTarget(now));
  const bool relayOff = digitalRead(ArmedSense) == HIGH && motorVoltage < 1.0f;
  // Permit coil current after a settled release, before START's second contact
  // closes. PWM still waits for a debounced press and measured servo power.
  const bool start = startGate.step(now, eligible, digitalRead(StartButton) == LOW, relayOff, motorReady());
  digitalWrite(ArmPermit, startGate.relayPermit() ? HIGH : LOW);
  if (!start) return;
  if (DirectStart) {
    centering = {};
    if (startMotion(DirectPark, Mode::Centering)) Serial.println("CENTERING: physical START accepted.");
    return;
  }
  const bool teach = QuickStart && automatic && !calibration.valid();
  const Pair initial = automatic ? (teach ? QuickPark : calibration.home) : commanded;
  const Mode activeMode = automatic ? (teach ? Mode::Learning : Mode::Tracking) : Mode::Manual;
  if (!startMotion(initial, activeMode)) return;
  if (teach) beginLearning(true);
  else Serial.println(automatic ? "TRACKING: started from saved park pose."
                                : "MANUAL: PWM on. Jog or place the tip under the hood and send learn.");
}

void supervise(uint32_t now) {
  if (now - lastRailSample >= 20) {
    lastRailSample = now;
    vbus = analogReadMilliVolts(VbusSense) * (227.0f / 27000.0f);
    // Raw 6 V supplies the E-stop sense and relay input. Enable it for valid
    // USB-PD even on an uncommissioned arm; START still controls servo power.
    digitalWrite(BuckEnable, vbusReady() ? HIGH : LOW);
    motorVoltage = analogReadMilliVolts(MotorSense) * (147.0f / 47000.0f);
  }
  if (mode == Mode::Off) {
    if (standaloneEnabled && vbusReady()) mode = Mode::Standby;
    return;
  }
  if (!vbusReady()) {
    stopMotion("STOP: 15 V USB-PD rail unavailable");
    return;
  }
  if (mode == Mode::Standby || mode == Mode::WaitingForStart) {
    if (mode == Mode::WaitingForStart && now - waitingSince >= StartTimeoutMs) {
      stopMotion("STOP: Start timed out; check PD power and E-stop");
    } else {
      waitForPhysicalStart(now);
    }
    return;
  }
  if (!motorReady()) {
    stopMotion("STOP: E-stop, relay, or servo supply opened");
  } else if ((mode == Mode::Learning || mode == Mode::Tracking || mode == Mode::Centering) &&
             !freshTarget(now, 1)) {
    stopMotion("STOP: target lost or stale");
  } else if (mode == Mode::Learning && now - learning.startedAt > LearnTimeoutMs) {
    stopMotion("STOP: learning timed out");
  }
}

void updateStatusLed(uint32_t now) {
  const bool ready = mode == Mode::Standby && startGate.relayPermit();
  const bool pattern = ready ? now % 500 < 250 : now % 1000 < 100;
  digitalWrite(StatusLed, teachingAutomatically ? now % 200 < 100 : pwmAttached || pattern);
}

bool settled(uint32_t acquiredAt, uint32_t delayMs) {
  // Use the acquisition start, and reject a queued pre-move frame across rollover.
  const uint32_t elapsed = acquiredAt - lastMove;
  return elapsed >= delayMs && elapsed < 0x80000000u;
}

bool saveCalibration();

void learnFrom(Observation sample) {
  if (!settled(sample.acquiredAt, SettleMs)) return;
  if (!learning.count) learning.first = sample.pixel;
  if (length(sample.pixel - learning.first) > 0.7f) {
    stopMotion("STOP: tip or arm moved while measuring a settled pose");
    return;
  }
  learning.sum = learning.sum + sample.pixel;
  if (++learning.count < ProbeSamples) return;
  learning.mean[learning.probe] = learning.sum * (1.0f / ProbeSamples);
  if (++learning.probe < ProbeCount) {
    learning.sum = {};
    learning.count = 0;
    setPulses(learning.home + ProbeOffsets[learning.probe]);
    return;
  }

  const Pair* p = learning.mean;
  const Pair goal = (p[0] + p[5]) * 0.5f;
  const Jacobian jacobian{(p[1] - p[2]) * (0.5f / ProbeUs),
                          (p[3] - p[4]) * (0.5f / ProbeUs)};
  const Calibration candidate{1, travel, learning.home, goal, jacobian};
  if (!candidate.valid() || length(p[5] - p[0]) > 0.8f ||
      length((p[1] + p[2]) * 0.5f - goal) > 0.9f ||
      length((p[3] + p[4]) * 0.5f - goal) > 0.9f) {
    stopMotion("STOP: inconsistent or weak probe response; try a bent pose and a fixed tip");
    return;
  }
  calibration = candidate;
  if (teachingAutomatically) {
    stopMotion("Teaching complete. Relay off for calibration save.");
    if (saveCalibration()) Serial.println("Release then press physical START again to track.");
    else calibration = {};
    return;
  }
  mode = Mode::Manual;
  Serial.printf("Learned goal %.2f,%.2f; J base %.3f,%.3f elbow %.3f,%.3f px/us. Send track.\n",
                goal.x, goal.y, jacobian.base.x, jacobian.base.y, jacobian.elbow.x, jacobian.elbow.y);
}

void trackFrom(Observation sample) {
  if (!settled(sample.acquiredAt, TrackSettleMs)) return;
  const Pair error = sample.pixel - calibration.goal;
  travelLimited = false;
  if (length(error) <= DeadbandPx) return;
  const Pair step = calibration.jacobian.correction(error, Gain, MaxTrackStepUs);
  const Pair next = calibration.localTravel().clamp(commanded + step);
  const Pair movement = next - commanded;
  if (length(movement) < 0.05f ||
      length(error + calibration.jacobian.imageDelta(movement)) >= length(error)) {
    travelLimited = true;
    return;
  }
  travelLimited = length(step - movement) > 0.05f;
  setPulses(next);
}

void acceptObservation(Observation sample, uint32_t now) {
  if (sample.acquiredAt - latest.acquiredAt > FrameTimeoutMs) stableFrames = 0;
  latest = sample;
  if (sample.status != tracking::DetectionStatus::Valid || now - sample.acquiredAt > FrameTimeoutMs) {
    stableFrames = 0;
    return;
  }
  if (stableFrames < 3) ++stableFrames;
  if (mode == Mode::Centering && settled(sample.acquiredAt, 180)) {
    Pair next;
    const bool move = centering.next(sample.pixel - DirectGoal, commanded, travel.low, travel.high, next);
    travelLimited = centering.limited();
    if (move) setPulses(next);
  }
  if (mode != Mode::Learning && mode != Mode::Tracking) return;
  // The power supervisor runs before this function and again on every loop.
  if (mode == Mode::Learning) learnFrom(sample);
  else trackFrom(sample);
}

void restoreCalibration() {
  Preferences preferences;
  if (!preferences.begin("thermal-v4", true)) return;
  Calibration saved{};
  const bool loaded = preferences.getBytesLength(CalibrationKey) == sizeof saved &&
                      preferences.getBytes(CalibrationKey, &saved, sizeof saved) == sizeof saved;
  const bool matchesQuickPreset = length(saved.home - QuickPark) < 0.01f &&
      length(saved.travel.low - travel.low) < 0.01f && length(saved.travel.high - travel.high) < 0.01f;
  if (loaded && saved.valid() && (!QuickStart || matchesQuickPreset)) {
    calibration = saved;
    travel = saved.travel;
    standaloneEnabled = true;
  }
  preferences.end();
}

bool saveCalibration() {
  if (mode != Mode::Off || !calibration.valid()) {
    Serial.println("Stop first and learn a valid calibration before saving.");
    return false;
  }
  Preferences preferences;
  const bool opened = preferences.begin("thermal-v4", false);
  const bool saved = opened && preferences.putBytes(CalibrationKey, &calibration, sizeof calibration) == sizeof calibration;
  if (opened) preferences.end();
  Serial.println(saved ? "Calibration and travel saved." : "Calibration save failed.");
  return saved;
}

void printStatus() {
  const uint32_t age = millis() - latest.acquiredAt;
  Serial.printf("%s %s uv=%.2f,%.2f age=%lu pulses=%.1f,%.1f VBUS=%.1f motor=%.1f buck=%d pg=%d "
                "fb_mV=%lu,%lu learned=%s home=%.0f,%.0f limited=%s camera=%s cam_err=%d\n",
                modeName(), tracking::statusName(latest.status), latest.pixel.x, latest.pixel.y,
                static_cast<unsigned long>(age), commanded.x, commanded.y, vbus, motorVoltage,
                vbusReady(), digitalRead(BuckGood) == HIGH,
                static_cast<unsigned long>(analogReadMilliVolts(BaseFeedback)),
                static_cast<unsigned long>(analogReadMilliVolts(ElbowFeedback)),
                calibration.valid() ? "yes" : "no", DirectStart ? DirectPark.x : calibration.home.x,
                DirectStart ? DirectPark.y : calibration.home.y,
                travelLimited ? "yes" : "no", cameraStateName(), latest.cameraError);
}

bool readPulses(float* values, int count) {
  for (int i = 0; i < count; ++i) {
    const char* word = strtok(nullptr, " \t");
    if (!word) return false;
    char* end;
    const long pulse = std::strtol(word, &end, 10);
    if (*end || end == word || pulse < 500 || pulse > 2500) return false;
    values[i] = static_cast<float>(pulse);
  }
  return strtok(nullptr, " \t") == nullptr;
}

void handleCommand() {
  const char* command = strtok(line, " \t");
  if (!command) return;
  float args[4];
  if (!strcmp(command, "stop")) {
    standaloneEnabled = false;
    stopMotion("STOP: PWM and relay permit off");
  } else if (!strcmp(command, "status")) {
    printStatus();
  } else if (DirectStart) {
    Serial.println("Direct tracker: physical START and E-stop; serial commands are stop and status.");
  } else if (!strcmp(command, "limits")) {
    if (mode != Mode::Off || !readPulses(args, 4)) {
      Serial.println("While stopped: limits BASE_MIN BASE_MAX ELBOW_MIN ELBOW_MAX");
      return;
    }
    const Travel proposed{{args[0], args[2]}, {args[1], args[3]}};
    if (!proposed.valid()) {
      Serial.println("Each limit pair needs at least 24 us of verified travel.");
      return;
    }
    travel = proposed;
    calibration = {};
    Serial.println("Limits set for this session. Learn again at the hood position.");
  } else if (!strcmp(command, "enable")) {
    if (mode != Mode::Off || !readPulses(args, 2) || !travel.valid() ||
        !travel.contains({args[0], args[1]}) || !vbusReady() ||
        digitalRead(StartButton) == LOW || digitalRead(ArmedSense) == LOW) {
      Serial.println("Need OFF, verified limits and park pulses, 15 V PD, and released Start: enable BASE_US ELBOW_US");
      return;
    }
    commanded = {args[0], args[1]};
    waitingSince = millis();
    mode = Mode::WaitingForStart;
    Serial.println("Release E-stop and hold the physical Start button until MANUAL (15 s timeout).");
  } else if (!strcmp(command, "jog")) {
    if (mode != Mode::Manual || !readPulses(args, 2) ||
        millis() - lastMove < TrackSettleMs ||
        std::fabs(args[0] - commanded.x) > JogUs || std::fabs(args[1] - commanded.y) > JogUs ||
        !travel.contains({args[0], args[1]})) {
      Serial.println("In MANUAL: jog BASE_US ELBOW_US within limits and 20 us of current pulses.");
      return;
    }
    setPulses({args[0], args[1]});
  } else if (!strcmp(command, "learn")) {
    if (mode != Mode::Manual || !freshTarget(millis()) ||
        !travel.contains(commanded - Pair{ProbeUs, ProbeUs}) ||
        !travel.contains(commanded + Pair{ProbeUs, ProbeUs})) {
      Serial.println("Learning needs MANUAL, a steady visible tip, and 12 us clearance on each joint.");
      return;
    }
    beginLearning(false);
  } else if (!strcmp(command, "track")) {
    if (mode != Mode::Manual || !calibration.valid() || !calibration.localTravel().contains(commanded) ||
        !freshTarget(millis())) {
      Serial.println("Tracking needs MANUAL, fresh tip frames, and a valid calibration near the current pose.");
      return;
    }
    mode = Mode::Tracking;
    Serial.println("TRACKING: bounded incremental corrections on fresh frames.");
  } else if (!strcmp(command, "hold") && mode == Mode::Tracking) {
    mode = Mode::Manual;
    travelLimited = false;
    Serial.println("MANUAL: holding the current pulses");
  } else if (!strcmp(command, "save")) {
    saveCalibration();
  } else {
    Serial.println("limits BASE_MIN BASE_MAX ELBOW_MIN ELBOW_MAX | enable BASE_US ELBOW_US | jog BASE_US ELBOW_US");
    Serial.println("learn | track | hold | stop | status | save | help (all pulse arguments in us)");
  }
}

void pollCommands() {
  for (int count = 0; count < 64 && Serial.available(); ++count) {
    const char byte = Serial.read();
    if (byte == '\r') continue;
    if (byte == '\n') {
      line[lineLength] = '\0';
      if (!lineOverflow) handleCommand();
      lineLength = 0;
      lineOverflow = false;
    } else if (lineLength < sizeof line - 1) {
      line[lineLength++] = byte;
    } else {
      lineOverflow = true;
    }
  }
}

}  // namespace

void setup() {
  for (int output : {PwmEnable, ArmPermit, BuckEnable, StatusLed}) pinMode(output, OUTPUT);
  digitalWrite(BuckEnable, LOW);
  stopMotion(nullptr);
  for (int input : {StartButton, EstopSense, ArmedSense}) pinMode(input, INPUT_PULLUP);
  pinMode(BuckGood, INPUT);
  analogReadResolution(12);
  for (int adc : {VbusSense, MotorSense, BaseFeedback, ElbowFeedback}) analogSetPinAttenuation(adc, ADC_11db);
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(5);
#endif
  latest.status = tracking::DetectionStatus::InvalidFrame;
  if (DirectStart) {
    travel = {DirectPark - DirectRadius, DirectPark + DirectRadius};
    standaloneEnabled = travel.valid();
  } else if (QuickStart) {
    travel = {QuickPark - QuickRadius, QuickPark + QuickRadius};
    standaloneEnabled = travel.valid();
  }
  if (!DirectStart) restoreCalibration();
  observations = xQueueCreate(1, sizeof(Observation));
  if (observations && xTaskCreate(cameraTask, "camera", 12288, nullptr, 1, nullptr) != pdPASS) {
    vQueueDelete(observations);
    observations = nullptr;
  }
  if (!observations) latest.cameraState = CameraState::TaskFailed;
  vTaskPrioritySet(nullptr, 2);
  Serial.println("Board V4 thermal tracker. Outputs off. Send help.");
}

void loop() {
  const uint32_t now = millis();
  supervise(now);
  Observation sample;
  if (observations && xQueueReceive(observations, &sample, 0) == pdTRUE) {
    // Read time after the dequeue so a new frame cannot appear to predate a wrap.
    acceptObservation(sample, millis());
    supervise(millis());
  }
  pollCommands();
  updateStatusLed(now);
  if (now - lastStatus >= 1000 && Serial.availableForWrite() >= 192) {
    lastStatus = now;
    printStatus();
  }
  delay(1);
}
