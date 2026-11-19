// Exercise the actual firmware commands and loop against deliberately small
// hardware test doubles. No camera task, GPIO or physical motor is run here.
#include "../thermal_cam/tracking_firmware.h"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <cmath>

namespace {
int checks = 0;
int failures = 0;

void check(bool condition, const char* description) {
  ++checks;
  if (!condition) {
    ++failures;
    std::fprintf(stderr, "FAIL: %s\n", description);
  }
}

bool near(float a, float b, float tolerance = 0.001f) {
  return std::isfinite(a) && std::fabs(a - b) <= tolerance;
}

bool outputsOff() {
  return !pwmAttached && pwmMask == 0 && !stub::pwmAttached[PIN_SHOULDER] &&
         !stub::pwmAttached[PIN_ELBOW];
}

void fixture(bool closedStop = true) {
  if (cameraQueue) vQueueDelete(cameraQueue);
  cameraQueue = nullptr;
  stub::reset();
  stub::now = 1000;
  useRealCamera = true;
  incoming = CameraSample{}; simulated = CameraSample{};
  calibration = Calibration{}; motion = MotionController{};
  edgeFilter = true;
  shoulderFeedback = FeedbackCalibration{}; elbowFeedback = FeedbackCalibration{};
  feedback = FeedbackSample{};
  feedback1Mv = feedback2Mv = 0;
  lastFeedbackAt = mismatchSince = benchActivityAt = 0;
  feedbackSampled = mismatchActive = benchMode = false;
  pwmMask = benchJoint = 0; benchPulse = 1500;
  detection = Detection{};
  lastAcquiredAt = lastRealReceivedAt = lastMotionAt = 0;
  lastSimulationAt = lastStatusAt = acceptedFrames = frameWindowAt = 0;
  frameRate = 0;
  haveFrame = dryRun = pwmAttached = false;
  streamFrames = statusRequested = true; rawPending = false;
  stableFrames = 0; commandLength = 0; commandOverflow = false;
  txLength = txPosition = 0; simMode = 0; simTarget = Point{290, 0};
  std::snprintf(note, sizeof note, "boot");
  setup();
  stub::digital[PIN_STOP] = closedStop ? LOW : HIGH;
#if TRACKING_PCB_S3
  stub::digital[PIN_ARMED_SENSE] = LOW;
  stub::digital[PIN_MOTOR_PG] = HIGH;
#endif
}

void send(const char* text) {
  char buffer[512];
  std::snprintf(buffer, sizeof buffer, "%s", text);
  handleCommand(buffer);
}

std::string status() {
  buildStatus(millis());
  return std::string(tx, txLength);
}

std::string property(const std::string& json, const char* key) {
  const std::string prefix = std::string("\"") + key + "\":";
  const std::size_t found = json.find(prefix);
  if (found == std::string::npos) return "<absent>";
  const std::size_t begin = found + prefix.size();
  const std::size_t end = json.find_first_of(",}", begin);
  return json.substr(begin, end - begin);
}

float numericProperty(const std::string& json, const char* key) {
  const std::string value = property(json, key);
  char* end = nullptr;
  const float converted = std::strtof(value.c_str(), &end);
  return end != value.c_str() && *end == '\0' ? converted : NAN;
}

void loadFeedbackMaps() {
  send("fbcal shoulder 400 -100 1600 20");
  send("fbcal elbow 400 140 1600 20");
}

void centeredCameraFrame(bool runLoop = true) {
  CameraSample sample{};
  for (int i = 0; i < Pixels; ++i) sample.frame[i] = 25;
  addBlob(sample.frame, 15.5f, 11.5f);
  sample.acquiredAt = millis(); sample.ambient = 25; sample.error = 0;
  check(xQueueOverwrite(cameraQueue, &sample) == pdTRUE, "camera fixture publishes through actual one-slot queue");
  if (runLoop) loop();
}

void realReady(bool confirmThermalCalibration = true) {
  fixture();
  loadFeedbackMaps();
  // Independently chosen node readings correspond to q1=-56.6, q2=113.3
  // degrees: close to the documented (275,0) park but not copied from PWM.
  stub::adcMv[PIN_FB_SHOULDER] = 834;
  stub::adcMv[PIN_FB_ELBOW] = 667;
  send("park");
  for (int i = 0; i < 3; ++i) {
    stub::now += 20;
    centeredCameraFrame();
  }
  if (confirmThermalCalibration) send("calibrate");
}

void realArmed() {
  realReady();
  send("arm");
  check(motion.state == MotionState::Track && pwmAttached && pwmMask == 3,
        "real tracking fixture explicitly arms both channels after measured calibration");
}

void bootAndBenchTests() {
  fixture(false);
  check(motion.state == MotionState::Disarmed && outputsOff() && !haveFrame,
        "actual setup boots with both servo signals disabled and no assumed camera");
  check(stub::digital[PIN_SHOULDER] == LOW && stub::digital[PIN_ELBOW] == LOW,
        "disabled signals are driven low");
  Serial.feed("bench shoulder 1500\n"); loop();
  check(outputsOff() && !benchMode, "open normally-closed stop rejects bench command through serial parser");
  stub::digital[PIN_STOP] = LOW;
  Serial.feed("bench shoulder 1500\n"); loop();
  check(benchMode && pwmAttached && pwmMask == 1 && stub::pwmAttached[PIN_SHOULDER] &&
        !stub::pwmAttached[PIN_ELBOW], "bench enables only requested shoulder channel");
  check(!haveFrame && !feedback.valid && motion.state == MotionState::Disarmed,
        "unloaded bench commissioning runs without camera or feedback calibration");
  check(stub::pwmFrequency[PIN_SHOULDER] == 50 &&
        stub::pwmDuty[PIN_SHOULDER] == dutyFor(1500), "bench emits requested 50Hz pulse");
  const std::string bench = status();
  check(property(bench, "state") == "\"BENCH\"" && property(bench, "bench_joint") == "\"shoulder\"" &&
        property(bench, "servo1_us") == "1500.000" && property(bench, "servo2_us") == "null",
        "BENCH diagnostics identify selected physical channel without inventing second PWM");
  check(property(bench, "q1_meas_deg") == "null" && property(bench, "actual_joint_feedback") == "false",
        "raw uncalibrated bench readings never become measured joint angles");
  stub::now = benchActivityAt + 9999U; loop();
  check(benchMode && pwmAttached, "camera absence does not prematurely stop ten-second bench interval");
  stub::now = benchActivityAt + 10000U; loop();
  check(!benchMode && outputsOff(), "exact ten-second bench deadline disables its PWM");

  fixture();
  send("bench shoulder 1000");
  check(benchMode && pwmMask == 1 && stub::pwmDuty[PIN_SHOULDER] == dutyFor(1000),
        "lower 1000us bench bound accepted");
  send("bench elbow 2000");
  check(benchMode && pwmMask == 2 && !stub::pwmAttached[PIN_SHOULDER] &&
        stub::pwmAttached[PIN_ELBOW] && stub::pwmDuty[PIN_ELBOW] == dutyFor(2000),
        "upper bound switches bench to elbow while detaching shoulder");
  send("stop");
  check(outputsOff() && !benchMode && !motion.poseConfirmed, "stop immediately clears bench outputs and pose assumption");
  const char* invalid[] = {"bench shoulder 999", "bench shoulder 2001", "bench elbow nan",
                           "bench elbow inf", "bench wrist 1500"};
  for (const char* commandText : invalid) {
    send(commandText);
    check(outputsOff() && !benchMode, "invalid bench joint or pulse cannot activate PWM");
  }
  send("bench elbow 1500"); stub::digital[PIN_STOP] = HIGH; loop();
  check(motion.state == MotionState::Fault && outputsOff() && !benchMode,
        "opening NC stop immediately disables bench and latches fault");

  fixture(); stub::attachSucceeds = false; send("bench shoulder 1500");
  check(motion.state == MotionState::Fault && outputsOff(), "failed bench PWM attachment remains disabled");
  fixture(); stub::writeSucceeds = false; send("bench shoulder 1500");
  check(motion.state == MotionState::Fault && outputsOff(), "failed bench write detaches its channel");
}

void feedbackCommandsAndAdcTests() {
  fixture();
  loadFeedbackMaps();
  check(shoulderFeedback.calibrated && elbowFeedback.calibrated && !calibration.confirmed,
        "actual fbcal commands configure independent maps without confirming thermal calibration");
  const float previous = shoulderFeedback.mv2;
  send("fbcal shoulder 400 -100 400 20");
  check(shoulderFeedback.calibrated && shoulderFeedback.mv2 == previous,
        "singular feedback command preserves prior calibration");
  send("fbcal shoulder 400 nan 1600 20");
  check(shoulderFeedback.q1deg == -100 && shoulderFeedback.mv2 == previous,
        "nonfinite feedback command cannot replace measured map");
  send("fbcal shoulder 0 -100 1600 20");
  check(shoulderFeedback.mv1 == 400, "ADC-node feedback calibration rejects out-of-range points");
  const float oldA = calibration.a;
  send("map 0 0 0 0 0 0");
  check(calibration.a == oldA, "singular thermal transform command is rejected");

  stub::adcMv[PIN_FB_SHOULDER] = 1000; stub::adcMv[PIN_FB_ELBOW] = 1000;
  loop();
  check(stub::adcReads[PIN_FB_SHOULDER] == 8 && stub::adcReads[PIN_FB_ELBOW] == 8 &&
        near(feedback1Mv, 1000) && near(feedback2Mv, 1000), "actual feedback polling averages eight ADC readings per joint");
  check(feedback.valid && freshFeedback(feedback, millis()) && motion.measuredPoseValid &&
        near(feedback.joints.q1 * RAD_TO_DEGREES, -40) && near(feedback.joints.q2 * RAD_TO_DEGREES, 80),
        "calibrated ADC readings become independent physical joint angles");
  check(near(motion.measuredPosition.x, 383.02222f) && near(motion.measuredPosition.y, 0) &&
        near(motion.cameraHeading() * RAD_TO_DEGREES, 40), "firmware observes measured FK and camera heading");
  const Point expectedTarget = motion.targetPosition(Point{10, 0});
  check(near(expectedTarget.x, 390.68265f) && near(expectedTarget.y, 6.427876f),
        "physical camera target geometry uses actual measured pose instead of park command");
  send("park");
  const std::string measured = status();
  check(property(measured, "actual_joint_feedback") == "true" && property(measured, "feedback_valid") == "true" &&
        property(measured, "q1_meas_deg") == "-40.000" && property(measured, "q2_meas_deg") == "80.000",
        "actual D packet publishes calibrated measured angles");
  check(near(numericProperty(measured, "q1_cmd_deg"), -56.633f) &&
        property(measured, "q1_cmd_deg") != property(measured, "q1_meas_deg"),
        "D packet keeps physical measurement distinct from desired command");
  check(measured.find("nan") == std::string::npos && measured.find("inf") == std::string::npos,
        "valid feedback D diagnostics contain finite numbers only");
  stub::adcMv[PIN_FB_ELBOW] = 0; stub::now += 20; loop();
  check(!feedback.valid && !motion.measuredPoseValid, "invalid reading on either joint invalidates measured pair and geometry");
  const std::string invalid = status();
  check(property(invalid, "actual_joint_feedback") == "false" && property(invalid, "q1_meas_deg") == "null" &&
        property(invalid, "q2_meas_deg") == "null", "invalid paired feedback emits null measured angles, not retained old values");
  send("fbreset");
  check(!shoulderFeedback.calibrated && !elbowFeedback.calibrated && !feedback.valid && outputsOff(),
        "feedback reset clears maps and disables any output");
}

void armingAndFaultTests() {
  fixture(); send("park");
  for (int i = 0; i < 3; ++i) { stub::now += 20; centeredCameraFrame(); }
  send("calibrate"); send("arm");
  check(!calibration.confirmed && outputsOff(), "camera frames and park alone cannot replace missing joint feedback calibration");

  realReady(false); send("arm");
  check(motion.state == MotionState::Ready && outputsOff(), "measured park and three frames still require thermal calibration confirmation");
  send("calibrate");
  check(calibration.confirmed, "real fresh camera plus measured feedback permits explicit calibration confirmation");
  stub::adcMv[PIN_FB_SHOULDER] = 1000; stub::now += 20; centeredCameraFrame();
  send("arm");
  check(outputsOff() && motion.state == MotionState::Ready,
        "measured joint inconsistent with acknowledged park blocks arming");
  stub::adcMv[PIN_FB_SHOULDER] = 834; stub::now += 20; centeredCameraFrame();
  send("arm");
  check(pwmAttached && pwmMask == 3 && motion.state == MotionState::Track &&
        stub::pwmAttached[PIN_SHOULDER] && stub::pwmAttached[PIN_ELBOW],
        "verified real measured park plus fresh frames and calibration enable both servo channels");
  const std::string armedStatus = status();
  check(property(armedStatus, "motor_outputs") == "true" && property(armedStatus, "actual_joint_feedback") == "true",
        "armed diagnostics report physical PWM and actual feedback independently");
  send("stop");
  check(outputsOff() && motion.state == MotionState::Disarmed, "stop disables both tracking PWM channels");

  realArmed();
  stub::adcMv[PIN_FB_SHOULDER] = 0; stub::now += 20; centeredCameraFrame();
  check(motion.state == MotionState::Fault && outputsOff(), "invalid physical feedback faults active tracking even with fresh camera");
  realArmed();
  // Force an expired measurement snapshot while the polling interval has not
  // elapsed, independently exercising the loop's stale-sample guard.
  lastFeedbackAt = millis(); feedback.sampledAt = millis() - 101U;
  centeredCameraFrame();
  check(motion.state == MotionState::Fault && outputsOff() && !motion.measuredPoseValid,
        "stale feedback snapshot faults tracking and clears measured geometry");
  realArmed(); stub::digital[PIN_STOP] = HIGH; loop();
  check(motion.state == MotionState::Fault && outputsOff(), "NC stop disables both active tracking channels at loop entry");

  realArmed(); stub::writeSucceeds = false; stub::now += 20; centeredCameraFrame();
  check(motion.state == MotionState::Fault && outputsOff(), "failed PWM refresh faults and detaches both tracking channels");

  realArmed();
  stub::adcMv[PIN_FB_SHOULDER] = 1000; // finite measured pose, >10 degree shoulder mismatch
  for (int i = 0; i <= 50; ++i) { stub::now += 20; centeredCameraFrame(); }
  check(motion.state == MotionState::Fault && outputsOff(),
        "sustained finite measured-command mismatch faults despite healthy camera and ADC");
}

void simulationIsolationTests() {
  realArmed();
  send("source sim");
  check(outputsOff() && !feedback.valid && !motion.measuredPoseValid && !calibration.confirmed &&
        !useRealCamera && !haveFrame, "switch to simulation detaches physical outputs and clears physical observations");
  stub::digital[PIN_STOP] = HIGH;
  for (int i = 0; i < 3; ++i) { stub::now += 125; loop(); }
  check(detection.valid() && stableFrames >= 3, "actual firmware simulation supplies detector with complete synthetic images");
  send("dryrun");
  check(dryRun && motion.state == MotionState::Track && outputsOff(),
        "synthetic dryrun tracks with all physical PWM detached");
  send("arm"); send("bench shoulder 1500");
  check(outputsOff() && dryRun, "simulated source cannot activate either tracking or bench physical PWM");
  const Point before = motion.position;
  for (int i = 0; i < 15; ++i) { stub::now += 20; loop(); }
  check(outputsOff() && motion.state == MotionState::Track &&
        std::hypot(motion.position.x - before.x, motion.position.y - before.y) > 0.01f,
        "virtual command integrator moves while actual servo channels stay disconnected");
  const std::string simulatedStatus = status();
  check(property(simulatedStatus, "source") == "\"sim\"" &&
        property(simulatedStatus, "actual_joint_feedback") == "false" &&
        property(simulatedStatus, "q1_meas_deg") == "null" &&
        property(simulatedStatus, "q2_meas_deg") == "null" &&
        property(simulatedStatus, "motor_outputs") == "false" && property(simulatedStatus, "dryrun") == "true",
        "simulated D packets never misrepresent ADC readings or virtual pose as actual feedback");
  send("source real");
  check(outputsOff() && !dryRun && !motion.measuredPoseValid && !calibration.confirmed,
        "returning to physical source requires fresh pose and calibration confirmation");
}
}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && !std::strcmp(argv[1], "--dump-diagnostics")) {
    // Emit real firmware JSON packets for the Python viewer parser to validate.
    realReady();
    std::printf("%s", status().c_str());
    stub::adcMv[PIN_FB_ELBOW] = 0; stub::now += 20; loop();
    std::printf("%s", status().c_str());
    send("source sim"); stub::now += 125; loop();
    std::printf("%s", status().c_str());
    fixture(); send("bench shoulder 1500");
    std::printf("%s", status().c_str());
    if (cameraQueue) { vQueueDelete(cameraQueue); cameraQueue = nullptr; }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  bootAndBenchTests();
  fixture(); send("demopair 500 2500");
  check(benchMode && pwmMask==3 && benchJoint==3, "pair demo enables both detached channels");
  check(stub::pwmDuty[PIN_SHOULDER]==dutyFor(500) && stub::pwmDuty[PIN_ELBOW]==dutyFor(2500), "pair axes use independent pulses");
  check(property(status(), "bench_joint")=="\"both\"" && property(status(), "servo2_us")=="2500.000", "pair diagnostics report both outputs");
  send("demopair 1700 1300");
  check(stub::pwmDuty[PIN_SHOULDER]==dutyFor(1700) && stub::pwmDuty[PIN_ELBOW]==dutyFor(1300), "pair commands update both axes");
  stub::now=benchActivityAt+10000U; loop(); check(outputsOff(), "pair timeout disables both");
  for (const char* command : {"demopair 499 1500", "demopair 1500 2501", "demopair nan 1500"}) {
    fixture(); send(command); check(outputsOff(), "invalid pair pulse rejected");
  }
  fixture(false); send("demopair 1500 1500"); check(outputsOff(), "pair requires stop input");
  fixture(); send("source sim"); send("demopair 1500 1500"); check(outputsOff(), "pair rejects simulation");
  fixture(); send("demopair 1500 1500"); stub::digital[PIN_STOP]=HIGH; loop(); check(outputsOff(), "open stop disables pair");
  fixture(); stub::writeSucceeds=false; send("demopair 1500 1500"); check(outputsOff(), "pair PWM failure disables both");
  fixture(); send("edgefilter off");
  check(!edgeFilter && !calibration.confirmed, "edge experiment invalidates calibration");
  send("arm"); check(outputsOff(), "edge-filter-off cannot arm full tracking");
  send("benchdemo elbow 1500"); send("edgefilter on");
  check(!edgeFilter, "edge filter cannot change while PWM active");
  send("stop"); send("edgefilter on"); check(edgeFilter, "edge filter restored while stopped");
  for (const char* command : {"benchdemo elbow 500", "benchdemo elbow 2500"}) {
    fixture(); send(command);
    check(benchMode && pwmMask == 2 && !stub::pwmAttached[PIN_SHOULDER], "full demo enables elbow only");
    check(stub::pwmDuty[PIN_ELBOW] == dutyFor(benchPulse), "full demo pulse reaches output");
    stub::now = benchActivityAt + 10000U; loop();
    check(outputsOff(), "full demo retains timeout");
  }
  for (const char* command : {"benchdemo elbow 499", "benchdemo elbow 2501", "benchdemo shoulder 1500", "benchdemo elbow nan"}) {
    fixture(); send(command); check(outputsOff(), "full demo rejects invalid pulse or joint");
  }
  fixture(false); send("benchdemo elbow 1500"); check(outputsOff(), "full demo requires stop input");
  fixture(); send("source sim"); send("benchdemo elbow 1500"); check(outputsOff(), "full demo rejects synthetic source");
  fixture(); send("benchdemo elbow 1500"); stub::digital[PIN_STOP] = HIGH; loop();
  check(outputsOff() && motion.state == MotionState::Fault, "full demo faults on stop opening");
  feedbackCommandsAndAdcTests();
  armingAndFaultTests();
  simulationIsolationTests();
  if (cameraQueue) { vQueueDelete(cameraQueue); cameraQueue = nullptr; }
  std::printf("tracking_firmware: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
