// Standalone mainboard-v4 detached-servo test. No Python/web/USB host required.
#define TRACKING_NO_ENTRYPOINTS
#include "../thermal_cam/tracking_firmware.h"
#include "board_test_control.h"
#if !TRACKING_PCB_S3
#error "pcb_board_test requires ESP32-S3 mainboard v4"
#endif
static pcbtest::Control boardTest;
static uint32_t lastControlAt=0;
static uint32_t lastHeartbeatAt=0;
static bool heartbeatOn=false;
static uint8_t stopBlinkCode=0;
static uint32_t stopBlinkAt=0;
static void latchStopCode(uint8_t code) {
  stopBlinkCode=code; stopBlinkAt=millis();
}

static void reportBoardInputs(const char* reason) {
  char detail[240];
  snprintf(detail,sizeof detail,"%s: ESTOP_OK=%d PG=%d RELAY=%d START=%d camera=%d age=%lu ms",
    reason,digitalRead(PIN_STOP)==LOW,digitalRead(PIN_MOTOR_PG)==HIGH,
    digitalRead(PIN_ARMED_SENSE)==LOW,digitalRead(PIN_START)==LOW,haveFrame,
    static_cast<unsigned long>(haveFrame?millis()-lastAcquiredAt:0));
  message(detail);
}
static void boardStop(const char* reason) {
  if (boardTest.state==pcbtest::State::Active || boardTest.state==pcbtest::State::WaitRelay) {
    latchStopCode(digitalRead(PIN_STOP)!=LOW?2:
      digitalRead(PIN_MOTOR_PG)!=HIGH?3:
      digitalRead(PIN_ARMED_SENSE)!=LOW?4:6);
  }
  boardTest.stop(); disablePwm(); benchMode=false;
  digitalWrite(PIN_ARM_PERMIT,LOW);
  reportBoardInputs(reason);
}
static void readDebugCommands() {
  for (int i=0;i<64&&Serial.available();++i) {
    char c=static_cast<char>(Serial.read());
    if (c=='\n'||c=='\r') {
      command[commandLength]='\0';
      if (!commandOverflow && !strcmp(command,"stop")) boardStop("Stopped; release then press physical START to restart");
      else if (!commandOverflow && !strcmp(command,"status")) reportBoardInputs("PCB inputs");
      else if (commandLength||commandOverflow) message("Standalone board test: only stop/status; use physical START and E-stop");
      commandLength=0; commandOverflow=false;
    } else if (commandLength<sizeof(command)-1) command[commandLength++]=c;
    else commandOverflow=true;
  }
}
static bool setDemoPulses() {
  if (pwmMask!=3) {
    disablePwm();
    if (!ledcAttach(PIN_SHOULDER,50,PWM_BITS)) return false;
    pwmMask=1;
    if (!ledcAttach(PIN_ELBOW,50,PWM_BITS)) { disablePwm(); return false; }
    pwmMask=3;
  }
  if (!ledcWrite(PIN_SHOULDER,dutyFor(boardTest.shoulderUs)) ||
      !ledcWrite(PIN_ELBOW,dutyFor(boardTest.elbowUs))) { disablePwm(); return false; }
  pwmAttached=true; benchMode=true; benchJoint=3;
  benchPulse=boardTest.shoulderUs; benchPulse2=boardTest.elbowUs;
  return true;
}
void setup() {
  pinMode(PIN_STATUS_LED,OUTPUT);
  digitalWrite(PIN_STATUS_LED,LOW);
  trackingSetup();
  edgeFilter=false; // Retain the requested edge-filter-off detached demo.
  // Power converter must run before E-stop and motor-PG signals can be read.
  // K1 and PWM remain off; hardware START is still needed to latch servo power.
  if (motion.state!=MotionState::Fault) digitalWrite(PIN_PD_BUCK_EN,HIGH);
  message("Standalone PCB test: converter ready; release START, close E-stop, press START. No computer needed.");
}
void loop() {
  // E-stop/relay/power loss bypasses the 20ms control tick.
  if ((pwmAttached||boardTest.state==pcbtest::State::Active) && !interlockHealthy())
    boardStop("Interlock opened: outputs off; fresh physical START required");
  readDebugCommands();
  if (cameraQueue&&xQueueReceive(cameraQueue,&incoming,0)==pdTRUE) acceptFrame(incoming);
  uint32_t now=millis();
  // Main-loop heartbeat: no blocking delay and independent of motor arming.
  if (stopBlinkCode) {
    const uint32_t phase=(now-stopBlinkAt)%(stopBlinkCode*400u+1800u);
    digitalWrite(PIN_STATUS_LED,phase<stopBlinkCode*400u && phase%400u<200u?HIGH:LOW);
  } else if (now-lastHeartbeatAt>=500) {
    lastHeartbeatAt=now;
    heartbeatOn=!heartbeatOn;
    digitalWrite(PIN_STATUS_LED,heartbeatOn?HIGH:LOW);
  }
  if (now-lastControlAt>=20) {
    lastControlAt=now;
    pcbtest::Inputs in;
    in.startPressed=digitalRead(PIN_START)==LOW;
    in.estopHealthy=digitalRead(PIN_STOP)==LOW;
    in.powerGood=digitalRead(PIN_MOTOR_PG)==HIGH;
    in.relayLatched=digitalRead(PIN_ARMED_SENSE)==LOW;
    in.cameraFresh=haveFrame && now-lastAcquiredAt<=250;
    in.targetValid=detection.valid(); in.u=detection.u; in.v=detection.v;
    const auto previous=boardTest.state;
    if (motion.state==MotionState::Fault) boardTest.stop();
    else boardTest.tick(now,in);
    if (boardTest.state==pcbtest::State::Active) {
      if (!in.cameraFresh && stopBlinkCode!=5) {
        latchStopCode(5);
        reportBoardInputs("Camera stale: PWM off, relay retained; waiting for fresh frames");
      } else if (in.cameraFresh && stopBlinkCode==5) {
        stopBlinkCode=0;
        message("Camera recovered; waiting for stable thermal target");
      }
    }
    digitalWrite(PIN_ARM_PERMIT,boardTest.relayPermit?HIGH:LOW);
    if (boardTest.pwm && interlockHealthy()) {
      if (!setDemoPulses()) { motion.fault(); boardStop("PWM failure; reset PCB after inspection"); }
    } else { disablePwm(); benchMode=false; }
    digitalWrite(PIN_PWM_ENABLE,pwmAttached&&interlockHealthy()?HIGH:LOW);
    if (motion.state==MotionState::Fault) pcbPowerOff();
    if (previous!=boardTest.state) {
      switch (boardTest.state) {
        case pcbtest::State::ReleaseStart:
          if (previous==pcbtest::State::Active || previous==pcbtest::State::WaitRelay)
            latchStopCode(!in.estopHealthy?2:!in.powerGood?3:
              previous==pcbtest::State::WaitRelay || !in.relayLatched?4:
              !in.cameraFresh?5:6);
          reportBoardInputs(!in.estopHealthy?"STOP: E-stop signal":
            !in.powerGood?"STOP: motor power-good":
            previous==pcbtest::State::WaitRelay?"STOP: relay latch timeout":
            !in.relayLatched?"STOP: relay sense lost":
            !in.cameraFresh?"STOP: stale camera":"STOP: controller fault");
          break;
        case pcbtest::State::WaitStart: message("Ready: press physical START"); break;
        case pcbtest::State::WaitRelay: stopBlinkCode=0; message("START received: waiting for relay latch"); break;
        case pcbtest::State::Active: message("Standalone test active; waiting for a stable thermal target"); break;
      }
    }
  }
  if (now-frameWindowAt>=5000) { frameRate=1000.0f*acceptedFrames/(now-frameWindowAt); acceptedFrames=0; frameWindowAt=now; }
  // Optional debug data: bounded transmission, never wait for a connected PC.
  pumpSerial(now); delay(1);
}
