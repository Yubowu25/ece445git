#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <atomic>
#include "tracking_core.h"
#include "tracking_motion.h"
#include "joint_feedback.h"
using namespace tracking;

#include "board_config.h"
static const uint32_t I2C_HZ=1000000; // Existing short-cable C6 prototype setting.
static const int PWM_BITS=14;
static const float RAD_TO_DEGREES=180.0f/Pi;
struct CameraSample { float frame[Pixels]; float ambient; uint32_t acquiredAt; int error; };
static Adafruit_MLX90640 mlx;
static QueueHandle_t cameraQueue;
static std::atomic<bool> useRealCamera{true};
static CameraSample incoming, simulated;
static DetectionWorkspace scratch;
static Calibration calibration;
static bool edgeFilter = true;
static MotionController motion;
static FeedbackCalibration shoulderFeedback, elbowFeedback;
static FeedbackSample feedback;
static float feedback1Mv=0, feedback2Mv=0;
static uint32_t lastFeedbackAt=0, mismatchSince=0, benchActivityAt=0;
static bool feedbackSampled=false, mismatchActive=false, benchMode=false;
static int pwmMask=0, benchJoint=0;
static float benchPulse=1500, benchPulse2=1500;
static Detection detection;
static uint32_t lastAcquiredAt=0, lastRealReceivedAt=0, lastMotionAt=0;
static uint32_t lastSimulationAt=0, lastStatusAt=0, acceptedFrames=0, frameWindowAt=0;
static float frameRate=0;
static bool haveFrame=false, dryRun=false, pwmAttached=false;
static bool streamFrames=true, statusRequested=true, rawPending=false;
static int stableFrames=0;
static char note[256]="boot: PWM disabled; type help", command[256];
static size_t commandLength=0;
static bool commandOverflow=false;
static char tx[12500];
static size_t txLength=0, txPosition=0;
static float rawFrame[Pixels], rawAmbient=25;
static int simMode=0; // static target, missing, two objects, clipped, moving.
static Point simTarget{290,0};

static void message(const char* text) { snprintf(note,sizeof note,"%s",text); statusRequested=true; }
static bool interlockHealthy() {
#if TRACKING_PCB_S3
  return digitalRead(PIN_STOP)==LOW && digitalRead(PIN_ARMED_SENSE)==LOW && digitalRead(PIN_MOTOR_PG)==HIGH;
#else
  return digitalRead(PIN_STOP)==LOW;
#endif
}
static void pcbPowerOff() {
#if TRACKING_PCB_S3
  digitalWrite(PIN_PWM_ENABLE,LOW);
  digitalWrite(PIN_ARM_PERMIT,LOW);
  digitalWrite(PIN_PD_BUCK_EN,LOW);
#endif
}
static void disablePwm() {
#if TRACKING_PCB_S3
  digitalWrite(PIN_PWM_ENABLE,LOW);
#endif
  if (pwmMask&1) ledcDetach(PIN_SHOULDER);
  if (pwmMask&2) ledcDetach(PIN_ELBOW);
  pwmMask=0;
  pwmAttached=false;
  pinMode(PIN_SHOULDER,OUTPUT); pinMode(PIN_ELBOW,OUTPUT);
  digitalWrite(PIN_SHOULDER,LOW); digitalWrite(PIN_ELBOW,LOW);
}
static uint32_t dutyFor(float us) { return static_cast<uint32_t>(std::lround(us*((1u<<PWM_BITS)-1)/20000.0f)); }
static bool writePwm() {
  float u1,u2;
  return servoPulses(motion.joints,u1,u2) && ledcWrite(PIN_SHOULDER,dutyFor(u1)) && ledcWrite(PIN_ELBOW,dutyFor(u2));
}
static bool enablePwm() {
  if (pwmMask==3) return writePwm(); // HOLD resumes using existing attachments.
  if (pwmMask) disablePwm();
  if (!ledcAttach(PIN_SHOULDER,50,PWM_BITS)) return false;
  pwmMask=1;
  if (!ledcAttach(PIN_ELBOW,50,PWM_BITS)) { ledcDetach(PIN_SHOULDER); pwmMask=0; return false; }
  pwmMask=3;
  pwmAttached=true;
  if (!writePwm()) { disablePwm(); return false; }
  return true;
}
static void stopMotion() { disablePwm(); motion.stop(); dryRun=false; benchMode=false; stableFrames=0; mismatchActive=false; }

static void pollFeedback(uint32_t now) {
  if (feedbackSampled && now-lastFeedbackAt<20) return;
  uint32_t mv1=0,mv2=0;
  for (int i=0;i<8;++i) {
    mv1+=analogReadMilliVolts(PIN_FB_SHOULDER);
    mv2+=analogReadMilliVolts(PIN_FB_ELBOW);
  }
  feedback1Mv=mv1/8.0f; feedback2Mv=mv2/8.0f;
  lastFeedbackAt=millis(); feedbackSampled=true;
  FeedbackSample sample;
  sample.sampledAt=lastFeedbackAt;
  sample.valid=useRealCamera && shoulderFeedback.angle(feedback1Mv,sample.joints.q1) && elbowFeedback.angle(feedback2Mv,sample.joints.q2);
  feedback=sample;
  if (sample.valid) motion.observe(sample.joints);
  else motion.clearObservation();
}

// Sole owner of Wire/MLX. Vendor getFrame() may wait indefinitely for data-ready.
// It must never block the higher-priority motion/supervisor on the single-core C6.
static void cameraTask(void*) {
  static CameraSample sample;
  bool ready=false, initializationAttempted=false;
  Wire.begin(PIN_SDA,PIN_SCL); Wire.setTimeOut(30);
  for (;;) {
    if (!useRealCamera) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    if (!ready) {
      Wire.beginTransmission(MLX90640_I2CADDR_DEFAULT);
      if (Wire.endTransmission()!=0) {
        sample.error=-100; sample.acquiredAt=millis(); xQueueOverwrite(cameraQueue,&sample);
        vTaskDelay(pdMS_TO_TICKS(2000)); continue;
      }
      // begin() allocates an I2CDevice internally on each call. Attempt it only
      // once; failed EEPROM initialization requires reboot, not a leaking loop.
      if (initializationAttempted) {
        sample.error=-101; sample.acquiredAt=millis(); xQueueOverwrite(cameraQueue,&sample);
        vTaskDelay(pdMS_TO_TICKS(2000)); continue;
      }
      initializationAttempted=true;
      Wire.setClock(100000);
      ready=mlx.begin(MLX90640_I2CADDR_DEFAULT,&Wire);
      if (!ready) {
        sample.error=-100; sample.acquiredAt=millis(); xQueueOverwrite(cameraQueue,&sample);
        vTaskDelay(pdMS_TO_TICKS(2000)); continue;
      }
      mlx.setMode(MLX90640_CHESS); mlx.setResolution(MLX90640_ADC_18BIT);
      mlx.setRefreshRate(MLX90640_16_HZ); // 16 subpages/s, nominal 8 whole images/s.
      Wire.setClock(I2C_HZ);
    }
    // The public driver reads twice without checking complementary page IDs.
    // NaN initialization makes duplicate subpages fail finite-frame validation.
    for (int i=0;i<Pixels;++i) sample.frame[i]=NAN;
    sample.acquiredAt=millis(); // Conservative timestamp: start of acquisition.
    sample.error=mlx.getFrame(sample.frame); sample.ambient=mlx.getTa(false);
    xQueueOverwrite(cameraQueue,&sample);
    if (sample.error) { vTaskDelay(pdMS_TO_TICKS(50)); }
    else vTaskDelay(1);
  }
}
static void acceptFrame(const CameraSample& sample) {
  if (sample.error) {
    stableFrames=0; detection.status=DetectionStatus::InvalidFrame; motion.hold();
    message(sample.error==-100?"camera missing: check SDA23/SCL22/3V3/GND":"camera read error; HOLD"); return;
  }
  detection=detect(sample.frame,calibration,scratch,!edgeFilter);
  if (millis()-sample.acquiredAt>250 || detection.status==DetectionStatus::InvalidFrame) {
    detection.status=DetectionStatus::InvalidFrame; stableFrames=0; motion.hold();
    message("stale (>250ms), nonfinite or incomplete frame; HOLD"); return;
  }
  haveFrame=true; lastAcquiredAt=sample.acquiredAt; ++acceptedFrames;
  if (useRealCamera) lastRealReceivedAt=millis();
  if (detection.valid()) { if (stableFrames<100) ++stableFrames; }
  else { stableFrames=0; motion.hold(); }
  if (streamFrames) { memcpy(rawFrame,sample.frame,sizeof rawFrame); rawAmbient=std::isfinite(sample.ambient)?sample.ambient:25; rawPending=true; }
  statusRequested=true;
}
static void addBlob(float* frame,float u,float v) {
  for (int y=0;y<Height;++y) for (int x=0;x<Width;++x) {
    const float dx=x-u,dy=y-v,t=25+240*std::exp(-(dx*dx+dy*dy)/1.6f);
    if (t>frame[y*Width+x]) frame[y*Width+x]=t;
  }
}
static bool worldToPixel(Point world,float& u,float& v) {
  const Point e=rotate(Point{world.x-motion.position.x,world.y-motion.position.y},-motion.cameraHeading());
  const float x=e.x-calibration.offsetX,y=e.y-calibration.offsetY,det=calibration.a*calibration.d-calibration.b*calibration.c;
  if (std::fabs(det)<0.001f) return false;
  u=15.5f+(calibration.d*x-calibration.b*y)/det; v=11.5f+(-calibration.c*x+calibration.a*y)/det;
  return std::isfinite(u)&&std::isfinite(v);
}
static void simulate(uint32_t now) {
  for (int i=0;i<Pixels;++i) simulated.frame[i]=25;
  if (simMode==4) simTarget=Point{275+12*std::cos(now*0.0005f),12*std::sin(now*0.0005f)};
  float u=15.5f,v=11.5f;
  if (worldToPixel(simTarget,u,v)&&simMode!=1) addBlob(simulated.frame,u,v);
  if (simMode==2) addBlob(simulated.frame,5,5);
  if (simMode==3) { for (int i=0;i<Pixels;++i) simulated.frame[i]=25; addBlob(simulated.frame,0,10); }
  simulated.ambient=25; simulated.acquiredAt=now; simulated.error=0; acceptFrame(simulated);
}
static bool number(const char* text,float& out) {
  char* end=nullptr; out=strtof(text,&end); return end!=text&&*end=='\0'&&std::isfinite(out);
}
static void handleCommand(char* line) {
  char* words[12]; int count=0; char* save=nullptr;
  for (char* word=strtok_r(line," \t",&save);word&&count<12;word=strtok_r(nullptr," \t",&save)) words[count++]=word;
  if (!count) return;
  const char* verb=words[0];
  if (!strcmp(verb,"stop")&&count==1) { stopMotion(); message("DISARMED; PWM off; supply power requires hardware stop"); }
  else if (!strcmp(verb,"status")&&count==1) statusRequested=true;
  else if (!strcmp(verb,"pcbpower")&&count==2) {
#if TRACKING_PCB_S3
    if (!strcmp(words[1],"off")) { stopMotion(); pcbPowerOff(); message("PCB motor power OFF"); }
    else if (!strcmp(words[1],"on") && useRealCamera && !pwmAttached && motion.state==MotionState::Disarmed) {
      // D4 clamps MOTOR_EN while GPIO18 is low; HIGH releases that clamp.
      // GPIO12 permits relay coil current; physical START must close/latch K1.
      digitalWrite(PIN_PD_BUCK_EN,HIGH); digitalWrite(PIN_ARM_PERMIT,HIGH);
      message("PCB motor power requested: close E-stop and press START; waiting for relay/PG");
    } else message("pcbpower requires on|off; stop and clear faults before on");
#else
    message("pcbpower is only supported on mainboard v4 / ESP32-S3");
#endif
  }
  else if (!strcmp(verb,"edgefilter")&&count==2&&(!strcmp(words[1],"on")||!strcmp(words[1],"off"))) {
    if (pwmAttached||motion.state==MotionState::Track||motion.state==MotionState::Hold) {
      message("stop before changing edge filter"); return;
    }
    edgeFilter=!strcmp(words[1],"on"); calibration.confirmed=false; stableFrames=0; haveFrame=false;
    message(edgeFilter?"edge filter ON":"edge filter OFF: partial regions accepted; full-arm arming blocked");
  }
  else if (!strcmp(verb,"help")&&count==1) message("bench shoulder|elbow US; fbcal shoulder|elbow MV1 DEG1 MV2 DEG2; fbreset; source real|sim; sim tip U V|move|none|two|edge; park [X Y]; map A B C D OX OY; yaw DEG; calibrate; dryrun; arm; stop; clear; stream on|off; status");
  else if (!strcmp(verb,"source")&&count==2&&(!strcmp(words[1],"real")||!strcmp(words[1],"sim"))) {
    stopMotion(); useRealCamera=!strcmp(words[1],"real"); calibration.confirmed=false;
    haveFrame=false; lastRealReceivedAt=0; detection=Detection{};
    feedback.valid=false; motion.clearObservation();
    if (cameraQueue) xQueueReset(cameraQueue);
    message(useRealCamera?"REAL camera; calibration confirmation reset":"SIM camera; all physical servo PWM disabled");
  }
  else if (!strcmp(verb,"demopair")&&count==3) {
    float shoulderUs, elbowUs;
    if (!useRealCamera||!interlockHealthy()||!number(words[1],shoulderUs)||!number(words[2],elbowUs)||
        shoulderUs<500||shoulderUs>2500||elbowUs<500||elbowUs>2500||
        motion.state==MotionState::Track||motion.state==MotionState::Hold||motion.state==MotionState::Fault) {
      message("demopair requires detached servos, real source, closed stop, cleared state, two 500..2500us pulses"); return;
    }
    if (!(benchMode&&benchJoint==3&&pwmMask==3)) {
      stopMotion();
      if (!ledcAttach(PIN_SHOULDER,50,PWM_BITS)) { motion.fault(); return; }
      pwmMask=1;
      if (!ledcAttach(PIN_ELBOW,50,PWM_BITS)) { disablePwm(); motion.fault(); return; }
      pwmMask=3; pwmAttached=true;
    }
    if (!ledcWrite(PIN_SHOULDER,dutyFor(shoulderUs))||!ledcWrite(PIN_ELBOW,dutyFor(elbowUs))) {
      disablePwm(); benchMode=false; motion.fault(); message("FAULT: demo PWM write failed"); return;
    }
    benchJoint=3; benchPulse=shoulderUs; benchPulse2=elbowUs;
    benchMode=true; benchActivityAt=millis();
    message("BENCH: detached two-axis demo; stop or 10s timeout disables both outputs");
  }
  else if ((!strcmp(verb,"bench")||!strcmp(verb,"benchdemo"))&&count==3) {
    const bool fullDemo=!strcmp(verb,"benchdemo"); // Detached GPIO19 servo only.
    float pulse;
    const bool shoulder=!strcmp(words[1],"shoulder"), elbow=!strcmp(words[1],"elbow");
    if (!useRealCamera||!interlockHealthy()||(!shoulder&&!elbow)||(fullDemo&&!elbow)||!number(words[2],pulse)||pulse<(fullDemo?500:1000)||pulse>(fullDemo?2500:2000)||
        motion.state==MotionState::Track||motion.state==MotionState::Hold||motion.state==MotionState::Fault) {
      message("unload/remove links; real source, healthy stop/relay/power inputs, cleared state; bench shoulder|elbow 1000..2000us; benchdemo elbow 500..2500us"); return;
    }
    stopMotion(); // Acknowledged pose is invalid after commissioning motion.
    benchJoint=shoulder?1:2; benchPulse=pulse;
    const int pin=shoulder?PIN_SHOULDER:PIN_ELBOW;
    if (!ledcAttach(pin,50,PWM_BITS)) { motion.fault(); message("FAULT: bench PWM attach failed"); return; }
    pwmMask=benchJoint; pwmAttached=true;
    if (!ledcWrite(pin,dutyFor(pulse))) { motion.fault(); disablePwm(); message("FAULT: bench PWM write failed"); return; }
    benchMode=true; benchActivityAt=millis();
    message("BENCH: ONE unloaded servo PWM on; record ADC/physical angle; stop or 10s timeout disables PWM");
  }
  else if (!strcmp(verb,"fbcal")&&count==6) {
    const bool shoulder=!strcmp(words[1],"shoulder"), elbow=!strcmp(words[1],"elbow");
    if (pwmAttached||motion.state==MotionState::Track||motion.state==MotionState::Hold||(!shoulder&&!elbow)) {
      message("stop before fbcal; use shoulder|elbow plus MV1 PHYSICAL_DEG1 MV2 PHYSICAL_DEG2"); return;
    }
    float f[4];
    for (int i=0;i<4;++i) if (!number(words[i+2],f[i])) { message("fbcal requires four finite measured numbers"); return; }
    FeedbackCalibration& selected=shoulder?shoulderFeedback:elbowFeedback;
    if (!selected.configure(f[0],f[1],f[2],f[3])) { message("fbcal rejected; prior map unchanged. Use 50..2200mV, >=50mV and >=10deg spans"); return; }
    feedback.valid=false; motion.clearObservation(); calibration.confirmed=false;
    message("joint feedback map loaded (ADC-node mV -> PHYSICAL joint deg); verify independent poses; RAM only");
  }
  else if (!strcmp(verb,"fbreset")&&count==1) {
    stopMotion(); shoulderFeedback=FeedbackCalibration{}; elbowFeedback=FeedbackCalibration{};
    feedback.valid=false; motion.clearObservation(); calibration.confirmed=false;
    message("both feedback maps cleared; measured angles unavailable until new calibration");
  }
  else if (!strcmp(verb,"sim")&&!useRealCamera) {
    if (count==4&&!strcmp(words[1],"tip")) {
      float u,v;
      if (!number(words[2],u)||!number(words[3],v)||u<0||u>31||v<0||v>23) { message("sim tip requires U=0..31 V=0..23"); return; }
      const Point e{calibration.a*(u-15.5f)+calibration.b*(v-11.5f)+calibration.offsetX,calibration.c*(u-15.5f)+calibration.d*(v-11.5f)+calibration.offsetY};
      simTarget=motion.targetPosition(e); simMode=0;
    } else if (count==2&&!strcmp(words[1],"none")) simMode=1;
    else if (count==2&&!strcmp(words[1],"two")) simMode=2;
    else if (count==2&&!strcmp(words[1],"edge")) simMode=3;
    else if (count==2&&!strcmp(words[1],"move")) simMode=4;
    else { message("sim tip U V | sim move | sim none | sim two | sim edge"); return; }
    message("simulation changed; physical PWM remains disabled");
  }
  else if (!strcmp(verb,"park")&&(count==1||count==3)) {
    Point p{275,0};
    if (count==3&&(!number(words[1],p.x)||!number(words[2],p.y))) { message("park requires finite X Y mm"); return; }
    if (pwmAttached||!motion.park(p)) { message("park rejected: stop/clear FAULT first; use reachable workspace point"); return; }
    message("park acknowledged; manually match BOTH joints to shown angles before arm");
  }
  else if (!strcmp(verb,"map")&&count==7) {
    if (motion.state==MotionState::Track||motion.state==MotionState::Hold) { message("stop before changing calibration"); return; }
    float f[6];
    for (int i=0;i<6;++i) if (!number(words[i+1],f[i])||std::fabs(f[i])>1000) { message("map: six finite numbers, magnitude <=1000"); return; }
    if (std::fabs(f[0]*f[3]-f[1]*f[2])<0.001f) { message("map rejected: singular transform"); return; }
    calibration.a=f[0]; calibration.b=f[1]; calibration.c=f[2]; calibration.d=f[3]; calibration.offsetX=f[4]; calibration.offsetY=f[5];
    calibration.confirmed=false; haveFrame=false; stableFrames=0; message("map in RAM; validate signs/scale/tip offset before calibrate");
  }
  else if (!strcmp(verb,"yaw")&&count==2) {
    float angle;
    if (pwmAttached||motion.state==MotionState::Track||!number(words[1],angle)||std::fabs(angle)>360) { message("stop first; yaw requires degrees -360..360"); return; }
    motion.cameraYawOffset=angle/RAD_TO_DEGREES; calibration.confirmed=false; stableFrames=0;
    message("camera-to-link yaw changed; calibration confirmation reset");
  }
  else if (!strcmp(verb,"calibrate")&&count==1) {
    if (!useRealCamera||pwmAttached||!freshFeedback(feedback,millis())||!detection.valid()||!haveFrame||millis()-lastAcquiredAt>250||motion.state==MotionState::Track||motion.state==MotionState::Hold) { message("calibrate needs fresh real target AND calibrated joint feedback while stopped"); return; }
    calibration.confirmed=true; message("operator confirmed thermal map/yaw/tip offset and measured joint feedback; RAM only");
  }
  else if (!strcmp(verb,"dryrun")&&count==1) {
    if (useRealCamera) { message("dryrun requires source sim so virtual motion matches simulated images"); return; }
    if (motion.state==MotionState::Disarmed) motion.park(Point{275,0});
    if (motion.start(millis(),haveFrame&&detection.valid()&&stableFrames>=3&&millis()-lastAcquiredAt<=250,true,true)) {
      disablePwm(); dryRun=true; lastMotionAt=millis(); message("SIM dryrun TRACK: real detector/IK/controller, NO physical PWM");
    } else message("dryrun needs 3 valid frames, known park and cleared FAULT");
  }
  else if (!strcmp(verb,"arm")&&count==1) {
    if (!edgeFilter) { message("arm blocked: restore edgefilter on and recalibrate first"); return; }
    if (!useRealCamera) { message("arm rejected for synthetic source; use dryrun"); return; }
    if (benchMode||!feedbackMatchesCommand(feedback,motion.joints,millis())||!inWorkspace(forward(feedback.joints))) {
      message("arm needs bench stopped, measured pose in workspace, and joints within 5deg of park/held command"); return;
    }
    if (motion.start(millis(),haveFrame&&detection.valid()&&stableFrames>=3&&millis()-lastAcquiredAt<=250,calibration.confirmed,interlockHealthy())) {
      dryRun=false; lastMotionAt=millis();
      if (!enablePwm()) { motion.fault(); disablePwm(); message("FAULT: PWM attach/write failed"); }
      else message("TRACK: physical servo PWM enabled");
    } else message("arm needs park, calibrated feedback and fresh target (3 frames), healthy stop/relay/power inputs");
  }
  else if (!strcmp(verb,"clear")&&count==1) {
    if (pwmAttached||(useRealCamera&&!interlockHealthy())) { message("reset hardware stop before clear"); return; }
    motion.clearFault(); message("fault cleared; park and fresh arm required");
  }
  else if (!strcmp(verb,"stream")&&count==2&&(!strcmp(words[1],"on")||!strcmp(words[1],"off"))) {
    streamFrames=!strcmp(words[1],"on"); if (!streamFrames) rawPending=false; message(streamFrames?"raw stream on":"raw stream off; diagnostics on");
  }
  else message("unknown/invalid command; type help");
}
static void pollCommands() {
  for (int i=0;i<64&&Serial.available();++i) {
    const char c=static_cast<char>(Serial.read());
    if (c=='\r'||c=='\n') {
      if (commandOverflow) message("command too long; discarded");
      else if (commandLength) { command[commandLength]='\0'; handleCommand(command); }
      commandLength=0; commandOverflow=false;
    } else if (!commandOverflow&&commandLength<sizeof command-1) command[commandLength++]=c;
    else commandOverflow=true;
  }
}
static void jsonNumber(char* out,size_t size,float value,bool present=true) {
  if (present&&std::isfinite(value)) snprintf(out,size,"%.3f",value); else snprintf(out,size,"null");
}
static void buildStatus(uint32_t now) {
  const bool usable=haveFrame&&detection.valid()&&now-lastAcquiredAt<=250;
  const bool visibleCentroid=haveFrame&&now-lastAcquiredAt<=250&&
    (detection.valid()||detection.status==DetectionStatus::Clipped);
  const Point target=motion.targetPosition(detection.error); Joints targetJoints{};
  const bool reachable=usable&&inWorkspace(target)&&inverse(target,targetJoints);
  float u1=0,u2=0; const bool pose=motion.poseConfirmed&&servoPulses(motion.joints,u1,u2);
  const bool measured=useRealCamera&&freshFeedback(feedback,now);
  const bool feedbackCalibrated=shoulderFeedback.calibrated&&elbowFeedback.calibrated;
  char u[24],v[24],ex[24],ey[24],q1[24],q2[24],p1[24],p2[24],t1[24],t2[24];
  char m1[24],m2[24],mv1[24],mv2[24],e1[24],e2[24];
  jsonNumber(u,sizeof u,detection.u,visibleCentroid); jsonNumber(v,sizeof v,detection.v,visibleCentroid);
  jsonNumber(ex,sizeof ex,detection.error.x,usable); jsonNumber(ey,sizeof ey,detection.error.y,usable);
  jsonNumber(q1,sizeof q1,motion.joints.q1*RAD_TO_DEGREES,pose); jsonNumber(q2,sizeof q2,motion.joints.q2*RAD_TO_DEGREES,pose);
  jsonNumber(p1,sizeof p1,benchMode&&(benchJoint&1)?benchPulse:u1,pose||(benchMode&&(benchJoint&1)));
  jsonNumber(p2,sizeof p2,benchMode&&(benchJoint&2)?(benchJoint==3?benchPulse2:benchPulse):u2,pose||(benchMode&&(benchJoint&2)));
  jsonNumber(t1,sizeof t1,targetJoints.q1*RAD_TO_DEGREES,reachable); jsonNumber(t2,sizeof t2,targetJoints.q2*RAD_TO_DEGREES,reachable);
  jsonNumber(m1,sizeof m1,feedback.joints.q1*RAD_TO_DEGREES,measured);
  jsonNumber(m2,sizeof m2,feedback.joints.q2*RAD_TO_DEGREES,measured);
  jsonNumber(mv1,sizeof mv1,feedback1Mv,feedbackSampled); jsonNumber(mv2,sizeof mv2,feedback2Mv,feedbackSampled);
  jsonNumber(e1,sizeof e1,(motion.joints.q1-feedback.joints.q1)*RAD_TO_DEGREES,measured&&pose);
  jsonNumber(e2,sizeof e2,(motion.joints.q2-feedback.joints.q2)*RAD_TO_DEGREES,measured&&pose);
  const int n=snprintf(tx,sizeof tx,
    "D,{\"state\":\"%s\",\"source\":\"%s\",\"detection\":\"%s\",\"u\":%s,\"v\":%s,\"ex_mm\":%s,\"ey_mm\":%s,"
    "\"q1_cmd_deg\":%s,\"q2_cmd_deg\":%s,\"servo1_us\":%s,\"servo2_us\":%s,\"q1_target_deg\":%s,\"q2_target_deg\":%s,"
    "\"actual_joint_feedback\":%s,\"q1_meas_deg\":%s,\"q2_meas_deg\":%s,\"feedback_valid\":%s,\"feedback_calibrated\":%s,"
    "\"feedback_age_ms\":%lu,\"feedback1_mv\":%s,\"feedback2_mv\":%s,\"joint1_error_deg\":%s,\"joint2_error_deg\":%s,"
    "\"calibrated\":%s,\"pose_confirmed\":%s,\"motor_outputs\":%s,\"dryrun\":%s,"
    "\"stop_input_ok\":%s,\"age_ms\":%lu,\"complete_fps\":%.2f,\"x_cmd_mm\":%.3f,\"y_cmd_mm\":%.3f,\"bench_joint\":%s,\"bench_pulse_us\":%.1f}\n",
    benchMode?"BENCH":motionStateName(motion.state),useRealCamera?"real":"sim",usable?"valid":(detection.valid()?"invalid_frame":statusName(detection.status)),u,v,ex,ey,q1,q2,p1,p2,t1,t2,
    measured?"true":"false",m1,m2,measured?"true":"false",feedbackCalibrated?"true":"false",
    static_cast<unsigned long>(feedbackSampled?now-feedback.sampledAt:0),mv1,mv2,e1,e2,
    calibration.confirmed?"true":"false",pose?"true":"false",pwmAttached?"true":"false",dryRun?"true":"false",
    interlockHealthy()?"true":"false",static_cast<unsigned long>(haveFrame?now-lastAcquiredAt:0),frameRate,motion.position.x,motion.position.y,
    benchMode?(benchJoint==3?"\"both\"":(benchJoint==1?"\"shoulder\"":"\"elbow\"")):"null",benchMode?benchPulse:0.0f);
  txLength=n>0&&n<static_cast<int>(sizeof tx)?static_cast<size_t>(n):0; txPosition=0;
}
static void pumpSerial(uint32_t now) {
  if (txPosition>=txLength) {
    txPosition=txLength=0;
    if (*note) { const int n=snprintf(tx,sizeof tx,"# %s\n",note); txLength=n>0?static_cast<size_t>(n):0; note[0]='\0'; }
    else if (statusRequested||now-lastStatusAt>=50) { buildStatus(now); lastStatusAt=now; statusRequested=false; }
    else if (rawPending&&streamFrames) {
      int n=snprintf(tx,sizeof tx,"T,%.1f",rawAmbient);
      for (int i=0;i<Pixels&&n<static_cast<int>(sizeof tx)-24;++i) n+=snprintf(tx+n,sizeof tx-n,",%.1f",rawFrame[i]);
      if (n>0&&n<static_cast<int>(sizeof tx)-1) { tx[n++]='\n'; txLength=static_cast<size_t>(n); }
      rawPending=false;
    }
  }
  // HWCDC's connection check re-primes USB TX after a transient disconnect.
  // availableForWrite() alone cannot recover once the ring buffer is full.
#if defined(ARDUINO_ARCH_ESP32) && ARDUINO_USB_CDC_ON_BOOT
  if (!Serial) return;
#endif
  if (txPosition<txLength) {
    size_t count=txLength-txPosition; if (count>256) count=256;
#if defined(ARDUINO_ARCH_ESP32) && !ARDUINO_USB_CDC_ON_BOOT
    const int available=Serial.availableForWrite();
    if (available<=0) return;
    if (count>static_cast<size_t>(available)) count=available;
#endif
    txPosition+=Serial.write(reinterpret_cast<const uint8_t*>(tx+txPosition),count);
  }
}
#ifdef TRACKING_NO_ENTRYPOINTS
static void trackingSetup() {
#else
void setup() {
#endif
#if TRACKING_PCB_S3
  digitalWrite(PIN_PWM_ENABLE,LOW); pinMode(PIN_PWM_ENABLE,OUTPUT);
  digitalWrite(PIN_ARM_PERMIT,LOW); pinMode(PIN_ARM_PERMIT,OUTPUT);
  digitalWrite(PIN_PD_BUCK_EN,LOW); pinMode(PIN_PD_BUCK_EN,OUTPUT);
  pinMode(PIN_ARMED_SENSE,INPUT_PULLUP); pinMode(PIN_MOTOR_PG,INPUT);
  pinMode(PIN_START,INPUT_PULLUP);
#endif
  disablePwm(); pinMode(PIN_STOP,INPUT_PULLUP); // NC to GND; open/unplugged inhibits.
  pinMode(PIN_FB_SHOULDER,INPUT); pinMode(PIN_FB_ELBOW,INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_FB_SHOULDER,ADC_11db);
  analogSetPinAttenuation(PIN_FB_ELBOW,ADC_11db);
  Serial.begin(SERIAL_BAUD); // No waiting for USB: supervision runs even without a PC.
#if defined(ARDUINO_ARCH_ESP32) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(1); // Bound retries while allowing HWCDC to re-prime a full TX queue.
#endif
  cameraQueue=xQueueCreate(1,sizeof(CameraSample)); vTaskPrioritySet(nullptr,2);
  if (!cameraQueue||xTaskCreate(cameraTask,"thermal",12288,nullptr,1,nullptr)!=pdPASS) { motion.fault(); message("FAULT: camera task/queue allocation failed"); }
  frameWindowAt=millis(); lastMotionAt=millis();
}
#ifndef TRACKING_NO_ENTRYPOINTS
void loop() {
  uint32_t now=millis();
  if (pwmAttached&&!interlockHealthy()) { motion.fault(); disablePwm(); benchMode=false; message("FAULT: NC stop opened; PWM off"); }
  pollCommands(); pollFeedback(millis());
  if (cameraQueue&&useRealCamera&&xQueueReceive(cameraQueue,&incoming,0)==pdTRUE) acceptFrame(incoming);
  if (!useRealCamera&&now-lastSimulationAt>=125) { lastSimulationAt=now; simulate(now); }
  now=millis(); // A camera task can publish a timestamp newer than loop entry.
  const MotionState previous=motion.state;
  if (!freshFeedback(feedback,now)) motion.clearObservation();
  if (benchMode&&now-benchActivityAt>=10000) { stopMotion(); pcbPowerOff(); message("BENCH timeout: PWM and PCB motor power off"); }
  motion.supervise(now,lastAcquiredAt,haveFrame,dryRun||interlockHealthy());
  if (!dryRun&&!benchMode&&pwmAttached) {
    if (!freshFeedback(feedback,now)||!inWorkspace(forward(feedback.joints))||!lastRealReceivedAt||now-lastRealReceivedAt>=500) motion.fault();
    // A sustained large command/measurement error can indicate a blocked or
    // unpowered servo. Allow ordinary response lag, then latch a fault.
    const bool mismatch=!feedbackMatchesCommand(feedback,motion.joints,now,10.0f/RAD_TO_DEGREES);
    if (mismatch&&!mismatchActive) { mismatchActive=true; mismatchSince=now; }
    else if (!mismatch) mismatchActive=false;
    if (mismatchActive&&now-mismatchSince>=1000) motion.fault();
  }
  if (motion.state==MotionState::Track&&now-lastMotionAt>=20) {
    const uint32_t elapsed=now-lastMotionAt; lastMotionAt=now;
    if (elapsed>50) motion.hold();
    else if (haveFrame&&detection.valid()&&now-lastAcquiredAt<=250) motion.step(detection.error,0.020f);
    else motion.hold();
    if (pwmAttached&&!writePwm()) motion.fault();
  }
  if ((motion.state==MotionState::Fault||(motion.state==MotionState::Disarmed&&!benchMode))&&pwmAttached) { disablePwm(); benchMode=false; }
  if (motion.state!=previous) { statusRequested=true; if (motion.state==MotionState::Fault) message("FAULT: stop, stale sensor, invalid feedback, pose mismatch or PWM; clear and park required"); }
  if (now-frameWindowAt>=5000) { frameRate=1000.0f*acceptedFrames/(now-frameWindowAt); acceptedFrames=0; frameWindowAt=now; }
#if TRACKING_PCB_S3
  if (motion.state==MotionState::Fault) pcbPowerOff();
  digitalWrite(PIN_PWM_ENABLE,pwmAttached&&interlockHealthy()?HIGH:LOW);
#endif
  pumpSerial(now); delay(1);
}

#endif // TRACKING_NO_ENTRYPOINTS
