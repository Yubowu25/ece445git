#define TRACKING_TEST_S3
#define main legacyFirmwareTests
#include "test_tracking_firmware.cpp"
#undef main

int main() {
  legacyFirmwareTests(0, nullptr);
  fixture();
  check(PIN_SDA==1 && PIN_SCL==2 && PIN_SHOULDER==4 && PIN_ELBOW==5, "S3 PCB routes camera and servos correctly");
  check(PIN_FB_SHOULDER==7 && PIN_FB_ELBOW==9 && PIN_STOP==13, "S3 ADC and stop routes");
  check(stub::digital[PIN_PWM_ENABLE]==LOW && stub::digital[PIN_ARM_PERMIT]==LOW && stub::digital[PIN_PD_BUCK_EN]==LOW, "boot gates motor power off");
  check(Serial.baud==921600, "UART bandwidth supports thermal stream");
  stub::digital[PIN_ARMED_SENSE]=HIGH;
  send("pcbpower on");
  check(stub::digital[PIN_ARM_PERMIT]==HIGH && stub::digital[PIN_PD_BUCK_EN]==HIGH, "power request permits physical START");
  send("demopair 1500 1500"); check(outputsOff(), "no motion before physical relay latch");
  stub::digital[PIN_ARMED_SENSE]=LOW; stub::digital[PIN_MOTOR_PG]=LOW;
  send("demopair 1500 1500"); check(outputsOff(), "no motion without motor power good");
  stub::digital[PIN_MOTOR_PG]=HIGH;
  send("demopair 1400 1600"); loop();
  check(pwmMask==3 && stub::digital[PIN_PWM_ENABLE]==HIGH, "healthy PCB enables both buffered outputs");
  send("stop"); check(stub::digital[PIN_PWM_ENABLE]==LOW && outputsOff(), "stop disables hardware buffers");
  send("demopair 1500 1500"); stub::digital[PIN_STOP]=HIGH; loop();
  check(outputsOff() && stub::digital[PIN_ARM_PERMIT]==LOW && stub::digital[PIN_PD_BUCK_EN]==LOW, "E-stop fault removes permits");
  fixture(); send("pcbpower on"); send("demopair 1500 1500");
  stub::now=benchActivityAt+10000; loop();
  check(outputsOff() && stub::digital[PIN_ARM_PERMIT]==LOW && stub::digital[PIN_PD_BUCK_EN]==LOW, "command timeout removes PCB permits");
  fixture(); send("pcbpower on"); send("pcbpower off");
  check(outputsOff() && stub::digital[PIN_ARM_PERMIT]==LOW, "explicit power off drops relay permit");
  if (cameraQueue) { vQueueDelete(cameraQueue); cameraQueue=nullptr; }
  std::printf("tracking_s3: %d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
