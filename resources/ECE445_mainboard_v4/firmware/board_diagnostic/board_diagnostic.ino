// Mainboard v4: initial electrical bring-up, motors/accessories DISCONNECTED.
// Arduino-ESP32, ESP32S3 Dev Module. See ../README.md before connecting power.
#include <Arduino.h>
#include <Wire.h>

#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define CONSOLE Serial
#else
#define CONSOLE Serial0
#endif

constexpr int STATUS_LED = 11;
constexpr int BUCK_ENABLE = 18;
constexpr int ARM_PERMIT = 12;
constexpr int PWM_ENABLE = 8;
constexpr int PWM1 = 4;
constexpr int PWM2 = 5;
constexpr int START_N = 6;
constexpr int ESTOP_OK_N = 13;
constexpr int ARMED_SENSE_N = 10;
constexpr int BUCK_PG = 21;
constexpr int VBUS_ADC = 17;
constexpr int MOTOR_ADC = 14;
constexpr int FEEDBACK1_ADC = 7;
constexpr int FEEDBACK2_ADC = 9;
constexpr int BOOT_TEST = 0;
constexpr uint32_t TEST_WINDOW_MS = 60000;
constexpr uint32_t SERVO_FREQUENCY_HZ = 50;
constexpr uint8_t SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t SERVO_PULSE_US = 1500;
constexpr uint32_t SERVO_DUTY =
    (SERVO_PULSE_US * SERVO_FREQUENCY_HZ * (1UL << SERVO_RESOLUTION_BITS) + 500000UL) / 1000000UL;

bool buckOn = false;
bool relayPermitted = false;
bool pwmOn = false;
bool pwm1Attached = false;
bool pwm2Attached = false;
bool automaticPreparationPending = false;
uint32_t buckStarted = 0;
uint32_t lastReport = 0;
uint32_t lastBlink = 0;
bool ledOn = false;
bool bootHeld = false;
bool bootHandled = false;
uint32_t bootPressedAt = 0;

void outputLow(int pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
}

void stopPwm() {
  // Disable the physical buffers before changing or detaching either waveform.
  digitalWrite(PWM_ENABLE, LOW);
  pwmOn = false;
  if (pwm1Attached) {
    ledcWrite(PWM1, 0);
    ledcDetach(PWM1);
    pwm1Attached = false;
  }
  if (pwm2Attached) {
    ledcWrite(PWM2, 0);
    ledcDetach(PWM2);
    pwm2Attached = false;
  }
  outputLow(PWM1);
  outputLow(PWM2);
}

void stopOutputs() {
  automaticPreparationPending = false;
  stopPwm();
  digitalWrite(ARM_PERMIT, LOW);
  digitalWrite(BUCK_ENABLE, LOW);
  buckOn = false;
  relayPermitted = false;
}

void help() {
  CONSOLE.println("Mainboard v4 diagnostic v4: automatic 6V / relay permission; manual PWM.");
  CONSOLE.println("Scope first with SERVOS DISCONNECTED. Startup/reset enables raw 6V.");
  CONSOLE.println("e = restart automatic 6V/relay preparation; physical START still required.");
  CONSOLE.println("s = status, b = raw 6V ON (relay permission OFF), a = permit relay");
  CONSOLE.println("r = revoke relay permission (keep 6V), x = ALL OFF");
  CONSOLE.println("p = PWM ON (both outputs, 50Hz / 1500us), q = PWM OFF only");
  CONSOLE.println("i = scan camera and PD I2C buses, h = this help");
  CONSOLE.println("After boot: each 2s BOOT hold toggles PWM ONLY. Release between holds.");
  CONSOLE.println("ON tests time out after 60 seconds; reset or e starts a new test.");
  CONSOLE.println("Relay permission requires PG=1, ESTOP_OK_N=0, START_N=1.");
  CONSOLE.println("After permission: press physical START to energize/latch the relay.");
  CONSOLE.println("E-stop / PG loss revokes permission; reset, e or a explicitly rearms after clearing.");
  CONSOLE.println("PWM needs relay permission, PG, closed E-stop, COIL_TOP sense LOW, START released.");
  CONSOLE.println("ARMED_SENSE_N senses COIL_TOP, not relay contact closure: measure switched 6V too.");
  CONSOLE.println("No sweep. A 1500us command can still MOVE a connected servo.");
}

void startBuckTest() {
  // A fresh buck test always revokes any previous relay permission.
  stopPwm();
  automaticPreparationPending = false;
  digitalWrite(ARM_PERMIT, LOW);
  relayPermitted = false;
  buckStarted = millis();
  digitalWrite(BUCK_ENABLE, HIGH);
  buckOn = true;
  CONSOLE.println("Raw 6V enabled for 60s. Measure TP4. Relay permission and PWM are OFF.");
}

void revokeRelay() {
  automaticPreparationPending = false;
  stopPwm();
  digitalWrite(ARM_PERMIT, LOW);
  relayPermitted = false;
}

void permitRelay() {
  stopPwm(); // A new relay-permission request never implicitly keeps PWM running.
  if (!buckOn) {
    CONSOLE.println("Relay refused: enable 6V first (b), or restart preparation (e / RESET).");
    return;
  }
  if (digitalRead(BUCK_PG) != HIGH) {
    CONSOLE.println("Relay refused: MOTOR_BUCK_PG is not HIGH. Check TP4 and PG.");
    return;
  }
  if (digitalRead(ESTOP_OK_N) != LOW) {
    CONSOLE.println("Relay refused: E-stop chain is open / ESTOP_OK_N is not LOW.");
    return;
  }
  if (digitalRead(START_N) != HIGH) {
    CONSOLE.println("Relay refused: release START before requesting permission.");
    return;
  }
  buckStarted = millis(); // Allow a full 60-second relay test window.
  automaticPreparationPending = false;
  digitalWrite(ARM_PERMIT, HIGH);
  relayPermitted = true;
  CONSOLE.println("Relay permission ON for 60s. Press START; PWM remains OFF.");
}

void startAutomaticTest() {
  startBuckTest();
  automaticPreparationPending = true;
  CONSOLE.println("Automatic preparation: waiting for PG=1, ESTOP_OK_N=0, START_N=1.");
}

void startPwmTest() {
  if (!buckOn || !relayPermitted || digitalRead(BUCK_PG) != HIGH || digitalRead(ESTOP_OK_N) != LOW) {
    CONSOLE.println("PWM refused: enable 6V, obtain relay permission, check PG and E-stop.");
    return;
  }
  if (digitalRead(ARMED_SENSE_N) != LOW || digitalRead(START_N) != HIGH) {
    CONSOLE.println("PWM refused: press/release START and confirm COIL_TOP_SENSE_N=0, START_N=1.");
    return;
  }
  if (pwmOn) {
    CONSOLE.println("PWM is already ON; q stops PWM, x stops everything.");
    return;
  }
  stopPwm();
  pwm1Attached = ledcAttach(PWM1, SERVO_FREQUENCY_HZ, SERVO_RESOLUTION_BITS);
  if (pwm1Attached) pwm2Attached = ledcAttach(PWM2, SERVO_FREQUENCY_HZ, SERVO_RESOLUTION_BITS);
  if (!pwm1Attached || !pwm2Attached) {
    stopPwm();
    CONSOLE.println("PWM configuration failed; both outputs disabled.");
    return;
  }
  if (!ledcWrite(PWM1, SERVO_DUTY) || !ledcWrite(PWM2, SERVO_DUTY)) {
    stopPwm();
    CONSOLE.println("PWM duty setup failed; both outputs disabled.");
    return;
  }
  // GPIO8 enables Q2; Q3 additionally requires physical coil-feed voltage.
  digitalWrite(PWM_ENABLE, HIGH);
  pwmOn = true;
  buckStarted = millis();
  CONSOLE.println("PWM ON for 60s: J8/J9 pin 3, 50Hz, approximately 1500us HIGH. No sweep.");
}

void report() {
  // Board divider estimates, not a substitute for multimeter measurements.
  float vbus = analogReadMilliVolts(VBUS_ADC) * (227.0f / 27.0f) / 1000.0f;
  float motor = analogReadMilliVolts(MOTOR_ADC) * (147.0f / 47.0f) / 1000.0f;
  CONSOLE.printf("buck_cmd=%s arm_permit=%s pwm=%s auto_prepare=%s PG=%d START_N=%d ESTOP_OK_N=%d COIL_TOP_SENSE_N=%d\n",
                 buckOn ? "ON" : "OFF", relayPermitted ? "ON" : "OFF", pwmOn ? "ON" : "OFF",
                 automaticPreparationPending ? "WAITING" : "DONE/OFF", digitalRead(BUCK_PG),
                 digitalRead(START_N), digitalRead(ESTOP_OK_N),
                 digitalRead(ARMED_SENSE_N));
  if (buckOn) {
    uint32_t elapsed = (uint32_t)(millis() - buckStarted);
    uint32_t remaining = elapsed < TEST_WINDOW_MS ? TEST_WINDOW_MS - elapsed : 0;
    CONSOLE.printf("Test time remaining: %lu seconds\n", (unsigned long)((remaining + 999) / 1000));
  }
  CONSOLE.printf("ADC estimates: VBUS=%.2f V, switched_motor=%.2f V; feedback ADCs=%lu/%lu mV\n",
                 vbus, motor,
                 (unsigned long)analogReadMilliVolts(FEEDBACK1_ADC),
                 (unsigned long)analogReadMilliVolts(FEEDBACK2_ADC));
  CONSOLE.println("Measure raw 6V at TP4 with a meter; motor ADC is a different node.");
}

void scanBus(TwoWire &bus, const char *name) {
  CONSOLE.printf("Scanning %s...\n", name);
  int count = 0;
  for (uint8_t address = 8; address < 120; ++address) {
    bus.beginTransmission(address);
    if (bus.endTransmission() == 0) {
      CONSOLE.printf("  ACK at 0x%02X\n", address);
      ++count;
    }
    yield();
  }
  CONSOLE.printf("%d address(es) acknowledged; ACK alone does not verify device identity.\n", count);
}

void setup() {
  // Outputs are initially OFF during configuration. At the end of setup,
  // enable raw 6V and wait for interlocks before automatic relay permission.
  // PWM always requires an explicit request.
  outputLow(ARM_PERMIT);
  outputLow(PWM_ENABLE);
  outputLow(PWM1);
  outputLow(PWM2);
  outputLow(BUCK_ENABLE);
  outputLow(STATUS_LED);
  pinMode(BOOT_TEST, INPUT_PULLUP);
  for (int pin : {START_N, ESTOP_OK_N, ARMED_SENSE_N, BUCK_PG}) {
    pinMode(pin, INPUT); // External pull-ups are fitted on the PCB.
  }
  CONSOLE.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  Wire.begin(1, 2, 100000);       // Camera: SDA GPIO1, SCL GPIO2.
  Wire.setTimeOut(50);
  Wire1.begin(15, 16, 100000);    // TPS25730: SDA GPIO15, SCL GPIO16.
  Wire1.setTimeOut(50);
  delay(500);
  help();
  startAutomaticTest();
}

void loop() {
  // Supplemental diagnostic interlocks. The physical E-stop must interrupt
  // the coil independently; software/sense readings do not validate that circuit.
  if (relayPermitted && (digitalRead(ESTOP_OK_N) != LOW || digitalRead(BUCK_PG) != HIGH)) {
    revokeRelay();
    CONSOLE.println("Relay permission revoked: E-stop chain open or buck power-good lost.");
  }
  if (pwmOn && digitalRead(ARMED_SENSE_N) != LOW) {
    revokeRelay();
    CONSOLE.println("PWM and relay permission revoked: coil-feed feedback lost. Explicitly rearm.");
  }
  // Expire first, before processing a button gesture or serial request.
  if (buckOn && (uint32_t)(millis() - buckStarted) >= TEST_WINDOW_MS) {
    stopOutputs();
    CONSOLE.println("60-second test timed out; ALL outputs disabled.");
  }
  if (automaticPreparationPending && buckOn && digitalRead(BUCK_PG) == HIGH &&
      digitalRead(ESTOP_OK_N) == LOW && digitalRead(START_N) == HIGH) {
    permitRelay();
  }
  // Allows the unloaded test with a wall charger and no UART adapter.
  // Hold BOOT only AFTER the application is running, not during reset.
  if (digitalRead(BOOT_TEST) == LOW) {
    if (!bootHeld) {
      bootHeld = true;
      bootPressedAt = millis();
    }
    if (!bootHandled && (uint32_t)(millis() - bootPressedAt) >= 2000) {
      bootHandled = true;
      if (!pwmOn) startPwmTest();
      else {
        stopPwm();
        CONSOLE.println("PWM OFF by BOOT; raw 6V and relay permission unchanged.");
      }
    }
  } else {
    bootHeld = false;
    bootHandled = false;
  }
  if (CONSOLE.available()) {
    char command = CONSOLE.read();
    switch (command) {
      case 'e': startAutomaticTest(); break;
      case 'b':
        startBuckTest();
        break;
      case 'a': permitRelay(); break;
      case 'p': startPwmTest(); break;
      case 'q':
        stopPwm();
        CONSOLE.println("PWM OFF; raw 6V and relay permission unchanged.");
        break;
      case 'r':
        revokeRelay();
        CONSOLE.println("Relay permission OFF; raw 6V state unchanged.");
        break;
      case 'x':
        stopOutputs();
        CONSOLE.println("Outputs disabled.");
        break;
      case 's': report(); break;
      case 'i':
        if (buckOn) {
          CONSOLE.println("Send x before scanning I2C.");
        } else {
          scanBus(Wire, "camera bus GPIO1/2");
          scanBus(Wire1, "PD bus GPIO15/16 (configured address 0x20)");
        }
        break;
      case 'h': help(); break;
      default: break; // Ignore terminal line endings.
    }
  }
  uint32_t now = millis();
  uint32_t blinkInterval = pwmOn ? 50 : (relayPermitted ? 100 : (buckOn ? 250 : 500));
  if ((uint32_t)(now - lastBlink) >= blinkInterval) {
    lastBlink = now;
    ledOn = !ledOn;
    digitalWrite(STATUS_LED, ledOn);
  }
  if ((uint32_t)(now - lastReport) >= 2000) {
    lastReport = now;
    report();
  }
}
