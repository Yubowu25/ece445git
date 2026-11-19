#pragma once
// board_v4.kicad_pcb, U1 ESP32-S3-WROOM-1-N16 (16 MB flash, no PSRAM).
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(TRACKING_TEST_S3)
#define TRACKING_PCB_S3 1
static const int PIN_SDA=1, PIN_SCL=2, PIN_SHOULDER=4, PIN_ELBOW=5, PIN_STOP=13;
static const int PIN_FB_SHOULDER=7, PIN_FB_ELBOW=9;
static const int PIN_PWM_ENABLE=8, PIN_ARM_PERMIT=12, PIN_PD_BUCK_EN=18;
static const int PIN_ARMED_SENSE=10, PIN_MOTOR_PG=21, PIN_START=6;
static const int PIN_STATUS_LED=11; // D2 STATUS, active high through its resistor.
static const unsigned long SERIAL_BAUD=921600;
#else
#define TRACKING_PCB_S3 0
static const int PIN_SDA=23, PIN_SCL=22, PIN_SHOULDER=18, PIN_ELBOW=19, PIN_STOP=20;
static const int PIN_FB_SHOULDER=0, PIN_FB_ELBOW=1;
static const unsigned long SERIAL_BAUD=115200;
#endif
