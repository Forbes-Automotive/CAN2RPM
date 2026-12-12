#pragma once

#include <Arduino.h>
#include "driver/twai.h"
#include <Preferences.h>
#include <ESPAsyncWebServer.h>
#include <AsyncJson.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <ArduinoJson.h>
#include <Update.h>

// ─────────────────────────────────────────────────────────────────
// Debug flags  (0 = off, 1 = on)
// ─────────────────────────────────────────────────────────────────
#define ChassisCANDebug  0   // print raw CAN frames to Serial
#define serialDebug      0   // general Serial talkback
#define serialDebugWifi  0   // WiFi / API Serial talkback

#define wifiHostName  "CAN2RPM"
#define eepRefresh    5000     // EEPROM save interval (ms)

#define pinRX_CAN   17   // SN65HVD230 CAN_RX
#define pinTX_CAN   16   // SN65HVD230 CAN_TX
#define pinCoil     26   // coil trigger output (RPM)
#define onboardLED   2   // on-board LED

#define baudSerial  115200

#define rpmDelay  20   // RPM output update interval (ms)

#define MOTOR1_ID       0x280
#define AFTERMARKET_ID  0x1001

#if serialDebug
  #define DEBUG_PRINT(x)        Serial.print(x)
  #define DEBUG_PRINTLN(x)      Serial.println(x)
  #define DEBUG_PRINTF(fmt,...) Serial.printf(fmt, ##__VA_ARGS__)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  #define DEBUG_PRINTF(fmt,...)
#endif

#if ChassisCANDebug
  #define CAN_DEBUG_PRINT(x)        Serial.print(x)
  #define CAN_DEBUG_PRINTLN(...)    Serial.println(##__VA_ARGS__)
  #define CAN_DEBUG_PRINT_HEX(x)    Serial.print(x, HEX)
#else
  #define CAN_DEBUG_PRINT(x)
  #define CAN_DEBUG_PRINTLN(...)
  #define CAN_DEBUG_PRINT_HEX(x)
#endif

extern bool     selfTest;
extern bool     hasNeedleSweep;
extern uint8_t  sweepSpeed;
extern uint16_t maxRPM;
extern uint16_t clusterRPMLimit;
extern uint16_t tempRPM;

extern uint8_t  ecuMode;               // 0 = Bosch ME7.x, 1 = Aftermarket ECU
extern uint32_t aftermarketCanId;      // CAN ID used for aftermarket RPM frame
extern uint8_t  aftermarketByteLow;    // low-byte index (0..7)
extern uint8_t  aftermarketByteHigh;   // high-byte index (0..7)
extern int32_t  aftermarketMultiplierFx; // fixed-point multiplier (value * 1000)
extern int16_t  aftermarketAddition;   // offset added after scaling

extern const int32_t aftermarketMultiplierScale;

extern volatile uint16_t vehicleRPM;
extern volatile uint32_t lastCAN;
extern volatile bool     rpmTruth;
extern volatile bool     canHealthy;
extern volatile uint32_t lastRpmFrame;    // millis() of the last RPM frame (Motor1 / aftermarket ID)
extern volatile uint32_t canFrameCount;   // frames received since boot
extern volatile uint32_t canBusOffCount;  // bus-off events recovered since boot

extern bool     hasError;
extern bool     triggerLED;
extern bool     tempNeedleSweep;
extern volatile bool needleSweepInProgress;
extern bool     tempDiagTest;
extern uint32_t lastMillis;

extern volatile long frequencyRPM;

extern TaskHandle_t updateRPMHandle;
extern Preferences    pref;
extern AsyncWebServer server;

// Age in ms of a millis() timestamp, safe when another task stamps it
// between our millis() read and this call (would otherwise wrap to ~49 days
// and briefly read as "CAN lost").
static inline uint32_t ageMs(uint32_t nowMs, uint32_t stampMs) {
    const int32_t d = (int32_t)(nowMs - stampMs);
    return d > 0 ? (uint32_t)d : 0;
}

// io / main
void setupTimer();
void setFrequencyRPM(long frequencyHz);
void basicInit();
void setupPins();
void requestNeedleSweep();
bool needleSweepStep(uint32_t nowMs, long& freqOut);
void checkError();

// can
void canInit();
void startCanReceiveTask();
void onBodyRX(const twai_message_t& msg);
void canSupervise();
const char* canStateName();
void canGetCounters(uint32_t& txErr, uint32_t& rxErr, uint32_t& rxMissed, uint32_t& busErr);

// eep
void readEEP();
void writeEEP();

// wifi
void connectWifi();
void checkConnections();
void setupUI();
void generalCallback(const String& key, const String& value);
void extendedCallback(const String& action);
