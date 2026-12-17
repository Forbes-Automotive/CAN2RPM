// Thin wrapper round the ESP32 TWAI driver that allows changing bit rate at run time.
#pragma once
#include <Arduino.h>
#include "driver/twai.h"

#ifndef PIN_CAN_TX
#define PIN_CAN_TX 16   // CAN2RPM board: SN65HVD230 CAN_TX
#endif
#ifndef PIN_CAN_RX
#define PIN_CAN_RX 17   // CAN2RPM board: SN65HVD230 CAN_RX
#endif

namespace bus {

// kbps: 125, 250, 500, 1000. listenOnly: never ACK / transmit (safe for bit-rate detection).
bool begin(uint16_t kbps, bool listenOnly = false);
void end();
uint16_t rate();
bool listenOnly();

bool send(uint32_t id, const uint8_t* data, uint8_t len, bool extended = true, uint32_t timeoutMs = 50);
bool recv(twai_message_t& m, uint32_t timeoutMs);
void flushRx();
void printFrame(const char* tag, const twai_message_t& m);

} // namespace bus
