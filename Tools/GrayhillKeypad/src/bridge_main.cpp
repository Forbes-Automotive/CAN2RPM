// 500k <-> 250k J1939 gateway for a Grayhill 3K keypad  (env: keypad_bridge)
//
// For keypads whose bit rate cannot be changed in the field (3K Gen 1 J1939, e.g. 3K012-4RC3AG).
// The keypad itself is not modified in any way, so this is fully reversible: remove the bridge.
//
//   Vehicle / main network  500 kbps  <->  ESP32 TWAI + SN65HVD230 (CAN2RPM board, GPIO16/17)
//   Keypad (private segment) 250 kbps  <->  MCP2515 module on SPI (see pins below)
//
// Keypad -> vehicle : every frame is forwarded (key data, address claim, ACKs, BAM transfers).
// Vehicle -> keypad : only 29-bit PDU1 frames addressed to the keypad or to global (0xFF), i.e.
//                     LED/indicator commands (PGN A600h/A700h), PropA config (EF00h), requests
//                     (EA00h), address claim / commanded address (EE00h, TP to global).
//                     This keeps a busy 500k bus from overrunning the 250k segment.
//                     Set FORWARD_ALL_TO_KEYPAD to 1 to pass everything (light buses only).
//
// The keypad's source address is learned from its own traffic (default 0x80 until seen).
// Statistics are printed on the USB serial port every 5 s.

#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>
#include "twai_bus.h"
#include "j1939.h"

using namespace j1939;

// ---- configuration --------------------------------------------------------------------------
#ifndef MCP_CS_PIN
#define MCP_CS_PIN   5        // VSPI: SCK 18, MISO 19, MOSI 23
#endif
#ifndef MCP_CLOCK
#define MCP_CLOCK    MCP_8MHZ // most blue MCP2515 modules use an 8 MHz crystal; MCP_16MHZ otherwise
#endif
#ifndef VEHICLE_KBPS
#define VEHICLE_KBPS 500
#endif
#ifndef FORWARD_ALL_TO_KEYPAD
#define FORWARD_ALL_TO_KEYPAD 0
#endif
static constexpr CAN_SPEED KEYPAD_SPEED = CAN_250KBPS;
// ----------------------------------------------------------------------------------------------

static MCP2515 mcp(MCP_CS_PIN);
static uint8_t keypadSA = 0x80;
static bool    saLearned = false;

// small FIFO for frames waiting for a free MCP2515 TX buffer
static constexpr int QLEN = 64;
static can_frame q[QLEN];
static int qHead = 0, qTail = 0;

static struct {
    uint32_t kpToVeh, vehToKp, vehFiltered, dropKpToVeh, dropVehToKp, mcpErrors;
} st = {};

static bool qPush(const can_frame& f) {
    int n = (qHead + 1) % QLEN;
    if (n == qTail) return false;
    q[qHead] = f; qHead = n; return true;
}
static void qDrain() {
    while (qTail != qHead) {
        if (mcp.sendMessage(&q[qTail]) != MCP2515::ERROR_OK) return;   // all TX buffers busy
        qTail = (qTail + 1) % QLEN;
        ++st.vehToKp;
    }
}

static bool wantedByKeypad(const twai_message_t& m) {
#if FORWARD_ALL_TO_KEYPAD
    return true;
#else
    if (!m.extd) return false;
    uint32_t id = m.identifier;
    if (sa(id) == keypadSA) return false;               // never echo the keypad's own frames
    if (!isPdu1(id)) return false;                      // broadcasts (PDU2) are not for the keypad
    uint8_t da = ps(id);
    return da == keypadSA || da == ADDR_GLOBAL;
#endif
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== CAN2RPM board - Grayhill keypad 500k<->250k bridge ===");

    SPI.begin();
    mcp.reset();
    if (mcp.setBitrate(KEYPAD_SPEED, MCP_CLOCK) != MCP2515::ERROR_OK) Serial.println("MCP2515: setBitrate failed");
    if (mcp.setNormalMode() != MCP2515::ERROR_OK) Serial.println("MCP2515: not responding (check SPI wiring / crystal)");
    else Serial.println("MCP2515: keypad side at 250 kbps");

    if (bus::begin(VEHICLE_KBPS, false)) Serial.printf("TWAI: vehicle side at %u kbps\n", VEHICLE_KBPS);
    else Serial.println("TWAI: start failed");
}

void loop() {
    // keypad (250k) -> vehicle (500k)
    can_frame f;
    for (int i = 0; i < 8 && mcp.readMessage(&f) == MCP2515::ERROR_OK; ++i) {
        bool ext = f.can_id & CAN_EFF_FLAG;
        uint32_t id = ext ? (f.can_id & CAN_EFF_MASK) : (f.can_id & CAN_SFF_MASK);
        if (f.can_id & CAN_RTR_FLAG) continue;
        if (ext && sa(id) < 0xFE && (!saLearned || sa(id) != keypadSA)) {
            keypadSA = sa(id); saLearned = true;
            Serial.printf("Keypad source address: 0x%02X\n", keypadSA);
        }
        if (bus::send(id, f.data, f.can_dlc, ext, 0)) ++st.kpToVeh; else ++st.dropKpToVeh;
    }

    // vehicle (500k) -> keypad (250k)
    twai_message_t m;
    for (int i = 0; i < 16 && bus::recv(m, 0); ++i) {
        if (m.rtr || !wantedByKeypad(m)) { ++st.vehFiltered; continue; }
        can_frame o = {};
        o.can_id = m.extd ? (m.identifier | CAN_EFF_FLAG) : m.identifier;
        o.can_dlc = m.data_length_code > 8 ? 8 : m.data_length_code;
        memcpy(o.data, m.data, o.can_dlc);
        if (!qPush(o)) ++st.dropVehToKp;
    }
    qDrain();

    // keep both controllers healthy
    uint8_t eflg = mcp.getErrorFlags();
    if (eflg & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) { ++st.mcpErrors; mcp.clearRXnOVRFlags(); }
    twai_status_info_t ts;
    if (twai_get_status_info(&ts) == ESP_OK && ts.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();

    static uint32_t lastPrint = 0;
    if (millis() - lastPrint > 5000) {
        lastPrint = millis();
        Serial.printf("kp->veh %lu (drop %lu) | veh->kp %lu (filtered %lu, drop %lu) | mcp ovr %lu | SA 0x%02X\n",
                      (unsigned long)st.kpToVeh, (unsigned long)st.dropKpToVeh, (unsigned long)st.vehToKp,
                      (unsigned long)st.vehFiltered, (unsigned long)st.dropVehToKp, (unsigned long)st.mcpErrors,
                      keypadSA);
    }
    if (qTail == qHead) delay(1);
}
