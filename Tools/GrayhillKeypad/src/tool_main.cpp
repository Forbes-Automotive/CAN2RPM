// Grayhill 3K keypad CAN configuration tool  (env: keypad_tool)
//
// Runs on the CAN2RPM board (ESP32 DevKit V1 + SN65HVD230 on GPIO16/17), driven from the USB
// serial console at 115200 baud. Type "help".
//
// What it does
//   scan      detect the keypad's bit rate (listen-only, no frames sent) and find its source address
//   info      read Software ID (PGN 65242) and ECU ID (PGN 64965)
//   probe     check whether the keypad firmware accepts the Grayhill Gen 2 configuration protocol
//             (parameter DEVICE_BAUD, ID 0x28). 3K Gen 1 J1939 keypads (e.g. 3K012-4RC3AG) do not
//             document this; probe only *reads*, so it is safe to try on any keypad.
//   baud N    write DEVICE_BAUD (N = 125/250/500/1000), reset the keypad, follow it to the new rate.
//             The value the keypad had before the first change is saved in this board's NVS.
//   revert    put the keypad back to the saved original bit rate (default 250k).
//   defaults  Grayhill "restore factory defaults" (Gen 2 protocol). Resets ALL parameters.
//
// Protocol references
//   3K Gen 1 J1939: Grayhill 3KUM1120-1 rev G (no bit rate command; 250k fixed per J1939/11)
//   Gen 2 J1939:    Grayhill 3KUM1980-1 / 3JUM1965-1, sec. 4 + Appendix B/D:
//     unlock   : Address Claim from SA 0xFD with Grayhill mfr code 294   18EEFFFD 00 00 C0 24 00 00 00 00
//     read     : PropA to keypad, DLC 1 = parameter ID                    18EF{SA}FD 28
//     write    : PropA to keypad, ID + value                              1CEF{SA}FD 28 vv
//     reset    :                                                          18EF{SA}FD FE 01 00 00 00 00 00 00
//     run mode :                                                          1CD9FFFD 00 0D 00 60 00 08 07 00
//     defaults :                                                          18EF{SA}FD FD
//     DEVICE_BAUD codes: 0=1000k 1=800k 2=500k 3=250k(default) 4=125k 5=100k 6=50k 7=20k 8=10k

#include <Arduino.h>
#include <Preferences.h>
#include "twai_bus.h"
#include "j1939.h"

using namespace j1939;

static constexpr uint8_t TOOL_SA     = 0xF9;  // service tool address (Gen 1 config commands require it)
static constexpr uint8_t TOOL_SA_CFG = 0xFD;  // Gen 2 configuration tool address
static constexpr uint8_t PARAM_BAUD  = 0x28;  // DEVICE_BAUD

static int16_t  kpSA   = -1;     // keypad source address (-1 = unknown)
static uint16_t kpRate = 0;      // keypad bit rate in kbps (0 = unknown)
static int      gen2   = -1;     // -1 unknown, 0 no response, 1 Gen 2 config protocol answered
static Preferences prefs;

// ----------------------------------------------------------------------------------------------
// helpers
// ----------------------------------------------------------------------------------------------
static int baudCode(uint16_t kbps) {
    switch (kbps) { case 1000: return 0; case 800: return 1; case 500: return 2; case 250: return 3;
                    case 125: return 4; case 100: return 5; case 50: return 6; case 20: return 7;
                    case 10: return 8; default: return -1; }
}
static uint16_t codeKbps(int code) {
    static const uint16_t t[] = {1000, 800, 500, 250, 125, 100, 50, 20, 10};
    return (code >= 0 && code <= 8) ? t[code] : 0;
}
static bool toolSupports(uint16_t kbps) { return kbps == 125 || kbps == 250 || kbps == 500 || kbps == 1000; }

static String readLine(uint32_t timeoutMs = 0xFFFFFFFF) {
    String s;
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        while (Serial.available()) {
            char c = Serial.read();
            if (c == '\r' || c == '\n') { if (s.length()) { Serial.println(); return s; } continue; }
            if (c == 8 || c == 127) { if (s.length()) { s.remove(s.length() - 1); Serial.print("\b \b"); } continue; }
            s += c; Serial.print(c);
        }
        delay(5);
    }
    return s;
}

static bool confirm(const char* what) {
    Serial.printf("\n%s\nType YES to continue: ", what);
    String a = readLine(60000);
    a.trim();
    if (a != "YES") { Serial.println("Cancelled."); return false; }
    return true;
}

static bool ensureBus() {
    if (kpRate == 0) { Serial.println("Keypad bit rate unknown - run 'scan' first (or 'rate 250|500')."); return false; }
    if (bus::rate() != kpRate || bus::listenOnly()) {
        if (!bus::begin(kpRate, false)) { Serial.println("TWAI start failed"); return false; }
    }
    return true;
}
static bool ensureKeypad() {
    if (!ensureBus()) return false;
    if (kpSA < 0) { Serial.println("Keypad address unknown - run 'scan' first (or 'sa <hex>')."); return false; }
    return true;
}

static void sendRequest(uint8_t da, uint32_t pgnReq) {
    uint8_t d[3] = { (uint8_t)pgnReq, (uint8_t)(pgnReq >> 8), (uint8_t)(pgnReq >> 16) };
    bus::send(makeId(6, PF_REQUEST, da, TOOL_SA), d, 3);
}

// Receive a PGN from 'from' that arrives either as a single frame or as a BAM transfer.
// Returns the number of bytes stored in buf (0 = nothing / NACK).
static size_t receivePgn(uint8_t from, uint32_t want, uint8_t* buf, size_t bufLen, uint32_t timeoutMs) {
    uint32_t t0 = millis();
    size_t total = 0, got = 0; uint8_t packets = 0, nextSeq = 1; bool inBam = false;
    twai_message_t m;
    while (millis() - t0 < timeoutMs) {
        if (!bus::recv(m, 20) || !m.extd || sa(m.identifier) != from) continue;
        uint8_t f = pf(m.identifier);
        if (pgn(m.identifier) == want) {                       // single frame response
            size_t n = min((size_t)m.data_length_code, bufLen);
            memcpy(buf, m.data, n); return n;
        }
        if (f == PF_ACK && m.data_length_code >= 8) {
            uint32_t ackPgn = m.data[5] | (m.data[6] << 8) | ((uint32_t)m.data[7] << 16);
            if (ackPgn == want && m.data[0] != 0) { Serial.printf("  keypad NACK (control %u) for PGN %lu\n", m.data[0], (unsigned long)want); return 0; }
        }
        if (f == PF_TP_CM && m.data_length_code >= 8 && m.data[0] == 0x20) {    // BAM announce
            uint32_t p = m.data[5] | (m.data[6] << 8) | ((uint32_t)m.data[7] << 16);
            if (p != want) continue;
            total = m.data[1] | (m.data[2] << 8); packets = m.data[3];
            got = 0; nextSeq = 1; inBam = true; t0 = millis();
            continue;
        }
        if (inBam && f == PF_TP_DT && m.data_length_code >= 1) {
            if (m.data[0] != nextSeq) { Serial.println("  BAM sequence error"); inBam = false; continue; }
            for (int i = 1; i < 8 && got < total; ++i) { if (got < bufLen) buf[got] = m.data[i]; ++got; }
            if (++nextSeq > packets || got >= total) return min(got, bufLen);
        }
    }
    return 0;
}

static void printAscii(const char* label, const uint8_t* b, size_t n) {
    Serial.printf("  %s (%u bytes): ", label, (unsigned)n);
    for (size_t i = 0; i < n; ++i) Serial.print(isprint(b[i]) ? (char)b[i] : '.');
    Serial.println();
}

// ----------------------------------------------------------------------------------------------
// Gen 2 configuration protocol
// ----------------------------------------------------------------------------------------------
static void gen2Unlock() {
    static const uint8_t claim[8] = { 0x00, 0x00, 0xC0, 0x24, 0x00, 0x00, 0x00, 0x00 };  // mfr 294
    bus::send(makeId(6, PF_ADDR_CLAIM, ADDR_GLOBAL, TOOL_SA_CFG), claim, 8);
    delay(50);
}

static bool gen2Read(uint8_t param, uint8_t* out, uint8_t& outLen) {
    for (int attempt = 0; attempt < 3; ++attempt) {
        bus::flushRx();
        uint8_t d[1] = { param };
        bus::send(makeId(6, PF_PROP_A, (uint8_t)kpSA, TOOL_SA_CFG), d, 1);
        uint32_t t0 = millis();
        twai_message_t m;
        while (millis() - t0 < 300) {
            if (!bus::recv(m, 20) || !m.extd) continue;
            if (sa(m.identifier) == kpSA && pf(m.identifier) == PF_PROP_A &&
                m.data_length_code >= 2 && m.data[0] == param) {
                outLen = m.data_length_code - 1;
                memcpy(out, m.data + 1, outLen);
                return true;
            }
        }
    }
    return false;
}

static bool gen2Write(uint8_t param, uint8_t value) {
    uint8_t d[2] = { param, value };
    return bus::send(makeId(7, PF_PROP_A, (uint8_t)kpSA, TOOL_SA_CFG), d, 2);
}

static void gen2ResetAndRun() {
    static const uint8_t rst[8] = { 0xFE, 0x01, 0, 0, 0, 0, 0, 0 };
    static const uint8_t run[8] = { 0x00, 0x0D, 0x00, 0x60, 0x00, 0x08, 0x07, 0x00 };
    bus::send(makeId(6, PF_PROP_A, (uint8_t)kpSA, TOOL_SA_CFG), rst, 8);
    delay(20);
    bus::send(makeId(7, 0xD9, ADDR_GLOBAL, TOOL_SA_CFG), run, 8);
    delay(20);
}

// ----------------------------------------------------------------------------------------------
// commands
// ----------------------------------------------------------------------------------------------
static void cmdScan() {
    static const uint16_t rates[] = { 250, 500, 125, 1000 };
    uint16_t best = 0; uint32_t bestCount = 0;
    int16_t seenSA = -1;
    Serial.println("Listening (listen-only, nothing is transmitted)...");
    for (uint16_t r : rates) {
        if (!bus::begin(r, true)) { Serial.printf("  %4u k: TWAI start failed\n", r); continue; }
        uint32_t count = 0, t0 = millis();
        twai_message_t m;
        while (millis() - t0 < 1500) {
            if (!bus::recv(m, 20)) continue;
            ++count;
            if (!m.extd) continue;
            // Grayhill key data (default PGN 0xFF02) or a Grayhill address claim
            if (pgn(m.identifier) == 0xFF02 && seenSA < 0) seenSA = sa(m.identifier);
            if (pf(m.identifier) == PF_ADDR_CLAIM && m.data_length_code == 8 &&
                nameMfr(name(m.data)) == MFR_GRAYHILL) seenSA = sa(m.identifier);
        }
        twai_status_info_t st = {};
        twai_get_status_info(&st);
        Serial.printf("  %4u k: %lu frames, %lu rx errors\n", r, (unsigned long)count, (unsigned long)st.rx_error_counter);
        if (count > bestCount) { bestCount = count; best = r; }
        if (count > 20) break;   // clear winner, stop early
    }
    if (!best) {
        Serial.println("No traffic at any rate. Check power, CAN_H/L wiring and 120R termination.");
        bus::end(); kpRate = 0; return;
    }
    kpRate = best;
    Serial.printf("Bus bit rate: %u kbps\n", kpRate);
    bus::begin(kpRate, false);

    // Ask everyone for their address claim and look for Grayhill (mfr 294)
    bus::flushRx();
    sendRequest(ADDR_GLOBAL, PGN_ADDR_CLAIM);
    uint32_t t0 = millis();
    twai_message_t m;
    while (millis() - t0 < 1000) {
        if (!bus::recv(m, 20) || !m.extd || pf(m.identifier) != PF_ADDR_CLAIM || m.data_length_code != 8) continue;
        uint64_t n = name(m.data);
        Serial.printf("  Address claim SA=0x%02X  mfr=%u%s  function=%u  identity=%lu\n",
                      sa(m.identifier), nameMfr(n), nameMfr(n) == MFR_GRAYHILL ? " (Grayhill)" : "",
                      nameFunction(n), (unsigned long)nameIdentity(n));
        if (nameMfr(n) == MFR_GRAYHILL && sa(m.identifier) != TOOL_SA_CFG) seenSA = sa(m.identifier);
    }
    if (seenSA >= 0) {
        kpSA = seenSA;
        Serial.printf("Keypad found at SA 0x%02X, %u kbps.\n", kpSA, kpRate);
    } else {
        Serial.println("No Grayhill keypad identified. Set it manually with 'sa <hex>' (factory default 80).");
    }
}

static void cmdInfo() {
    if (!ensureKeypad()) return;
    static uint8_t buf[260];
    bus::flushRx();
    sendRequest((uint8_t)kpSA, PGN_SOFT_ID);
    size_t n = receivePgn((uint8_t)kpSA, PGN_SOFT_ID, buf, sizeof(buf), 1500);
    if (n) {
        printAscii("Software ID", buf + 1, n - 1);
        // Gen 2 convention: 1 field = running the bootloader, 2 fields = bootloader*application
        Serial.printf("  Software ID fields: %u%s\n", buf[0],
                      buf[0] == 2 ? "  (bootloader + application reported -> a CAN bootloader is present)" :
                      buf[0] == 1 ? "  (one field: application only, or running in the bootloader)" : "");
    } else Serial.println("  Software ID: no response");
    bus::flushRx();
    sendRequest((uint8_t)kpSA, PGN_ECU_ID);
    n = receivePgn((uint8_t)kpSA, PGN_ECU_ID, buf, sizeof(buf), 1500);
    if (n) printAscii("ECU ID (part*serial*location*type)", buf, n); else Serial.println("  ECU ID: no response");
}

static int readBaudCode() {
    gen2Unlock();
    uint8_t v[8]; uint8_t len = 0;
    if (!gen2Read(PARAM_BAUD, v, len) || len < 1) return -1;
    return v[0];
}

static void printGen1Advice() {
    Serial.println(
        "  No answer to the Gen 2 configuration protocol.\n"
        "  This is expected for 3K Gen 1 J1939 keypads (3Kxxx-xRC3xx without '-G2-'): Grayhill\n"
        "  document their bit rate as fixed at 250 kbps (3KUM1120-1, sec. 4.4), with no field command.\n"
        "  Options: (1) run the 'keypad_bridge' firmware (needs an MCP2515 CAN module) to gateway\n"
        "  250k<->500k, (2) ask Grayhill to factory-configure 500k, (3) use a 3K Gen 2 J1939 (-G2-)\n"
        "  or 3K CANopen (...RN3AG) keypad, both of which can be set to 500k in the field.");
}

static void cmdProbe() {
    if (!ensureKeypad()) return;
    Serial.printf("Probing SA 0x%02X at %u kbps (read-only)...\n", kpSA, kpRate);
    int code = readBaudCode();
    if (code < 0) { gen2 = 0; printGen1Advice(); return; }
    gen2 = 1;
    Serial.printf("  Gen 2 configuration protocol supported. DEVICE_BAUD = %d (%u kbps)\n", code, codeKbps(code));
}

static void saveBackupIfNone(int origCode) {
    prefs.begin("ghkp", false);
    if (!prefs.getBool("valid", false)) {
        prefs.putBool("valid", true);
        prefs.putUChar("sa", (uint8_t)kpSA);
        prefs.putUChar("code", (uint8_t)origCode);
        Serial.printf("  Backup saved: SA 0x%02X, DEVICE_BAUD %d (%u kbps)\n", kpSA, origCode, codeKbps(origCode));
    } else {
        Serial.printf("  Existing backup kept: DEVICE_BAUD %u (%u kbps)\n", prefs.getUChar("code"), codeKbps(prefs.getUChar("code")));
    }
    prefs.end();
}

// Wait for any traffic from the keypad at the current tool rate.
static bool waitForKeypad(uint32_t ms) {
    uint32_t t0 = millis(), lastReq = t0;
    twai_message_t m;
    while (millis() - t0 < ms) {
        if (bus::recv(m, 20) && m.extd && sa(m.identifier) == kpSA) return true;
        if (millis() - lastReq >= 1000) { lastReq = millis(); sendRequest((uint8_t)kpSA, PGN_ADDR_CLAIM); }
    }
    return false;
}

static bool setBaud(uint16_t target, bool isRevert) {
    if (!ensureKeypad()) return false;
    int newCode = baudCode(target);
    if (newCode < 0 || !toolSupports(target)) { Serial.println("Supported targets: 125, 250, 500, 1000"); return false; }

    int cur = readBaudCode();
    if (cur < 0) { gen2 = 0; printGen1Advice(); return false; }
    gen2 = 1;
    Serial.printf("  Current DEVICE_BAUD = %d (%u kbps), target %d (%u kbps)\n", cur, codeKbps(cur), newCode, target);
    if (cur == newCode) { Serial.println("  Already set - nothing to do."); return true; }
    if (!isRevert) saveBackupIfNone(cur);

    char msg[200];
    snprintf(msg, sizeof(msg),
             "About to write DEVICE_BAUD=%d to keypad SA 0x%02X and reset it.\n"
             "After this the keypad will ONLY talk at %u kbps (undo with 'revert' or 'defaults').",
             newCode, kpSA, target);
    if (!confirm(msg)) return false;

    gen2Unlock();
    if (!gen2Write(PARAM_BAUD, (uint8_t)newCode)) { Serial.println("  Transmit failed."); return false; }
    delay(100);
    uint8_t v[8]; uint8_t len = 0;
    if (gen2Read(PARAM_BAUD, v, len) && len >= 1) {
        Serial.printf("  Read back DEVICE_BAUD = %u\n", v[0]);
        if (v[0] != newCode) {
            Serial.println("  Read-back does not match - NOT resetting. The keypad is still at its old rate.");
            return false;
        }
    } else {
        Serial.println("  No read-back (keypad may only apply the value after reset). Continuing.");
    }

    Serial.println("  Resetting keypad...");
    gen2ResetAndRun();
    delay(50);
    bus::begin(target, false);
    kpRate = target;
    if (waitForKeypad(5000)) {
        Serial.printf("  Keypad is up at %u kbps. Done.\n", target);
        return true;
    }
    Serial.println("  Keypad not heard yet at the new rate. Power-cycle the keypad, then run 'scan'.\n"
                   "  (Gen 2 docs: a stored value always takes effect at the next power cycle.)");
    return true;
}

static void cmdRevert() {
    prefs.begin("ghkp", true);
    bool valid = prefs.getBool("valid", false);
    uint8_t code = prefs.getUChar("code", 3);
    uint8_t sa0  = prefs.getUChar("sa", 0x80);
    prefs.end();
    uint16_t target = valid ? codeKbps(code) : 250;
    if (!valid) Serial.println("  No backup stored - reverting to the Grayhill default, 250 kbps.");
    if (!toolSupports(target)) { Serial.printf("  Saved rate %u kbps is not supported by this tool.\n", target); return; }
    if (kpRate == 0 || kpSA < 0) cmdScan();
    if (kpSA < 0) { kpSA = sa0; Serial.printf("  Using saved SA 0x%02X\n", kpSA); }
    if (setBaud(target, true)) {
        prefs.begin("ghkp", false); prefs.clear(); prefs.end();
        Serial.println("  Backup cleared (keypad is back at its original rate).");
    }
}

static void cmdDefaults() {
    if (!ensureKeypad()) return;
    if (readBaudCode() < 0) { printGen1Advice(); return; }
    if (!confirm("Restore Grayhill FACTORY DEFAULTS? This resets ALL keypad parameters\n"
                 "(bit rate 250k, source address, PGNs, timeouts, LED settings...).")) return;
    gen2Unlock();
    uint8_t d[1] = { 0xFD };
    bus::send(makeId(6, PF_PROP_A, (uint8_t)kpSA, TOOL_SA_CFG), d, 1);
    delay(200);
    gen2ResetAndRun();
    Serial.println("  Defaults restored. Power-cycle the keypad, then run 'scan' (expect 250 kbps).");
    kpRate = 0;
}

// ----------------------------------------------------------------------------------------------
// J1939-73 memory access (DM14 request / DM15 response / DM16 data) - READ ONLY
//   DM14 B1     : bytes requested, low 8 bits
//        B2     : b8-6 length high bits, b5 pointer type (0 = direct), b4-2 command, b1 = 1
//                 commands: 0 erase 1 read 2 write 3 status 4 op-complete 5 op-failed 6 boot 7 EDCP
//        B3-5   : address (LSB first)   B6: pointer extension (address bits 24-31)
//        B7-8   : key / user level (FFFFh = none)
//   DM15 B2 b4-2: status 0 proceed 1 busy 4 op-completed 5 op-failed;  B3-5 EDC param; B7-8 seed
//   DM16 B1     : byte count, then data (<= 7 bytes in a single frame)
// Only command 1 (read) and 4 (operation completed) are ever sent by this tool.
// ----------------------------------------------------------------------------------------------
static constexpr uint8_t PF_DM14 = 0xD9, PF_DM15 = 0xD8, PF_DM16 = 0xD7;

static void dm14Send(uint8_t src, uint8_t cmd, uint32_t addr, uint16_t len, uint16_t key = 0xFFFF) {
    uint8_t d[8] = {
        (uint8_t)len,
        (uint8_t)(((len >> 8) & 7) << 5 | (cmd & 7) << 1 | 1),
        (uint8_t)addr, (uint8_t)(addr >> 8), (uint8_t)(addr >> 16), (uint8_t)(addr >> 24),
        (uint8_t)key, (uint8_t)(key >> 8) };
    bus::send(makeId(6, PF_DM14, (uint8_t)kpSA, src), d, 8);
}

enum { MEM_OK = 0, MEM_NORESP = -1, MEM_REFUSED = -2, MEM_SECURITY = -3 };
static uint16_t lastSeed = 0xFFFF; static int lastStatus = -1; static uint32_t lastEdc = 0;

// Read up to 7 bytes. Returns byte count (>0) or a MEM_* code.
static int dm14Read(uint8_t src, uint32_t addr, uint8_t n, uint8_t* out) {
    bus::flushRx();
    dm14Send(src, 1, addr, n);
    uint32_t t0 = millis();
    bool proceed = false;
    twai_message_t m;
    while (millis() - t0 < (proceed ? 500u : 250u)) {
        if (!bus::recv(m, 10) || !m.extd || sa(m.identifier) != kpSA || ps(m.identifier) != src) continue;
        uint8_t f = pf(m.identifier);
        if (f == PF_DM15 && m.data_length_code >= 8) {
            lastStatus = (m.data[1] >> 1) & 7;
            lastEdc  = m.data[2] | (m.data[3] << 8) | ((uint32_t)m.data[4] << 16);
            lastSeed = m.data[6] | (m.data[7] << 8);
            if (lastStatus == 0) {
                if (lastSeed != 0xFFFF) return MEM_SECURITY;   // device wants a key for this seed
                proceed = true; t0 = millis(); continue;
            }
            if (lastStatus == 1) { delay(20); dm14Send(src, 1, addr, n); t0 = millis(); continue; }  // busy
            if (lastStatus == 4 && proceed) continue;
            return MEM_REFUSED;
        }
        if (f == PF_DM16 && m.data_length_code >= 2) {
            uint8_t cnt = min<uint8_t>(m.data[0], m.data_length_code - 1);
            cnt = min(cnt, n);
            memcpy(out, m.data + 1, cnt);
            dm14Send(src, 4, addr, n);                        // operation completed
            return cnt;
        }
    }
    return MEM_NORESP;
}

static const char* memResult(int r) {
    switch (r) { case MEM_NORESP: return "no response"; case MEM_REFUSED: return "refused";
                 case MEM_SECURITY: return "security (seed/key) required"; default: return "ok"; }
}

static uint8_t memSrc = TOOL_SA;   // source address that the keypad answered DM14 from

static void cmdMemProbe() {
    if (!ensureKeypad()) return;
    Serial.println("DM14 read probe (read-only, 4 bytes at a few addresses)...");
    static const uint32_t addrs[] = { 0x000000, 0x000100, 0x001000, 0x008000, 0xF00000, 0x08000000 };
    for (int pass = 0; pass < 2; ++pass) {
        uint8_t src = pass ? TOOL_SA_CFG : TOOL_SA;
        if (pass) gen2Unlock();
        Serial.printf(" from SA 0x%02X%s:\n", src, pass ? " (after Grayhill tool address claim)" : "");
        bool any = false;
        for (uint32_t a : addrs) {
            uint8_t b[8];
            int r = dm14Read(src, a, 4, b);
            Serial.printf("  0x%08lX: %s", (unsigned long)a, memResult(r));
            if (r > 0) { for (int i = 0; i < r; ++i) Serial.printf(" %02X", b[i]); any = true; memSrc = src; }
            if (r == MEM_SECURITY) Serial.printf(" seed=0x%04X", lastSeed);
            if (r == MEM_REFUSED)  Serial.printf(" status=%d edc=0x%06lX", lastStatus, (unsigned long)lastEdc);
            Serial.println();
            if (r == MEM_NORESP && a == addrs[0]) break;      // silent device - don't spam
        }
        if (any) { Serial.println(" -> Memory reads work. Use 'dump <start hex> <length hex>'."); return; }
    }
    Serial.println(" -> No usable DM14 access over CAN. Firmware has to be read through the MCU's debug\n"
                   "    port instead (see Tools/GrayhillKeypad/FIRMWARE.md).");
}

// Dump memory as Intel HEX on the serial port (capture it with: pio device monitor | tee dump.log)
static void cmdDump(const String& arg) {
    if (!ensureKeypad()) return;
    int sp = arg.indexOf(' ');
    if (sp < 0) { Serial.println("dump <start hex> <length hex>   e.g. dump 0 10000"); return; }
    uint32_t start = strtoul(arg.substring(0, sp).c_str(), nullptr, 16);
    uint32_t len   = strtoul(arg.substring(sp + 1).c_str(), nullptr, 16);
    if (memSrc == TOOL_SA_CFG) gen2Unlock();
    Serial.printf("; dump 0x%08lX..0x%08lX from SA 0x%02X - Intel HEX follows\n",
                  (unsigned long)start, (unsigned long)(start + len - 1), kpSA);
    uint32_t crc = 0xFFFFFFFF, failures = 0, upper = 0xFFFFFFFF;
    uint8_t line[16]; uint8_t ln = 0; uint32_t lineAddr = start;
    auto flush = [&]() {
        if (!ln) return;
        if ((lineAddr >> 16) != upper) {
            upper = lineAddr >> 16;
            uint8_t s = 2 + 0 + 0 + 4 + (upper >> 8) + (upper & 0xFF);
            Serial.printf(":02000004%04lX%02X\n", (unsigned long)upper, (uint8_t)(0x100 - s));
        }
        uint8_t s = ln + ((lineAddr >> 8) & 0xFF) + (lineAddr & 0xFF);
        Serial.printf(":%02X%04lX00", ln, (unsigned long)(lineAddr & 0xFFFF));
        for (int i = 0; i < ln; ++i) { Serial.printf("%02X", line[i]); s += line[i]; }
        Serial.printf("%02X\n", (uint8_t)(0x100 - s));
        lineAddr += ln; ln = 0;
    };
    for (uint32_t a = start; a < start + len; ) {
        uint8_t n = (uint8_t)min<uint32_t>(7, start + len - a);
        uint8_t b[8]; int r = -1;
        for (int t = 0; t < 4 && r <= 0; ++t) r = dm14Read(memSrc, a, n, b);
        if (r <= 0) {
            flush();
            Serial.printf("; read failed at 0x%08lX (%s) - skipping %u bytes\n", (unsigned long)a, memResult(r), n);
            if (++failures > 32) { Serial.println("; too many failures, stopping"); break; }
            a += n; lineAddr = a; continue;
        }
        for (int i = 0; i < r; ++i) {
            if (ln == 16 || (ln && (lineAddr + ln) != a + i)) flush();
            if (!ln) lineAddr = a + i;
            line[ln++] = b[i];
            crc ^= b[i]; for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320 & -(crc & 1));
        }
        a += r;
        if (Serial.available()) { Serial.println("; aborted by user"); break; }
    }
    flush();
    Serial.println(":00000001FF");
    Serial.printf("; CRC32 0x%08lX, %lu read failures\n", (unsigned long)~crc, (unsigned long)failures);
}

static void cmdMonitor() {
    if (!ensureBus()) return;
    Serial.println("Monitoring - press Enter to stop.");
    twai_message_t m;
    while (!Serial.available()) if (bus::recv(m, 20)) bus::printFrame("RX", m);
    while (Serial.available()) Serial.read();
}

static void cmdStatus() {
    Serial.printf("Keypad SA: %s", kpSA < 0 ? "unknown" : "");
    if (kpSA >= 0) Serial.printf("0x%02X", kpSA);
    Serial.printf("   rate: %u kbps   Gen2 protocol: %s\n", kpRate, gen2 < 0 ? "not probed" : gen2 ? "yes" : "no");
    prefs.begin("ghkp", true);
    if (prefs.getBool("valid", false))
        Serial.printf("Backup: SA 0x%02X, original DEVICE_BAUD %u (%u kbps)\n",
                      prefs.getUChar("sa"), prefs.getUChar("code"), codeKbps(prefs.getUChar("code")));
    else Serial.println("Backup: none");
    prefs.end();
}

static void cmdHelp() {
    Serial.println(
        "\nGrayhill 3K keypad CAN tool  (bench use: keypad + this board only, 120R termination)\n"
        "  scan            detect bit rate (listen-only) and keypad address\n"
        "  info            read Software ID / ECU ID\n"
        "  probe           read-only check for the Gen 2 config protocol (DEVICE_BAUD)\n"
        "  baud <kbps>     set keypad bit rate: 125 | 250 | 500 | 1000  (saves backup first)\n"
        "  revert          restore the saved original bit rate (default 250)\n"
        "  defaults        Grayhill restore-factory-defaults (Gen 2 protocol)\n"
        "  memprobe        read-only J1939-73 DM14 test: can flash be read over CAN?\n"
        "  dump <a> <len>  read memory over DM14 as Intel HEX (hex args), e.g. dump 0 10000\n"
        "  monitor         dump CAN frames\n"
        "  rate <kbps>     set tool bit rate manually     sa <hex>   set keypad address manually\n"
        "  status          show state and backup          forget     delete the stored backup\n");
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== CAN2RPM board - Grayhill keypad tool ===");
    cmdHelp();
    cmdStatus();
    Serial.print("> ");
}

void loop() {
    String line = readLine();
    line.trim();
    String cmd = line, arg;
    int sp = line.indexOf(' ');
    if (sp > 0) { cmd = line.substring(0, sp); arg = line.substring(sp + 1); arg.trim(); }
    cmd.toLowerCase();

    if      (cmd == "help" || cmd == "?") cmdHelp();
    else if (cmd == "scan")     cmdScan();
    else if (cmd == "info")     cmdInfo();
    else if (cmd == "probe")    cmdProbe();
    else if (cmd == "baud")     setBaud((uint16_t)arg.toInt(), false);
    else if (cmd == "revert")   cmdRevert();
    else if (cmd == "defaults") cmdDefaults();
    else if (cmd == "monitor")  cmdMonitor();
    else if (cmd == "memprobe") cmdMemProbe();
    else if (cmd == "dump")     cmdDump(arg);
    else if (cmd == "status")   cmdStatus();
    else if (cmd == "rate") {
        uint16_t r = arg.toInt();
        if (toolSupports(r) && bus::begin(r, false)) { kpRate = r; Serial.printf("Tool at %u kbps\n", r); }
        else Serial.println("rate: 125 | 250 | 500 | 1000");
    }
    else if (cmd == "sa") { kpSA = strtol(arg.c_str(), nullptr, 16) & 0xFF; Serial.printf("Keypad SA = 0x%02X\n", kpSA); }
    else if (cmd == "forget") {
        if (confirm("Delete the stored original-bit-rate backup?")) { prefs.begin("ghkp", false); prefs.clear(); prefs.end(); }
    }
    else if (cmd.length()) Serial.println("Unknown command - type 'help'.");
    Serial.print("> ");
}
