// Minimal J1939 helpers (29-bit identifiers)
#pragma once
#include <stdint.h>

namespace j1939 {

static inline uint32_t makeId(uint8_t prio, uint8_t pf, uint8_t ps, uint8_t sa, uint8_t dp = 0) {
    return ((uint32_t)(prio & 7) << 26) | ((uint32_t)(dp & 1) << 24) |
           ((uint32_t)pf << 16) | ((uint32_t)ps << 8) | sa;
}
static inline uint8_t  prio(uint32_t id) { return (id >> 26) & 7; }
static inline uint8_t  pf(uint32_t id)   { return (id >> 16) & 0xFF; }
static inline uint8_t  ps(uint32_t id)   { return (id >> 8) & 0xFF; }
static inline uint8_t  sa(uint32_t id)   { return id & 0xFF; }
static inline bool     isPdu1(uint32_t id) { return pf(id) < 240; }
// PGN with the destination address stripped for PDU1
static inline uint32_t pgn(uint32_t id) {
    uint32_t p = (id >> 8) & 0x3FFFF;
    if (isPdu1(id)) p &= 0x3FF00;
    return p;
}

constexpr uint8_t  PF_ACK        = 0xE8;   // PGN 59392
constexpr uint8_t  PF_REQUEST    = 0xEA;   // PGN 59904
constexpr uint8_t  PF_TP_DT      = 0xEB;   // PGN 60160
constexpr uint8_t  PF_TP_CM      = 0xEC;   // PGN 60416
constexpr uint8_t  PF_ADDR_CLAIM = 0xEE;   // PGN 60928
constexpr uint8_t  PF_PROP_A     = 0xEF;   // PGN 61184
constexpr uint8_t  ADDR_GLOBAL   = 0xFF;
constexpr uint8_t  ADDR_NULL     = 0xFE;

constexpr uint32_t PGN_ADDR_CLAIM = 0x00EE00;
constexpr uint32_t PGN_SOFT_ID    = 0x00FEDA;  // Software Identification
constexpr uint32_t PGN_ECU_ID     = 0x00FDC5;  // ECU Identification

constexpr uint16_t MFR_GRAYHILL   = 294;

// NAME fields from an Address Claimed payload (little-endian 64-bit)
static inline uint64_t name(const uint8_t* d) {
    uint64_t n = 0;
    for (int i = 7; i >= 0; --i) n = (n << 8) | d[i];
    return n;
}
static inline uint32_t nameIdentity(uint64_t n) { return n & 0x1FFFFF; }
static inline uint16_t nameMfr(uint64_t n)      { return (n >> 21) & 0x7FF; }
static inline uint8_t  nameFunction(uint64_t n) { return (n >> 40) & 0xFF; }

} // namespace j1939
