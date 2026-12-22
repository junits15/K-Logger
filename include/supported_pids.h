#pragma once

#include <Arduino.h>

#include "dtc.h"
#include "pids.h"

// Asks the ECU which mode 0x01 PIDs it supports. PIDs 0x00, 0x20, 0x40... each return a 32-bit
// mask covering the next 32 PIDs, first PID in the top bit. The last bit says whether the next
// mask exists.

constexpr uint8_t PID_RANGES = 8;
constexpr uint8_t PID_SCAN_ATTEMPTS = 3;

struct SupportedPids {
  uint32_t mask[PID_RANGES]; // mask[0] covers PIDs 0x01-0x20, mask[1] 0x21-0x40, ...
  uint8_t rangesRead;        // 0 if the ECU never answered
  bool complete;             // false if a mask the ECU says it has could not be read
};

constexpr bool pidInMask(uint32_t mask, uint8_t bitIndex) {
  return (mask >> (31 - bitIndex)) & 1;
}

constexpr bool isPidSupported(const SupportedPids &p, uint8_t pid) {
  return pid != 0 && pidInMask(p.mask[(pid - 1) / 32], (pid - 1) % 32);
}

// Checked against a mask posted for a 2002 MINI: MAP and load are supported, MAF is not.
static_assert(isPidSupported({{0xBE3EB811}, 1, true}, 0x01), "PID mask decoding");
static_assert(!isPidSupported({{0xBE3EB811}, 1, true}, 0x02), "PID mask decoding");
static_assert(isPidSupported({{0xBE3EB811}, 1, true}, 0x03), "PID mask decoding");
static_assert(isPidSupported({{0xBE3EB811}, 1, true}, 0x04), "PID mask decoding");
static_assert(isPidSupported({{0xBE3EB811}, 1, true}, 0x0B), "PID mask decoding");
static_assert(!isPidSupported({{0xBE3EB811}, 1, true}, 0x10), "PID mask decoding");
static_assert(isPidSupported({{0xBE3EB811}, 1, true}, 0x20), "PID mask decoding");
static_assert(!isPidSupported({{0xBE3EB811}, 1, true}, 0x21), "PID mask decoding");
static_assert(isPidSupported({{0, 0x80000000}, 2, true}, 0x21), "PID mask decoding");

// Reads one mask. If several ECUs answer, their masks are combined.
inline bool readPidMask(Stream &port, uint8_t interbyteMs, uint8_t basePid, uint32_t &mask) {
  const uint8_t payload[] = {OBD_MODE_CURRENT, basePid};
  constexpr int LEN = 10; // 48 6B <ECU> 41 <PID> <4 mask bytes> <checksum>
  uint8_t rx[4 * LEN];
  int n = klineRequest(port, payload, sizeof(payload), interbyteMs, KLINE_REPLY_TIMEOUT_MS, rx,
                       sizeof(rx));
  if (n <= 0 || n % LEN != 0) {
    return false;
  }
  uint32_t result = 0;
  for (int pos = 0; pos < n; pos += LEN) {
    const uint8_t *m = rx + pos;
    if (!isReply(m, LEN, OBD_MODE_CURRENT) || m[4] != basePid) {
      return false;
    }
    result |= (uint32_t)m[5] << 24 | (uint32_t)m[6] << 16 | (uint32_t)m[7] << 8 | m[8];
  }
  mask = result;
  return true;
}

inline SupportedPids readSupportedPids(Stream &port, uint8_t interbyteMs) {
  SupportedPids p = {};
  for (uint8_t range = 0; range < PID_RANGES; range++) {
    bool ok = false;
    for (uint8_t i = 0; i < PID_SCAN_ATTEMPTS && !ok; i++) {
      ok = readPidMask(port, interbyteMs, range * 32, p.mask[range]);
    }
    if (!ok) {
      return p;
    }
    p.rangesRead++;
    if (!pidInMask(p.mask[range], 31)) {
      break;
    }
  }
  p.complete = true;
  return p;
}

// Name for the report: the KCONFIG.TXT name if the logger can log it.
inline const char *supportedPidName(uint8_t pid) {
  for (uint8_t i = 0; i < PID_CATALOG_SIZE; i++) {
    if (!isAnalogPid(&PID_CATALOG[i]) && PID_CATALOG[i].pid == pid) {
      return PID_CATALOG[i].name;
    }
  }
  switch (pid) {
  case 0x01: return "(monitor status)";
  case 0x13: return "(O2 sensor locations)";
  case 0x14: return "(O2 sensor 1 volts)";
  case 0x15: return "(O2 sensor 2 volts)";
  case 0x1C: return "(OBD standard)";
  case 0x21: return "(distance with check-engine light on)";
  case 0x43: return "(absolute load)";
  case 0x44: return "(commanded lambda)";
  default: return "(not in this logger)";
  }
}

// Prints the report to the serial monitor or a file.
inline void printSupportedPids(Print &out, const SupportedPids &p,
                               const PidCatalogEntry *const *logged, uint8_t loggedCount) {
  out.println("Standard mode 01 PIDs the ECU says it supports.");
  out.println("Names in (brackets) cannot be used in KCONFIG.TXT.");
  for (uint8_t r = 0; r < p.rangesRead; r++) {
    out.printf("Mask 0x%02X: %08lX\n", r * 32, (unsigned long)p.mask[r]);
  }
  for (uint16_t pid = 1; pid <= 0xFF; pid++) {
    if (pid % 32 != 0 && isPidSupported(p, pid)) { // multiples of 0x20 are just more masks
      out.printf("0x%02X %s\n", pid, supportedPidName(pid));
    }
  }
  if (!p.complete) {
    out.printf("INCOMPLETE: no good answer for PIDs above 0x%02X\n", p.rangesRead * 32);
  }
  for (uint8_t i = 0; i < loggedCount; i++) {
    const PidCatalogEntry *e = logged[i];
    bool known = p.complete || e->pid <= p.rangesRead * 32;
    if (!isAnalogPid(e) && known && !isPidSupported(p, e->pid)) {
      out.printf("WARNING: %s is in the log list but not supported; remove it for a faster rate\n",
                 e->name);
    }
  }
}
