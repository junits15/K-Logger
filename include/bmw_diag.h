#pragma once

#include <Arduino.h>
#include <string.h>

// Raw requests in BMW's own diagnostic protocol (KWP2000*), for reading the engine ECU's data.
// Uses identification and "read" services, plus a diagnostic session with temporary lists of values to
// send together. The ECU keeps none of it after the session. Nothing here writes, clears or programs.
//
// 9600 baud, even parity, no wake-up needed. Message format, with an XOR checksum:
//   B8 <to> <from> <data length> <data...> <checksum>
//
// The format and addresses are what BMW's ISTA uses on a 2006 R53. The block list comes
// from the EDIABAS file for this ECU family (EMS2K); see NOTES_bmw_kline.md.

constexpr uint32_t BMW_BAUD = 9600;
constexpr uint8_t BMW_ECU_ENGINE = 0x13; // 0x12, usual on other BMWs, gets no answer
constexpr uint8_t BMW_TESTER = 0xF7;     // nor does 0xF1, the usual tester address
constexpr uint8_t BMW_KWP_FORMAT = 0xB8;

constexpr uint8_t KWP_READ_IDENT = 0x1A;    // with 0x80: ECU identification
constexpr uint8_t KWP_READ_BLOCK = 0x21;    // readDataByLocalIdentifier
constexpr uint8_t KWP_READ_MEMORY = 0x23;   // with a 3-byte address and a length
constexpr uint8_t KWP_OPEN_SESSION = 0x10;
constexpr uint8_t KWP_CLOSE_SESSION = 0x20;
constexpr uint8_t KWP_DEFINE_LIST = 0x2C;   // which values a block of our own holds
constexpr uint8_t KWP_NEGATIVE = 0x7F;
constexpr uint8_t KWP_PENDING = 0x78;       // "still working on it, wait for another reply"

constexpr uint32_t BMW_REPLY_TIMEOUT_MS = 1000; // to the first byte
constexpr uint32_t BMW_BYTE_GAP_MS = 50;       // longest silence inside a reply
constexpr uint32_t BMW_REQUEST_GAP_MS = 60;    // quiet time before the next request
constexpr uint8_t BMW_IDENT_ATTEMPTS = 3;
constexpr uint8_t BMW_MAX_PENDING = 10;
constexpr size_t BMW_MSG_MAX = 260; // 4 header bytes + 255 data + checksum

struct BmwBlock {
  uint8_t id;
  const char *name;
};

// Data blocks the EDIABAS file describes, in the order they are read. The most wanted come
// first. Gearbox-only blocks are left out.
constexpr BmwBlock BMW_BLOCKS[] = {
    {0x14, "knock and ignition"},
    {0x16, "air mass flow, throttle and boost targets"},
    {0x19, "injection time"},
    {0x18, "RPM, speed, load, battery"},
    {0x13, "sensors, scaled"},
    {0x12, "sensors, raw volts"},
    {0x17, "fuel trims"},
    {0x21, "manufacturing test (misfire, roughness)"},
    {0x27, "base engine"},
    {0x28, "OBD2"},
    {0x10, "engine switches 1"},
    {0x11, "engine switches 2"},
    {0x15, "O2 sensor heaters"},
    {0x05, "CAN: engine 1"},
    {0x06, "CAN: engine 2"},
    {0x07, "CAN: fuel consumption"},
    {0x08, "CAN: engine 5"},
    {0x09, "CAN: wheel torque"},
    {0x01, "CAN: stability control 1"},
    {0x02, "CAN: wheel speeds"},
    {0x03, "CAN: stability control status"},
    {0x04, "CAN: stability control 4"},
    {0x0D, "CAN: instruments 2"},
    {0x0E, "CAN: instruments 3"},
    {0x0F, "CAN: A/C evaporator"},
    {0x20, "immobiliser status"},
    {0x22, "cruise control"},
    {0x24, "readiness"},
};
constexpr uint8_t BMW_BLOCK_COUNT = sizeof(BMW_BLOCKS) / sizeof(BMW_BLOCKS[0]);

// Data blocks of our own (0xF0 and up), which exist only during a session. See bmw_groups.h.
constexpr uint8_t BMW_OWN_BLOCK = 0xF0;
constexpr uint8_t BMW_STANDARD_SESSION = 0x81;
constexpr uint8_t BMW_DEVELOPMENT_SESSION = 0x86;
enum BmwListAction : uint8_t { LIST_FROM_BLOCK = 1, LIST_FROM_MEMORY = 3, LIST_CLEAR = 4 };

// List test: ways to get several values into one list. A 2006 R53 took one value and refused a second
// in a request of its own (code 0x50). Each list holds MAP (0xC9B8, block 13 byte 2) and the throttle
// set point (0xCB8E, block 16 byte 6), which are not 0 with the engine off.
// The numbers after the kind (1 or 3) are the position in the list and the length in bytes.
struct BmwListTry {
  const char *name;
  bool clear; // the list before this request
  uint8_t len;
  uint8_t request[14];
};
constexpr BmwListTry BMW_LIST_TRIES[] = {
    {"two addresses, position by count", true, 14,
     {0x2C, 0xF0, 3, 1, 2, 0, 0xC9, 0xB8, 3, 2, 2, 0, 0xCB, 0x8E}},
    {"two addresses, position by byte", true, 14,
     {0x2C, 0xF0, 3, 1, 2, 0, 0xC9, 0xB8, 3, 3, 2, 0, 0xCB, 0x8E}},
    {"two addresses, by count from 0", true, 14,
     {0x2C, 0xF0, 3, 0, 2, 0, 0xC9, 0xB8, 3, 1, 2, 0, 0xCB, 0x8E}},
    {"two addresses, by byte from 0", true, 14,
     {0x2C, 0xF0, 3, 0, 2, 0, 0xC9, 0xB8, 3, 2, 2, 0, 0xCB, 0x8E}},
    {"two addresses, both position 1", true, 14,
     {0x2C, 0xF0, 3, 1, 2, 0, 0xC9, 0xB8, 3, 1, 2, 0, 0xCB, 0x8E}},
    {"two addresses, kind given once, by count", true, 13,
     {0x2C, 0xF0, 3, 1, 2, 0, 0xC9, 0xB8, 2, 2, 0, 0xCB, 0x8E}},
    {"two addresses, kind given once, by byte", true, 13,
     {0x2C, 0xF0, 3, 1, 2, 0, 0xC9, 0xB8, 3, 2, 0, 0xCB, 0x8E}},
    {"two from blocks, position by count", true, 12,
     {0x2C, 0xF0, 1, 1, 2, 0x13, 2, 1, 2, 2, 0x16, 6}},
    {"two from blocks, position by byte", true, 12,
     {0x2C, 0xF0, 1, 1, 2, 0x13, 2, 1, 3, 2, 0x16, 6}},
    {"address and block, position by count", true, 13,
     {0x2C, 0xF0, 3, 1, 2, 0, 0xC9, 0xB8, 1, 2, 2, 0x16, 6}},
    {"address and block, position by byte", true, 13,
     {0x2C, 0xF0, 3, 1, 2, 0, 0xC9, 0xB8, 1, 3, 2, 0x16, 6}},
    {"first of two requests", true, 8, {0x2C, 0xF0, 3, 1, 2, 0, 0xC9, 0xB8}},
    {"second at position 0", false, 8, {0x2C, 0xF0, 3, 0, 2, 0, 0xCB, 0x8E}},
    {"second at position 1", false, 8, {0x2C, 0xF0, 3, 1, 2, 0, 0xCB, 0x8E}},
    {"second at position 2", false, 8, {0x2C, 0xF0, 3, 2, 2, 0, 0xCB, 0x8E}},
    {"second at position 3", false, 8, {0x2C, 0xF0, 3, 3, 2, 0, 0xCB, 0x8E}},
    {"second from a block, position 2", false, 7, {0x2C, 0xF0, 1, 2, 2, 0x16, 6}},
    {"second from a block, position 3", false, 7, {0x2C, 0xF0, 1, 3, 2, 0x16, 6}},
    {"another list beside it", false, 8, {0x2C, 0xF1, 3, 1, 2, 0, 0xCB, 0x8E}},
};
constexpr uint8_t BMW_LIST_TRY_COUNT = sizeof(BMW_LIST_TRIES) / sizeof(BMW_LIST_TRIES[0]);

// A list from a block returns the memory behind its values. Comparing that with memory shows where
// the values are that have no known address yet: block, first byte, length.
constexpr uint8_t BMW_ADDRESS_HINTS[][3] = {
    {0x14, 2, 12}, {0x14, 2, 40}, // knock correction
    {0x18, 1, 10}, {0x18, 1, 40}, // speed
    {0x13, 10, 12}, {0x13, 10, 40}, // throttle angle
    {0x17, 0, 12}, {0x17, 0, 40}, // short term trim
    {0x11, 2, 5}, {0x11, 2, 40}, // closed loop flag
};
constexpr uint8_t BMW_HINT_COUNT = sizeof(BMW_ADDRESS_HINTS) / sizeof(BMW_ADDRESS_HINTS[0]);
constexpr uint16_t BMW_HINT_MEMORY = 0xC400; // where most known values are
constexpr uint8_t BMW_HINT_MEMORY_READS = 20; // of 128 bytes each

constexpr uint8_t BMW_GROUP_TEST_PASSES = 20;

// Memory test: checks where in RAM the ECU keeps the values that the data blocks report. Each round
// reads a block and then the places that seem to hold the same values, close together in time.
// The addresses come from comparing RAM with the blocks on a 2006 R53; see NOTES_bmw_kline.md.
struct BmwMemoryRead {
  uint8_t block; // data block to read, or 0 to read memory
  uint16_t address;
  uint8_t size;
};
constexpr BmwMemoryRead BMW_MEMORY_ROUND[] = {
    {0x18, 0, 0},     // RPM and load
    {0, 0xC950, 2},   // RPM
    {0, 0xCA70, 4},   // RPM
    {0, 0xC850, 24},  // RPM and air mass
    {0x16, 0, 0},     // air mass
    {0, 0xC736, 10},  // air mass
    {0, 0xC9A6, 20},  // air mass and MAP
    {0x13, 0, 0},     // MAP
    {0x19, 0, 0},     // injection time
    {0, 0xCBAC, 70},  // injection time
    {0, 0xC8DC, 40},  // injection time, knock energy by cylinder
    {0x14, 0, 0},     // knock and ignition
    {0, 0xC40E, 14},  // ignition angle, load
    {0, 0xC460, 8},   // knock noise by cylinder
};
constexpr uint8_t BMW_MEMORY_ROUNDS = 35; // about a second each

// Read as well while the ECU is pulling timing, to find the correction of each cylinder.
constexpr BmwMemoryRead BMW_KNOCK_MEMORY[] = {{0, 0xC400, 128}, {0, 0xC480, 128}};

inline uint8_t bmwChecksum(const uint8_t *b, size_t n) {
  uint8_t x = 0;
  while (n--) {
    x ^= *b++;
  }
  return x;
}

// Builds a complete request in msg (at least payloadLen + 5 bytes). Returns its length.
inline size_t bmwBuildRequest(const uint8_t *payload, uint8_t payloadLen, uint8_t *msg) {
  msg[0] = BMW_KWP_FORMAT;
  msg[1] = BMW_ECU_ENGINE;
  msg[2] = BMW_TESTER;
  msg[3] = payloadLen;
  memcpy(msg + 4, payload, payloadLen);
  const size_t n = 4 + payloadLen;
  msg[n] = bmwChecksum(msg, n);
  return n + 1;
}

// Total length of the reply starting at b, or 0 if n bytes are too few to tell.
inline size_t bmwReplyLength(const uint8_t *b, size_t n) { return n < 4 ? 0 : b[3] + 5; }

// True if the n bytes at b are one undamaged reply from the engine ECU.
inline bool bmwReplyValid(const uint8_t *b, size_t n) {
  return n >= 6 && bmwReplyLength(b, n) == n && bmwChecksum(b, n) == 0 &&
         b[0] == BMW_KWP_FORMAT && b[1] == BMW_TESTER && b[2] == BMW_ECU_ENGINE;
}

enum class BmwResult : uint8_t {
  Ok,       // the ECU sent what was asked for
  Refused,  // the ECU answered, but said no
  Damaged,  // something came back, but not a valid reply
  Silent,   // nothing came back
  BadEcho,  // the request was not heard back on the wire: wiring, or another device talking
};

inline const char *bmwResultName(BmwResult r) {
  switch (r) {
  case BmwResult::Ok: return "OK";
  case BmwResult::Refused: return "REFUSED";
  case BmwResult::Damaged: return "DAMAGED";
  case BmwResult::Silent: return "SILENT";
  default: return "BAD ECHO";
  }
}

// What a valid reply means for the given request payload.
inline BmwResult bmwClassify(const uint8_t *b, const uint8_t *payload, uint8_t payloadLen) {
  if (b[4] == KWP_NEGATIVE) {
    return BmwResult::Refused;
  }
  if (payload[0] == KWP_READ_MEMORY) { // the reply holds only the service and the bytes read
    return b[4] == KWP_READ_MEMORY + 0x40 && b[3] == payload[payloadLen - 1] + 1
               ? BmwResult::Ok
               : BmwResult::Damaged;
  }
  // A good reply repeats the service (plus 0x40) and the identifier.
  bool matches = b[4] == (uint8_t)(payload[0] + 0x40) &&
                 (payloadLen < 2 || (b[3] >= 2 && b[5] == payload[1]));
  return matches ? BmwResult::Ok : BmwResult::Damaged;
}

inline bool bmwIsPending(const uint8_t *b, size_t n) {
  return n == 8 && b[4] == KWP_NEGATIVE && b[6] == KWP_PENDING;
}

struct BmwExchange {
  BmwResult result;
  uint8_t tx[BMW_MSG_MAX];
  size_t txLen;
  uint8_t rx[BMW_MSG_MAX]; // echo if BadEcho, otherwise the last reply
  size_t rxLen;
  uint32_t ms; // from the first request byte to the last reply byte
};

// Sends one request after gapMs of quiet and waits for its reply. payloadLen is at most 11.
inline void bmwExchange(Stream &port, const uint8_t *payload, uint8_t payloadLen,
                        uint32_t gapMs, BmwExchange &x,
                        uint32_t replyTimeoutMs = BMW_REPLY_TIMEOUT_MS) {
  x.txLen = bmwBuildRequest(payload, payloadLen, x.tx);
  x.rxLen = 0;
  x.ms = 0;

  if (gapMs) {
    delay(gapMs);
  }
  while (port.available()) { // leftovers from an earlier late reply
    port.read();
  }
  const uint32_t start = millis();
  port.write(x.tx, x.txLen);

  // K-line is one wire, so the request is heard back first (about 1.15 ms a byte).
  port.setTimeout(2 * x.txLen + 30);
  x.rxLen = port.readBytes(x.rx, x.txLen);
  if (x.rxLen != x.txLen || memcmp(x.rx, x.tx, x.txLen) != 0) {
    x.result = BmwResult::BadEcho;
    return;
  }

  for (uint8_t i = 0; i <= BMW_MAX_PENDING; i++) {
    x.rxLen = 0;
    port.setTimeout(replyTimeoutMs);
    size_t want = 0;
    while (x.rxLen < sizeof(x.rx) && port.readBytes(x.rx + x.rxLen, 1) == 1) {
      x.rxLen++;
      port.setTimeout(BMW_BYTE_GAP_MS);
      want = bmwReplyLength(x.rx, x.rxLen);
      if (want && x.rxLen >= want) {
        break;
      }
    }
    x.ms = millis() - start;
    if (x.rxLen == 0) {
      x.result = BmwResult::Silent;
      return;
    }
    if (!bmwReplyValid(x.rx, x.rxLen)) {
      x.result = BmwResult::Damaged;
      return;
    }
    x.result = bmwClassify(x.rx, payload, payloadLen);
    if (!bmwIsPending(x.rx, x.rxLen)) {
      return;
    }
  }
}

inline void bmwPrintHex(Print &out, const uint8_t *b, size_t n) {
  for (size_t i = 0; i < n; i++) {
    out.printf(i ? " %02X" : "%02X", b[i]);
  }
  out.println();
}

inline void bmwPrintExchange(Print &out, const char *name, const BmwExchange &x) {
  out.printf("%s: %s, %lu ms\n  > ", name, bmwResultName(x.result), (unsigned long)x.ms);
  bmwPrintHex(out, x.tx, x.txLen);
  out.print("  < ");
  bmwPrintHex(out, x.rx, x.rxLen);
}
