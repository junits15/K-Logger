#pragma once

#include <Arduino.h>
#include <string.h>

// Raw requests in BMW's own diagnostic protocol (KWP2000*), for reading the engine ECU's data.
// Read-only: the only requests here are identification and "read" services.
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
constexpr uint8_t KWP_TIMING = 0x83;        // only with the two read functions below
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

// Speed test: the blocks a fast log needs, read over and over with ever shorter gaps.
constexpr uint8_t BMW_SPEED_BLOCKS[] = {0x14, 0x16, 0x18, 0x19};
constexpr uint8_t BMW_SPEED_GAPS_MS[] = {20, 5, 0};
constexpr uint8_t BMW_SPEED_ROUNDS = 10;

// The two functions of KWP_TIMING that only read. 0x01 and 0x03 change the timing: do not send them.
constexpr uint8_t BMW_TIMING_READS[] = {0x00, 0x02}; // possible limits, values in use

// Memory test: reads the ECU's RAM, to find where it keeps the values that the blocks report.
// The ranges are the RAM areas the EDIABAS file lists. After each page one block is read, so that
// the memory can be compared with values from about the same moment.
struct BmwMemoryArea {
  uint32_t start;
  uint16_t size; // a multiple of BMW_MEMORY_PAGE
  const char *name;
};
constexpr BmwMemoryArea BMW_MEMORY_AREAS[] = {
    {0xF600, 0x0800, "IRAM"},
    {0xE000, 0x0800, "XRAM"},
    {0xC000, 0x2000, "EXRAM"},
};
constexpr uint8_t BMW_MEMORY_PAGE = 128;
constexpr uint8_t BMW_MEMORY_PAGES = (0x0800 + 0x0800 + 0x2000) / BMW_MEMORY_PAGE;
constexpr uint8_t BMW_COMPARE_BLOCKS[] = {0x18, 0x13, 0x16, 0x19, 0x14};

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
  uint8_t tx[16];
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
