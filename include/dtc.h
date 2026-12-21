#pragma once

#include <Arduino.h>
#include <string.h>

// Reading and clearing diagnostic trouble codes (DTCs) over an ISO 9141-2 K-line.
//
// The OBD9141 library's own DTC calls are not used: they return 0 both for "no codes" and for
// "no answer", and they can only take one reply message, which holds at most 3 codes. An ECU
// with more codes sends several messages back to back, so everything it sends is collected
// here and then split into messages.

constexpr uint8_t OBD_MODE_CURRENT = 0x01;      // with PID 0x01: check-engine light, code count
constexpr uint8_t OBD_MODE_STORED_DTCS = 0x03;  // confirmed codes
constexpr uint8_t OBD_MODE_CLEAR_DTCS = 0x04;
constexpr uint8_t OBD_MODE_PENDING_DTCS = 0x07; // seen, but not confirmed yet
constexpr uint8_t PID_MONITOR_STATUS = 0x01;

constexpr uint8_t MAX_DTCS = 48;      // kept per scan, stored and pending together
constexpr size_t KLINE_RX_MAX = 256;  // 23 full messages

// The ECU answers within 50 ms and leaves at most 50 ms between messages, so a longer silence
// means it has finished. It also covers the 55 ms the ECU is due before the next request.
constexpr uint32_t KLINE_REPLY_TIMEOUT_MS = 100;
constexpr uint32_t KLINE_END_SILENCE_MS = 60;
constexpr uint32_t KLINE_CLEAR_TIMEOUT_MS = 1000; // erasing can be slow
constexpr uint8_t DTC_READ_ATTEMPTS = 3;

// ------------------------------------------------------------- messages ----
// Reply message: 0x48 0x6B <ECU address> <mode + 0x40> <data...> <checksum>

inline uint8_t klineChecksum(const uint8_t *b, size_t n) {
  uint8_t sum = 0;
  while (n--) {
    sum += *b++;
  }
  return sum;
}

// True if exactly len bytes at b form a valid reply to mode.
inline bool isReply(const uint8_t *b, size_t len, uint8_t mode) {
  return b[0] == 0x48 && b[1] == 0x6B && b[3] == (uint8_t)(mode + 0x40) &&
         klineChecksum(b, len - 1) == b[len - 1];
}

// Sends a request (mode plus optional PID) and collects every byte of the reply in rx.
// Returns the byte count, 0 if the ECU stayed silent, or -1 if the request itself was garbled.
inline int klineRequest(Stream &port, const uint8_t *payload, uint8_t payloadLen,
                           uint8_t interbyteMs, uint32_t replyTimeoutMs, uint8_t *rx,
                           size_t rxSize) {
  uint8_t msg[8] = {0x68, 0x6A, 0xF1};
  memcpy(msg + 3, payload, payloadLen);
  const uint8_t len = 3 + payloadLen + 1;
  msg[len - 1] = klineChecksum(msg, len - 1);

  while (port.available()) { // leftovers from an earlier late reply
    port.read();
  }
  for (uint8_t i = 0; i < len; i++) {
    port.write(msg[i]);
    if (interbyteMs) {
      delay(interbyteMs);
    }
  }

  // K-line is one wire, so the request is heard back first.
  uint8_t echo[sizeof(msg)];
  port.setTimeout(3 * len + 5);
  if (port.readBytes(echo, len) != len || memcmp(echo, msg, len) != 0) {
    return -1;
  }

  size_t n = 0;
  port.setTimeout(replyTimeoutMs);
  while (n < rxSize && port.readBytes(rx + n, 1) == 1) {
    n++;
    port.setTimeout(KLINE_END_SILENCE_MS);
  }
  return n;
}

// ----------------------------------------------------------------- codes ----

struct DtcScan {
  uint16_t codes[MAX_DTCS]; // stored codes first, then pending
  uint8_t kept;             // entries used in codes
  uint8_t keptStored;       // how many of those are stored codes
  uint8_t stored;           // codes found, including any that did not fit
  uint8_t pending;
  bool pendingKnown; // false if the ECU did not answer the pending request (it is optional)
  bool incomplete;   // the ECU says it has more stored codes than it sent
};

// Writes a code such as "P0301" (6 bytes with the terminator).
inline void formatDtc(uint16_t code, char *out) {
  static const char LETTERS[] = {'P', 'C', 'B', 'U'};
  snprintf(out, 6, "%c%04X", LETTERS[code >> 14], code & 0x3FFF);
}

inline void addDtc(DtcScan &scan, uint16_t code, bool pending) {
  if (code == 0) { // unused slot in the message
    return;
  }
  if (scan.kept < MAX_DTCS) {
    scan.codes[scan.kept++] = code;
    if (!pending) {
      scan.keptStored++;
    }
  }
  if (pending) {
    scan.pending++;
  } else {
    scan.stored++;
  }
}

// Splits a mode 0x03 or 0x07 reply into messages and adds their codes to scan.
// Messages normally carry 3 codes padded with zeros; shorter ones are accepted too.
// Returns false, leaving scan unchanged, if any of the reply is damaged.
inline bool parseDtcReply(const uint8_t *rx, size_t n, uint8_t mode, DtcScan &scan) {
  DtcScan result = scan;
  size_t pos = 0;
  while (pos < n) {
    size_t len = 11;
    while (len >= 5 && (pos + len > n || !isReply(rx + pos, len, mode))) {
      len -= 2;
    }
    if (len < 5) {
      return false;
    }
    for (size_t i = pos + 4; i + 1 < pos + len - 1; i += 2) {
      addDtc(result, (uint16_t)(rx[i] << 8 | rx[i + 1]), mode == OBD_MODE_PENDING_DTCS);
    }
    pos += len;
  }
  scan = result;
  return true;
}

struct MonitorStatus {
  bool milOn;      // check-engine light commanded on
  uint8_t stored;  // number of stored codes the ECU says it has
};

// Asks for the check-engine light state and code count. Adds up all ECUs that answer.
inline bool readMonitorStatus(Stream &port, uint8_t interbyteMs, MonitorStatus &status) {
  const uint8_t payload[] = {OBD_MODE_CURRENT, PID_MONITOR_STATUS};
  constexpr int LEN = 10;
  uint8_t rx[4 * LEN];
  int n = klineRequest(port, payload, sizeof(payload), interbyteMs, KLINE_REPLY_TIMEOUT_MS, rx,
                          sizeof(rx));
  if (n <= 0 || n % LEN != 0) {
    return false;
  }
  MonitorStatus result = {false, 0};
  for (int pos = 0; pos < n; pos += LEN) {
    if (!isReply(rx + pos, LEN, OBD_MODE_CURRENT) || rx[pos + 4] != PID_MONITOR_STATUS) {
      return false;
    }
    result.milOn |= (rx[pos + 5] & 0x80) != 0;
    result.stored += rx[pos + 5] & 0x7F;
  }
  status = result;
  return true;
}

enum class DtcReply : uint8_t { Good, Silent, Damaged };

inline DtcReply readDtcs(Stream &port, uint8_t interbyteMs, uint8_t mode, DtcScan &scan) {
  static uint8_t rx[KLINE_RX_MAX]; // only the logger task gets here
  int n = klineRequest(port, &mode, 1, interbyteMs, KLINE_REPLY_TIMEOUT_MS, rx, sizeof(rx));
  if (n == 0) {
    return DtcReply::Silent;
  }
  return n > 0 && parseDtcReply(rx, n, mode, scan) ? DtcReply::Good : DtcReply::Damaged;
}

// Reads stored and pending codes. status is a fresh reading, or nullptr if there is none.
// Returns false if the stored codes could not be read: that must never look like "no codes".
inline bool scanDtcs(Stream &port, uint8_t interbyteMs, const MonitorStatus *status,
                     DtcScan &scan) {
  bool ok = false;
  for (uint8_t i = 0; i < DTC_READ_ATTEMPTS; i++) {
    DtcScan attempt = {};
    DtcReply reply = readDtcs(port, interbyteMs, OBD_MODE_STORED_DTCS, attempt);
    // Some ECUs stay silent when they have no codes; the count tells that from a failure.
    if (reply == DtcReply::Good || (reply == DtcReply::Silent && status && status->stored == 0)) {
      attempt.incomplete = status && attempt.stored < status->stored;
      if (!ok || attempt.stored > scan.stored) {
        scan = attempt;
      }
      ok = true;
      if (!attempt.incomplete) {
        break;
      }
    }
  }
  for (uint8_t i = 0; ok && !scan.pendingKnown && i < DTC_READ_ATTEMPTS; i++) {
    scan.pendingKnown =
        readDtcs(port, interbyteMs, OBD_MODE_PENDING_DTCS, scan) == DtcReply::Good;
  }
  return ok;
}

// Erases codes, freeze-frame data and readiness monitors. True if every ECU that answered
// accepted, and at least one did.
inline bool clearDtcs(Stream &port, uint8_t interbyteMs) {
  const uint8_t mode = OBD_MODE_CLEAR_DTCS;
  constexpr int LEN = 5;
  uint8_t rx[4 * LEN];
  int n = klineRequest(port, &mode, 1, interbyteMs, KLINE_CLEAR_TIMEOUT_MS, rx, sizeof(rx));
  if (n <= 0 || n % LEN != 0) {
    return false;
  }
  for (int pos = 0; pos < n; pos += LEN) {
    if (!isReply(rx + pos, LEN, mode)) {
      return false;
    }
  }
  return true;
}
