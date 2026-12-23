#pragma once

#include <initializer_list>

#include "bmw_params.h"

// A list of values the ECU sends together in one reply, for BMW logging.
//
// The ECU waits about 36 ms before every reply, so one request for all values is much faster than
// one per data block. The list is a data block of our own: the ECU is told where in its memory each
// value is, and forgets it when the session ends. Nothing is written to those places.
//
// The memory places belong to one software version, so each value is compared with its data block
// before it is used. A value that does not match is left to the data blocks.

constexpr uint8_t BMW_LIST_MAX = 40;         // values
constexpr uint8_t BMW_LIST_MAX_FAILURES = 3; // reads in a row
constexpr uint8_t BMW_LIST_CHECKS = 5;       // tries, because values can change during a check

class BmwList {
public:
  // Chooses the values: engine speed and MAP always, because they tell whether the places are right.
  void plan(const PidCatalogEntry *const *params, uint8_t count) {
    active_ = false;
    planned_ = 0;
    add(findInCatalog(BMW_CATALOG, BMW_CATALOG_SIZE, "RPM"));
    add(findInCatalog(BMW_CATALOG, BMW_CATALOG_SIZE, "MAP"));
    for (uint8_t i = 0; i < count; i++) {
      add(params[i]);
    }
  }

  // Opens a session and has the ECU set up the list. Returns whether the list can be used.
  bool start(Stream &port, BmwExchange &x) {
    count_ = 0;
    ask(port, x, {KWP_OPEN_SESSION, BMW_STANDARD_SESSION});
    if (x.result == BmwResult::Silent) { // no use waiting for every other request too
      active_ = false;
      return false;
    }
    // The position of a value may count values or bytes. The length of the reply tells.
    active_ = define(port, x, false) || define(port, x, true);
    if (active_) {
      check(port, x);
    } else {
      stop(port, x);
    }
    return active_;
  }

  // Compares the listed values with their data blocks. Ends the list if engine speed or MAP is wrong.
  void check(Stream &port, BmwExchange &x) {
    bool matched[BMW_LIST_MAX] = {};
    for (uint8_t attempt = 0; attempt < BMW_LIST_CHECKS; attempt++) {
      for (uint8_t i = 0; i < count_; i++) {
        if (!matched[i] && canCheck(entries_[i])) {
          bool done = false; // this block on this attempt
          for (uint8_t j = 0; j < i && !done; j++) {
            done = !matched[j] && canCheck(entries_[j]) && entries_[j]->block == entries_[i]->block;
          }
          if (!done) {
            checkBlock(port, x, entries_[i]->block, matched);
          }
        }
      }
    }
    for (uint8_t i = 0; i < count_; i++) {
      trusted_[i] = matched[i] || !canCheck(entries_[i]);
    }
    checkedRunning_ = raw(0) != 0;
    failures_ = 0;
    active_ = matched[0] && matched[1];
    if (!active_) {
      stop(port, x);
    }
  }

  // Reads all listed values at once.
  bool read(Stream &port, BmwExchange &x, uint32_t gapMs, uint32_t timeoutMs) {
    const uint8_t request[] = {KWP_READ_BLOCK, BMW_OWN_BLOCK};
    bmwExchange(port, request, sizeof(request), gapMs, x, timeoutMs);
    fresh_ = x.result == BmwResult::Ok && x.rxLen == (size_t)bytes_ + 7;
    if (fresh_) {
      memcpy(data_, x.rx + 6, bytes_);
      failures_ = 0;
    } else if (++failures_ >= BMW_LIST_MAX_FAILURES) {
      active_ = false;
    }
    return fresh_;
  }

  void stop(Stream &port, BmwExchange &x) {
    ask(port, x, {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_CLEAR});
    ask(port, x, {KWP_CLOSE_SESSION});
    active_ = false;
  }

  // Lists the values that were asked for, and what became of them.
  void describe(Print &out) const {
    out.printf("Value list %s: the ECU took %u of %u values, %u bytes\n",
               active_ ? "in use" : "not in use", count_, planned_, bytes_);
    if (refusal_) {
      out.printf("  Next value refused, code %02X (FF = no answer)\n", refusal_);
    }
    for (uint8_t i = 0; i < count_; i++) {
      out.printf("  %-8s at %04X = %ld%s\n", entries_[i]->name, entries_[i]->ram, (long)raw(i),
                 !trusted_[i]            ? ", does not match its data block"
                 : canCheck(entries_[i]) ? ""
                                         : ", not checked");
    }
  }

  bool active() const { return active_; }
  // With the engine off many values are 0, which proves little, so check again once it runs.
  bool needsRunningCheck() const { return active_ && !checkedRunning_ && fresh_ && raw(0) > 400; }

  // Whether the list supplies this value.
  bool has(const PidCatalogEntry *entry) const { return active_ && indexOf(entry) < count_; }

  // The value from the last read. Returns false if that failed.
  bool value(const PidCatalogEntry *entry, int32_t &out) const {
    const uint8_t i = indexOf(entry);
    if (!active_ || !fresh_ || i >= count_) {
      return false;
    }
    out = bmwScale(entry, raw(i));
    return true;
  }

private:
  static bool canCheck(const PidCatalogEntry *e) { return !e->ramOnly() && !e->ramNoisy; }

  void add(const PidCatalogEntry *entry) {
    if (!entry || !entry->ram || planned_ >= BMW_LIST_MAX) {
      return;
    }
    for (uint8_t i = 0; i < planned_; i++) {
      if (entries_[i] == entry) {
        return;
      }
    }
    entries_[planned_++] = entry;
  }

  bool ask(Stream &port, BmwExchange &x, std::initializer_list<uint8_t> request) {
    bmwExchange(port, request.begin(), request.size(), BMW_REQUEST_GAP_MS, x);
    return x.result == BmwResult::Ok;
  }

  bool define(Stream &port, BmwExchange &x, bool positionInBytes) {
    ask(port, x, {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_CLEAR}); // refused if there is none
    bytes_ = 0;
    count_ = 0;
    refusal_ = 0;
    while (count_ < planned_) {
      const PidCatalogEntry *e = entries_[count_];
      const uint8_t position = (positionInBytes ? bytes_ : count_) + 1;
      if (!ask(port, x, {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_FROM_MEMORY, position, e->len, 0,
                         (uint8_t)(e->ram >> 8), (uint8_t)(e->ram & 0xFF)})) {
        refusal_ = x.result == BmwResult::Refused ? x.rx[6] : 0xFF;
        break; // full; the data blocks supply the rest
      }
      trusted_[count_] = true;
      offset_[count_] = bytes_;
      bytes_ += e->len;
      count_++;
    }
    return count_ >= 2 && read(port, x, BMW_REQUEST_GAP_MS, BMW_REPLY_TIMEOUT_MS);
  }

  // Reads the list between two readings of one block, and marks the values that lie between them.
  void checkBlock(Stream &port, BmwExchange &x, uint8_t block, bool *matched) {
    uint8_t before[32];
    if (!ask(port, x, {KWP_READ_BLOCK, block}) || x.rxLen - 7 > sizeof(before)) {
      return;
    }
    const size_t len = x.rxLen - 7;
    memcpy(before, x.rx + 6, len);
    if (!read(port, x, BMW_REQUEST_GAP_MS, BMW_REPLY_TIMEOUT_MS) ||
        !ask(port, x, {KWP_READ_BLOCK, block}) || x.rxLen - 7 != len) {
      return;
    }
    for (uint8_t i = 0; i < count_; i++) {
      const PidCatalogEntry *e = entries_[i];
      if (e->block != block || !canCheck(e) || (size_t)e->first + e->len > len) {
        continue;
      }
      const int32_t a = bmwRaw(e, before + e->first), b = bmwRaw(e, x.rx + 6 + e->first);
      const int32_t low = min(a, b), high = max(a, b), v = raw(i);
      const int32_t slack = max<int32_t>(2, max(abs(low), abs(high)) / 20);
      matched[i] |= v >= low - slack && v <= high + slack;
    }
  }

  // The ECU's memory holds the low byte first, unlike its data blocks.
  int32_t raw(uint8_t i) const {
    const uint8_t *p = data_ + offset_[i];
    const uint8_t swapped[2] = {p[entries_[i]->len - 1], p[0]};
    return bmwRaw(entries_[i], swapped);
  }

  uint8_t indexOf(const PidCatalogEntry *entry) const {
    for (uint8_t i = 0; i < count_; i++) {
      if (entries_[i] == entry && trusted_[i]) {
        return i;
      }
    }
    return 0xFF;
  }

  const PidCatalogEntry *entries_[BMW_LIST_MAX];
  bool trusted_[BMW_LIST_MAX];
  uint8_t offset_[BMW_LIST_MAX];
  uint8_t data_[2 * BMW_LIST_MAX];
  uint8_t planned_ = 0, count_ = 0, bytes_ = 0, failures_ = 0, refusal_ = 0;
  bool active_ = false, fresh_ = false, checkedRunning_ = false;
};
