#pragma once

#include "bmw_params.h"

// Reads many BMW values with few requests, for BMW logging.
//
// The ECU waits about 36 ms before every reply, so what costs time is the number of requests.
// Values are therefore read in groups, one request each. There are two kinds of group:
// - A list that the ECU sends as a data block of our own. The ECU is told where each value is, and
//   forgets it when the session ends. Fastest, because one list can hold values from anywhere.
//   Not every ECU takes more than one value in a list, so this is found out when logging starts.
// - A stretch of the ECU's memory with several values in it.
// Nothing is written to the places the values are read from.
//
// The memory places belong to one software version, so each value is compared with its data block
// before it is used. Values that do not match, or fit in no group, are left to the data blocks.

constexpr uint8_t BMW_VALUES_MAX = 50;
constexpr uint8_t BMW_GROUPS_MAX = 14;
constexpr uint8_t BMW_LISTS_MAX = 4;
constexpr uint8_t BMW_STRETCH_MAX = 128;     // bytes; the longest read tried on the car
constexpr uint8_t BMW_GROUP_FAILURES = 3;    // reads in a row
constexpr uint8_t BMW_GROUP_CHECKS = 5;      // tries, because values can change during a check
constexpr uint8_t BMW_LIST_REQUEST_MAX = 240; // bytes; the length byte allows 255

// Reading a byte costs 1.15 ms and a request about 54 ms, so reading over a gap can be cheaper than
// a second request. Less so if the values on the other side are needed less often.
constexpr uint8_t BMW_GAP_SAME_TIER = 46;
constexpr uint8_t BMW_GAP_OTHER_TIER = 16;

// How often a value is wanted.
enum BmwTier : uint8_t { BMW_EVERY_PASS, BMW_OFTEN, BMW_SELDOM, BMW_NOT_LOGGED };

class BmwGroups {
public:
  static constexpr uint8_t NONE = 0xFF;

  // Chooses the values. Engine speed and MAP always come first, because they tell whether the
  // memory places are right.
  void plan(const PidCatalogEntry *const *params, uint8_t count,
            BmwTier (*tierOf)(const PidCatalogEntry *)) {
    active_ = false;
    groupCount_ = 0;
    valueCount_ = 0;
    for (const char *name : {"RPM", "MAP"}) {
      const PidCatalogEntry *entry = findInCatalog(BMW_CATALOG, BMW_CATALOG_SIZE, name);
      bool logged = false;
      for (uint8_t i = 0; i < count; i++) {
        logged |= params[i] == entry;
      }
      add(entry, logged ? tierOf(entry) : BMW_NOT_LOGGED);
    }
    for (BmwTier tier : {BMW_EVERY_PASS, BMW_OFTEN, BMW_SELDOM}) {
      for (uint8_t i = 0; i < count; i++) {
        if (tierOf(params[i]) == tier) {
          add(params[i], tier);
        }
      }
    }
  }

  // Sets up the groups and checks them. Returns whether they can be used.
  bool start(Stream &port, BmwExchange &x) {
    clearGroups();
    refusal_ = 0;
    ask(port, x, {KWP_OPEN_SESSION, BMW_STANDARD_SESSION});
    if (x.result == BmwResult::Silent) { // no use waiting for every other request too
      return false;
    }
    makeLists(port, x);
    if (!usesLists()) {
      stop(port, x);
    }
    makeStretches();
    check(port, x);
    if (!active_ && usesLists()) {
      stop(port, x);
      clearGroups();
      makeStretches();
      check(port, x);
    }
    return active_;
  }

  // Compares the values with their data blocks. Without engine speed and MAP, no group is used.
  void check(Stream &port, BmwExchange &x) {
    bool matched[BMW_VALUES_MAX] = {};
    for (uint8_t attempt = 0; attempt < BMW_GROUP_CHECKS; attempt++) {
      uint32_t done[8] = {}; // blocks read on this attempt, one bit each
      for (uint8_t i = 0; i < valueCount_; i++) {
        const uint8_t block = values_[i].entry->block;
        if (matched[i] || !canCheck(values_[i]) || (done[block / 32] >> block % 32 & 1)) {
          continue;
        }
        done[block / 32] |= 1UL << block % 32;
        checkBlock(port, x, block, matched);
      }
    }
    for (uint8_t g = 0; g < groupCount_; g++) {
      if (!groups_[g].fresh) { // nothing in it could be checked, but it must at least be readable
        read(g, port, x, BMW_REQUEST_GAP_MS, BMW_REPLY_TIMEOUT_MS);
      }
      groups_[g].tier = BMW_NOT_LOGGED; // unless it has usable values
    }
    for (uint8_t i = 0; i < valueCount_; i++) {
      Value &v = values_[i];
      v.trusted = matched[i] || (v.group != NONE && !canCheck(v) && groups_[v.group].fresh);
    }
    for (uint8_t i = 0; i < valueCount_; i++) {
      if (values_[i].group != NONE && values_[i].trusted) {
        uint8_t &tier = groups_[values_[i].group].tier;
        tier = min<uint8_t>(tier, values_[i].tier);
      }
    }
    checkedRunning_ = matched[0] && raw(values_[0]) != 0;
    failures_ = 0;
    active_ = matched[0] && matched[1];
  }

  // Reads all values of one group.
  bool read(uint8_t group, Stream &port, BmwExchange &x, uint32_t gapMs, uint32_t timeoutMs) {
    Group &g = groups_[group];
    uint8_t header; // bytes of the reply before the values
    if (g.listId) {
      const uint8_t request[] = {KWP_READ_BLOCK, g.listId};
      bmwExchange(port, request, sizeof(request), gapMs, x, timeoutMs);
      header = 6;
    } else {
      const uint8_t request[] = {KWP_READ_MEMORY, 0, (uint8_t)(g.address >> 8),
                                 (uint8_t)(g.address & 0xFF), g.bytes};
      bmwExchange(port, request, sizeof(request), gapMs, x, timeoutMs);
      header = 5;
    }
    g.fresh = x.result == BmwResult::Ok && x.rxLen == (size_t)header + g.bytes + 1;
    if (g.fresh) {
      memcpy(data_ + g.start, x.rx + header, g.bytes);
      failures_ = 0;
    } else if (++failures_ >= BMW_GROUP_FAILURES) {
      active_ = false;
    }
    return g.fresh;
  }

  // Has the ECU forget the lists.
  void stop(Stream &port, BmwExchange &x) {
    for (uint8_t i = 0; i < groupCount_; i++) {
      if (groups_[i].listId) {
        ask(port, x, {KWP_DEFINE_LIST, groups_[i].listId, LIST_CLEAR});
      }
    }
    ask(port, x, {KWP_CLOSE_SESSION});
    active_ = false;
  }

  bool active() const { return active_; }
  bool usesLists() const { return groupCount_ && groups_[0].listId; }
  uint8_t groupCount() const { return groupCount_; }
  uint8_t tier(uint8_t group) const { return groups_[group].tier; }

  // With the engine off many values are 0, which proves little, so check again once it runs.
  bool needsRunningCheck() const {
    return active_ && !checkedRunning_ && groups_[values_[0].group].fresh && raw(values_[0]) > 400;
  }

  // The group that supplies this value, or NONE.
  uint8_t groupOf(const PidCatalogEntry *entry) const {
    const Value *v = find(entry);
    return active_ && v && v->trusted ? v->group : NONE;
  }

  // The value from the last read of its group. Returns false if that failed.
  bool value(const PidCatalogEntry *entry, int32_t &out) const {
    const uint8_t group = groupOf(entry);
    if (group == NONE || !groups_[group].fresh) {
      return false;
    }
    out = bmwScale(entry, raw(*find(entry)));
    return true;
  }

  // Lists the groups and what became of each value.
  void describe(Print &out) const {
    out.printf("Groups %s\n", active_ ? "in use" : "not in use");
    if (refusal_) {
      out.printf("Last list refused with code %02X (FF = no answer or wrong length)\n", refusal_);
    }
    for (uint8_t g = 0; g < groupCount_; g++) {
      if (groups_[g].listId) {
        out.printf("List %02X", groups_[g].listId);
      } else {
        out.printf("Memory %04X", groups_[g].address);
      }
      out.printf(", %u bytes, priority %u:\n", groups_[g].bytes, groups_[g].tier);
      for (uint8_t i = 0; i < valueCount_; i++) {
        const Value &v = values_[i];
        if (v.group == g) {
          out.printf("  %s = %ld%s\n", v.entry->name, (long)raw(v),
                     !groups_[g].fresh ? ", could not be read"
                     : !v.trusted      ? ", does not match its data block"
                     : canCheck(v)     ? ""
                                       : ", not checked");
        }
      }
    }
    out.print("From data blocks:");
    for (uint8_t i = 0; i < valueCount_; i++) {
      if (values_[i].group == NONE) {
        out.printf(" %s", values_[i].entry->name);
      }
    }
    out.println();
  }

private:
  struct Value {
    const PidCatalogEntry *entry;
    BmwTier tier;
    uint8_t group;
    uint8_t offset; // in the group
    bool trusted;
  };
  struct Group {
    uint8_t listId;   // 0 for a stretch of memory
    uint16_t address; // of a stretch
    uint8_t start;    // in data_
    uint8_t bytes;
    uint8_t tier; // of its most wanted value
    bool fresh;
  };
  // How the ECU wants a list with several values to be described.
  struct ListStyle {
    bool fromBlocks;      // values are named by data block, not by memory address
    bool positionInBytes; // the position of a value counts bytes, not values
  };

  void add(const PidCatalogEntry *entry, BmwTier tier) {
    if (entry->block && !find(entry) && valueCount_ < BMW_VALUES_MAX) {
      values_[valueCount_++] = {entry, tier, NONE, 0, false};
    }
  }

  const Value *find(const PidCatalogEntry *entry) const {
    for (uint8_t i = 0; i < valueCount_; i++) {
      if (values_[i].entry == entry) {
        return &values_[i];
      }
    }
    return nullptr;
  }

  static bool canCheck(const Value &v) {
    return v.group != NONE && !v.entry->ramOnly() && !v.entry->ramNoisy;
  }

  bool listedFromBlock(const Value &v) const {
    return groups_[v.group].listId && (style_.fromBlocks || !v.entry->ram);
  }

  bool ask(Stream &port, BmwExchange &x, std::initializer_list<uint8_t> request) {
    bmwExchange(port, request.begin(), request.size(), BMW_REQUEST_GAP_MS, x);
    return x.result == BmwResult::Ok;
  }

  void clearGroups() {
    active_ = false;
    groupCount_ = 0;
    dataUsed_ = 0;
    for (uint8_t i = 0; i < valueCount_; i++) {
      values_[i].group = NONE;
    }
  }

  // Adds a group with no values yet, if there is room.
  Group *newGroup(size_t bytes) {
    if (groupCount_ == BMW_GROUPS_MAX || dataUsed_ + bytes > sizeof(data_)) {
      return nullptr;
    }
    Group &g = groups_[groupCount_];
    g = {0, 0, dataUsed_, 0, BMW_NOT_LOGGED, false};
    return &g;
  }

  // ---- Lists ----

  void makeLists(Stream &port, BmwExchange &x) {
    // Engine speed and MAP show which way of describing a list works, if any.
    const uint8_t two[] = {0, 1};
    bool found = false;
    for (uint8_t i = 0; i < 4 && !found; i++) {
      style_ = {i >= 2, i % 2 == 1};
      found = defineList(port, x, BMW_OWN_BLOCK, two, 2);
    }
    if (!found) {
      ask(port, x, {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_CLEAR});
      return;
    }

    // Everything in one list if possible. If not, only the values with a known address, in as few
    // lists as it takes.
    uint8_t order[BMW_VALUES_MAX];
    uint8_t count = 0;
    for (uint8_t i = 0; i < valueCount_; i++) {
      if (!style_.fromBlocks || !values_[i].entry->ramOnly()) {
        order[count++] = i;
      }
    }
    if (addList(port, x, order, count)) {
      return;
    }
    if (!style_.fromBlocks) { // the ECU may not take both kinds in one list
      count = 0;
      for (uint8_t i = 0; i < valueCount_; i++) {
        if (values_[i].entry->ram) {
          order[count++] = i;
        }
      }
      if (addList(port, x, order, count)) {
        return;
      }
    }
    uint8_t limit = count;
    for (uint8_t first = 0; first < count && groupCount_ < BMW_LISTS_MAX;) {
      uint8_t added = 0;
      for (uint8_t size : {40, 24, 16, 12, 8, 6, 4, 3, 2}) {
        const uint8_t n = min<uint8_t>(size, count - first);
        if (size <= limit && addList(port, x, order + first, n)) {
          limit = size;
          added = n;
          break;
        }
      }
      if (!added) {
        break;
      }
      first += added;
    }
  }

  // Has the ECU make a list, and keeps it as a group if it works.
  bool addList(Stream &port, BmwExchange &x, const uint8_t *order, uint8_t count) {
    const uint8_t id = BMW_OWN_BLOCK + groupCount_;
    if (!defineList(port, x, id, order, count)) {
      return false;
    }
    const uint8_t bytes = x.rxLen - 7;
    Group *g = newGroup(bytes);
    if (!g) {
      return false;
    }
    g->listId = id;
    g->bytes = bytes;
    for (uint8_t i = 0, offset = 0; i < count; i++) {
      Value &v = values_[order[i]];
      v.group = groupCount_;
      v.offset = offset;
      g->tier = min<uint8_t>(g->tier, v.tier);
      offset += v.entry->len;
    }
    dataUsed_ += bytes;
    groupCount_++;
    return true;
  }

  // Describes a list in one request, then reads it to see whether everything is in it.
  bool defineList(Stream &port, BmwExchange &x, uint8_t id, const uint8_t *order, uint8_t count) {
    uint8_t request[BMW_LIST_REQUEST_MAX] = {KWP_DEFINE_LIST, id};
    size_t n = 2;
    uint8_t bytes = 0;
    for (uint8_t i = 0; i < count; i++) {
      const PidCatalogEntry *e = values_[order[i]].entry;
      if (n + 6 > sizeof(request)) {
        return false;
      }
      const uint8_t position = (style_.positionInBytes ? bytes : i) + 1;
      if (e->ram && !style_.fromBlocks) {
        const uint8_t item[] = {LIST_FROM_MEMORY, position, e->len,
                                0, (uint8_t)(e->ram >> 8), (uint8_t)(e->ram & 0xFF)};
        memcpy(request + n, item, sizeof(item));
        n += sizeof(item);
      } else { // here the ECU counts the bytes of the block from 0
        const uint8_t item[] = {LIST_FROM_BLOCK, position, e->len, e->block, e->first};
        memcpy(request + n, item, sizeof(item));
        n += sizeof(item);
      }
      bytes += e->len;
    }
    ask(port, x, {KWP_DEFINE_LIST, id, LIST_CLEAR}); // refused if there is none
    bmwExchange(port, request, n, BMW_REQUEST_GAP_MS, x);
    if (x.result == BmwResult::Ok && ask(port, x, {KWP_READ_BLOCK, id}) &&
        x.rxLen == (size_t)bytes + 7) {
      return true;
    }
    refusal_ = x.result == BmwResult::Refused ? x.rx[6] : 0xFF;
    return false;
  }

  // ---- Stretches of memory ----

  // Groups the values that are in no list by how close together they are in memory.
  void makeStretches() {
    uint8_t order[BMW_VALUES_MAX];
    uint8_t count = 0;
    for (uint8_t i = 0; i < valueCount_; i++) {
      if (values_[i].group == NONE && values_[i].entry->ram && !comesWithBlock(values_[i])) {
        uint8_t at = count++;
        for (; at > 0 && values_[order[at - 1]].entry->ram > values_[i].entry->ram; at--) {
          order[at] = order[at - 1];
        }
        order[at] = i;
      }
    }
    Group *g = nullptr;
    for (uint8_t i = 0; i < count; i++) {
      Value &v = values_[order[i]];
      const uint16_t end = v.entry->ram + v.entry->len;
      const bool joins = g && end - g->address <= BMW_STRETCH_MAX &&
                         g->start + (end - g->address) <= (int)sizeof(data_) &&
                         v.entry->ram - (g->address + g->bytes) <=
                             (v.tier == g->tier ? BMW_GAP_SAME_TIER : BMW_GAP_OTHER_TIER);
      if (!joins) {
        g = newGroup(v.entry->len);
        if (!g) {
          return;
        }
        g->address = v.entry->ram;
        groupCount_++;
      }
      v.group = groupCount_ - 1;
      v.offset = v.entry->ram - g->address;
      g->bytes = max<int>(g->bytes, end - g->address);
      g->tier = min<uint8_t>(g->tier, v.tier);
      dataUsed_ = g->start + g->bytes;
    }
  }

  // Whether the value's data block has to be read anyway, at least as often.
  bool comesWithBlock(const Value &v) const {
    if (v.tier == BMW_EVERY_PASS || v.tier == BMW_NOT_LOGGED || v.entry->ramOnly()) {
      return false;
    }
    for (uint8_t i = 0; i < valueCount_; i++) {
      const Value &o = values_[i];
      if (o.group == NONE && !o.entry->ram && o.entry->block == v.entry->block &&
          o.tier <= v.tier) {
        return true;
      }
    }
    return false;
  }

  // ---- Values ----

  // Reads the groups between two readings of one block, and marks the values that lie between them.
  void checkBlock(Stream &port, BmwExchange &x, uint8_t block, bool *matched) {
    uint8_t before[32];
    if (!ask(port, x, {KWP_READ_BLOCK, block}) || x.rxLen - 7 > sizeof(before)) {
      return;
    }
    const size_t len = x.rxLen - 7;
    memcpy(before, x.rx + 6, len);
    bool read_[BMW_GROUPS_MAX] = {};
    for (uint8_t i = 0; i < valueCount_; i++) {
      const Value &v = values_[i];
      if (v.entry->block == block && canCheck(v) && !matched[i] && !read_[v.group]) {
        read_[v.group] = true;
        read(v.group, port, x, BMW_REQUEST_GAP_MS, BMW_REPLY_TIMEOUT_MS);
      }
    }
    if (!ask(port, x, {KWP_READ_BLOCK, block}) || x.rxLen - 7 != len) {
      return;
    }
    for (uint8_t i = 0; i < valueCount_; i++) {
      const Value &v = values_[i];
      const PidCatalogEntry *e = v.entry;
      if (e->block != block || !canCheck(v) || !read_[v.group] || !groups_[v.group].fresh ||
          (size_t)e->first + e->len > len) {
        continue;
      }
      const int32_t a = bmwRaw(e, before + e->first), b = bmwRaw(e, x.rx + 6 + e->first);
      const int32_t low = min(a, b), high = max(a, b), now = raw(v);
      // A list from data blocks has the right values, so this only tells whether they are in the
      // right places. Knock and ignition values change too fast for a close comparison.
      const int32_t part = listedFromBlock(v) ? 4 : 20;
      const int32_t slack = max<int32_t>(2, max(abs(low), abs(high)) / part);
      matched[i] |= now >= low - slack && now <= high + slack;
    }
  }

  // The ECU's memory holds the low byte first, unlike its data blocks.
  int32_t raw(const Value &v) const {
    const uint8_t *p = data_ + groups_[v.group].start + v.offset;
    const uint8_t swapped[2] = {p[v.entry->len - 1], p[0]};
    return bmwRaw(v.entry, swapped);
  }

  ListStyle style_ = {false, false};
  Value values_[BMW_VALUES_MAX];
  Group groups_[BMW_GROUPS_MAX];
  uint8_t data_[255];
  uint8_t valueCount_ = 0, groupCount_ = 0, dataUsed_ = 0, failures_ = 0, refusal_ = 0;
  bool active_ = false, checkedRunning_ = false;
};
