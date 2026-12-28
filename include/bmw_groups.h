#pragma once

#include "bmw_params.h"

// Reads many BMW values with few requests, for BMW logging.
//
// The ECU waits about 36 ms before every reply, so what costs time is the number of requests.
// Values are therefore read in groups, one request each. There are two kinds of group:
// - A list that the ECU sends as a data block of our own. The ECU is told where each value is, and
//   forgets it when the session ends. Fastest, because the values can be anywhere. It takes places in
//   its memory or bytes of its data blocks, but not both in one list. Memory is tried first. If a value
//   is left over, because its place was not found, a list of data block bytes is tried.
// - A stretch of the ECU's memory with several values in it. Used if the ECU refuses the list.
//   There is never both, because the ECU refuses to read stretches during a session.
// Nothing is written to the places the values are read from.
//
// The memory places belong to one software version, so each value is compared with its data block
// before it is used. Values that do not match, or fit in no group, are left to the data blocks.

constexpr uint8_t BMW_VALUES_MAX = 50;
constexpr uint8_t BMW_GROUPS_MAX = 14;
constexpr uint8_t BMW_LIST_MAX = 42;         // memory places; more do not fit in one request
constexpr uint8_t BMW_SPANS_MAX = 50;        // the same for data block bytes
constexpr uint8_t BMW_SPAN_BYTES_MAX = 40;   // in one entry of a list; the longest tried on the car
constexpr uint8_t BMW_LIST_BYTES_MAX = 250;  // in the reply
constexpr uint8_t BMW_LIST_MIN = 4;          // with fewer, stretches are as fast
constexpr uint8_t BMW_STRETCH_MAX = 128;     // bytes; the longest read tried on the car
constexpr uint8_t BMW_GROUP_FAILURES = 3;    // reads in a row
constexpr uint8_t BMW_GROUP_CHECKS = 5;      // tries, because values can change during a check

// Reading a byte costs 1.15 ms and a request about 54 ms, so reading over a gap can be cheaper than
// a second request. Less so if the values on the other side are needed less often.
constexpr uint8_t BMW_GAP_SAME_TIER = 46;
constexpr uint8_t BMW_GAP_OTHER_TIER = 16;

constexpr uint16_t BMW_RAM_START = 0xC000;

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
    refusedSize_ = 0;
    ask(port, x, {KWP_OPEN_SESSION, BMW_STANDARD_SESSION});
    if (x.result == BmwResult::Silent) { // no use waiting for every other request too
      return false;
    }
    findAddresses(port, x);
    if (startList(port, x, false)) {
      const uint8_t left = leftOver();
      if (!left || (startList(port, x, true) && leftOver() < left) || startList(port, x, false)) {
        return true;
      }
    }
    stop(port, x);
    clearGroups();
    byBlock_ = false;
    makeStretches();
    check(port, x);
    return active_;
  }

  // Compares the values with their data blocks. Without engine speed and MAP, no group is used.
  void check(Stream &port, BmwExchange &x) {
    bool matched[BMW_VALUES_MAX] = {};
    for (uint8_t attempt = 0; attempt < BMW_GROUP_CHECKS; attempt++) {
      if (attempt == 2 && !(matched[0] && matched[1])) {
        break; // another software version
      }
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
      v.trusted = canCheck(v) ? matched[i] && (v.entry->ram || byBlock_ || tableProven(v, matched))
                              : v.group != NONE && groups_[v.group].fresh;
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
    if (g.isList) {
      const uint8_t request[] = {KWP_READ_BLOCK, BMW_OWN_BLOCK};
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

  // Has the ECU forget the list.
  void stop(Stream &port, BmwExchange &x) {
    ask(port, x, {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_CLEAR});
    ask(port, x, {KWP_CLOSE_SESSION});
    active_ = false;
  }

  bool active() const { return active_; }
  bool usesList() const { return groupCount_ && groups_[0].isList; }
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
    if (refusedSize_) {
      out.printf("A list of %u %s did not work (code %02X, FF = no answer or wrong length)\n",
                 refusedSize_, refusedByBlock_ ? "data block bytes" : "memory places", refusal_);
    }
    for (uint8_t i = 0; i < tableCount_; i++) {
      const Table &t = tables_[i];
      out.printf("Address table of block %02X: %u bytes, code %02X%s\n", t.block, t.bytes, t.code,
                 t.code ? "" : t.agrees ? ", as expected" : ", nothing to compare it with");
    }
    for (uint8_t g = 0; g < groupCount_; g++) {
      if (groups_[g].isList) {
        out.print(byBlock_ ? "List by data block" : "List");
      } else {
        out.printf("Memory %04X", groups_[g].address);
      }
      out.printf(", %u bytes, priority %u:\n", groups_[g].bytes, groups_[g].tier);
      for (uint8_t i = 0; i < valueCount_; i++) {
        const Value &v = values_[i];
        if (v.group == g) {
          out.printf("  %s at %04X = %ld%s\n", v.entry->name, v.address, (long)raw(v),
                     !groups_[g].fresh ? ", could not be read"
                     : !v.trusted      ? ", does not match its data block"
                     : canCheck(v)     ? ""
                                       : ", not checked");
        }
      }
    }
    out.print("From data blocks:");
    for (uint8_t i = 0; i < valueCount_; i++) {
      const Value &v = values_[i];
      if (v.group == NONE) {
        out.printf(" %s", v.entry->name);
        if (!v.address) {
          out.printf(" (table: %04X)", v.tableEntry);
        }
      }
    }
    out.println();
  }

private:
  struct Value {
    const PidCatalogEntry *entry;
    BmwTier tier;
    uint16_t address; // 0 if unknown
    uint16_t tableEntry; // what the ECU's table has for it, also if that is not a usable address
    uint8_t group;
    uint8_t offset; // in the group
    bool tableAgrees; // the ECU's table that the address is from also holds one from the catalog
    bool trusted;
  };
  struct Group {
    bool isList;
    uint16_t address; // if it is a stretch
    uint8_t start;    // in data_
    uint8_t bytes;
    uint8_t tier; // of its most wanted value
    bool fresh;
  };
  struct Table { // an address table of the ECU, for the report
    uint8_t block;
    uint8_t bytes;
    uint8_t code; // 0 if it was read, otherwise as refusal_
    bool agrees;
  };
  struct Span { // an entry of a list of data block bytes
    uint8_t block;
    uint8_t byte; // counted from 1
    uint8_t bytes;
    uint16_t address; // 0 if unknown
  };
  // On/off flags are left out, so they come from their data block. The place in memory that the ECU's
  // table names for them is only a copy, which it fills when that block is requested.
  void add(const PidCatalogEntry *entry, BmwTier tier) {
    if (entry->block && !entry->mask && !find(entry) && valueCount_ < BMW_VALUES_MAX) {
      values_[valueCount_++] = {entry, tier, entry->ram, 0, NONE, 0, false, false};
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

  // Whether the table that the address is from is the right one. A match of zeros does not show that,
  // and a knock correction that is always 0 would be a dangerous mistake.
  bool tableProven(const Value &v, const bool *matched) const {
    bool proven = v.tableAgrees;
    for (uint8_t i = 0; i < valueCount_ && !proven; i++) {
      const Value &o = values_[i];
      proven = matched[i] && !o.entry->ram && o.entry->block == v.entry->block && raw(o) != 0;
    }
    return proven;
  }

  static bool canCheck(const Value &v) {
    return v.group != NONE && !v.entry->ramOnly() && !v.entry->ramNoisy;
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
    g = {false, 0, dataUsed_, 0, BMW_NOT_LOGGED, false};
    return &g;
  }

  // ---- The list ----

  // Finds the memory places that are not in the catalog, in the ECU's own tables. For each data
  // block it has a table of where every byte comes from. A list that names byte n of a block starts
  // at the place in entry n of that table. Entry 0 is just before the table, and leads to the table of
  // the next block: 4 other bytes, then one address for each byte of that block, low byte first.
  void findAddresses(Stream &port, BmwExchange &x) {
    tableCount_ = 0;
    for (uint8_t i = 0; i < valueCount_; i++) {
      bool wanted = !values_[i].entry->ram;
      for (uint8_t j = 0; j < i && wanted; j++) { // unless this block is already done
        wanted = values_[j].entry->ram || values_[j].entry->block != values_[i].entry->block;
      }
      if (wanted) {
        findAddresses(port, x, values_[i].entry->block);
      }
    }
  }

  void findAddresses(Stream &port, BmwExchange &x, uint8_t block) {
    // Read as far as the last value wanted, and at least up to one with a known place to compare.
    uint8_t bytes = 0, known = 0xFF;
    for (uint8_t i = 0; i < valueCount_; i++) {
      const PidCatalogEntry &e = *values_[i].entry;
      if (e.block == block && !e.ram) {
        bytes = max<uint8_t>(bytes, e.first + e.len);
      }
    }
    for (const PidCatalogEntry &e : BMW_CATALOG) {
      if (e.block == block && e.ram) {
        known = min<uint8_t>(known, e.first + e.len);
      }
    }
    if (known != 0xFF) {
      bytes = max(bytes, known);
    }
    constexpr uint8_t SAFE_BYTES = (BMW_SPAN_BYTES_MAX - 4) / 2;
    Table table = {block, bytes, 0, false};
    if (!readTable(port, x, table) && bytes > SAFE_BYTES) {
      table.bytes = SAFE_BYTES;
      readTable(port, x, table);
    }
    if (!table.code) {
      useTable(x.rx + 6 + 4, table);
    }
    if (tableCount_ < sizeof(tables_) / sizeof(tables_[0])) {
      tables_[tableCount_++] = table;
    }
  }

  bool readTable(Stream &port, BmwExchange &x, Table &table) {
    const uint8_t size = 4 + 2 * table.bytes;
    const uint8_t request[] = {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_FROM_BLOCK, 1, size,
                               (uint8_t)(table.block - 1), 0};
    table.code = defineList(port, x, request, sizeof(request), size);
    return !table.code;
  }

  // Takes the addresses out of a table. One that makes no sense is only left out if another one shows
  // that this is the right table. Otherwise the whole table is.
  void useTable(const uint8_t *data, Table &table) {
    auto entry = [&](uint8_t n) -> uint16_t { return data[2 * n] | data[2 * n + 1] << 8; };
    auto addressOf = [&](const PidCatalogEntry &e) -> uint16_t {
      const uint16_t address = entry(e.first + e.len - 1); // the low byte comes last in a block
      const bool valid = address >= BMW_RAM_START && (e.len == 1 || entry(e.first) == address + 1);
      return valid ? address : 0;
    };
    auto covers = [&](const PidCatalogEntry &e) {
      return e.block == table.block && e.first + e.len <= table.bytes;
    };
    bool allValid = true;
    for (const PidCatalogEntry &e : BMW_CATALOG) {
      if (covers(e)) {
        allValid &= addressOf(e) != 0;
        table.agrees |= e.ram && addressOf(e) == e.ram;
      }
    }
    for (uint8_t i = 0; i < valueCount_; i++) {
      Value &v = values_[i];
      if (covers(*v.entry) && !v.entry->ram) {
        v.tableEntry = entry(v.entry->first + v.entry->len - 1);
        v.address = allValid || table.agrees ? addressOf(*v.entry) : 0;
        v.tableAgrees = table.agrees;
      }
    }
  }

  // Describes a list in one request, because the ECU refuses to add to a list. Then reads it to see
  // whether all its bytes come back. Returns 0, or why it did not work: the ECU's code, or FF for no
  // answer or the wrong length.
  uint8_t defineList(Stream &port, BmwExchange &x, const uint8_t *request, uint8_t len,
                     uint8_t bytes) {
    ask(port, x, {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_CLEAR}); // refused if there is none
    bmwExchange(port, request, len, BMW_REQUEST_GAP_MS, x);
    if (x.result == BmwResult::Ok && ask(port, x, {KWP_READ_BLOCK, BMW_OWN_BLOCK}) &&
        x.rxLen == (size_t)bytes + 7) {
      return 0;
    }
    return x.result == BmwResult::Refused ? x.rx[6] : 0xFF;
  }

  // Sets up one list and checks it. Returns whether it can be used.
  bool startList(Stream &port, BmwExchange &x, bool byBlock) {
    clearGroups();
    byBlock_ = byBlock;
    if (!(byBlock ? makeBlockList(port, x) : makeList(port, x))) {
      return false;
    }
    check(port, x);
    return active_;
  }

  // How many logged values are not in the list, or not usable from it.
  uint8_t leftOver() const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < valueCount_; i++) {
      const Value &v = values_[i];
      n += v.tier != BMW_NOT_LOGGED && (v.group == NONE || !v.trusted);
    }
    return n;
  }

  // Makes a list that names bytes of data blocks. The ECU looks up where they are. An entry can be
  // longer than its value, and then goes on into the memory after it. That is how values that are in no
  // data block are reached: from the closest one before them that is in one.
  bool makeBlockList(Stream &port, BmwExchange &x) {
    Span spans[BMW_SPANS_MAX];
    uint8_t spanOf[BMW_VALUES_MAX];
    uint8_t count = 0;
    auto extraBytes = [](uint16_t start, uint8_t bytes, const Value &v) -> uint8_t {
      const int end = v.address + v.entry->len - start;
      return !start || v.address < start || end > BMW_SPAN_BYTES_MAX ? NONE : max(end - bytes, 0);
    };
    for (bool ramOnly : {false, true}) {
      for (uint8_t i = 0; i < valueCount_; i++) {
        const Value &v = values_[i];
        const PidCatalogEntry &e = *v.entry;
        if (e.ramOnly() != ramOnly) {
          continue;
        }
        uint8_t best = NONE, extra = ramOnly ? NONE : 1; // others only join if they are in already
        for (uint8_t s = 0; s < count && v.address; s++) {
          const uint8_t n = extraBytes(spans[s].address, spans[s].bytes, v);
          if (n < extra) {
            extra = n;
            best = s;
          }
        }
        Span added = {e.block, (uint8_t)(e.first + e.len), e.len, v.address};
        if (ramOnly) {
          added.bytes = 0;
          for (const PidCatalogEntry &a : BMW_CATALOG) {
            const uint8_t n = a.ramOnly() ? NONE : extraBytes(a.ram, 0, v);
            if (n < extra) {
              extra = n;
              best = NONE;
              added = {a.block, (uint8_t)(a.first + a.len), n, a.ram};
            }
          }
        }
        if (best != NONE) {
          spans[best].bytes += extra;
        } else if (added.bytes && count < BMW_SPANS_MAX) {
          best = count++;
          spans[best] = added;
        }
        spanOf[i] = best;
      }
    }

    uint8_t request[2 + 5 * BMW_SPANS_MAX] = {KWP_DEFINE_LIST, BMW_OWN_BLOCK};
    uint8_t starts[BMW_SPANS_MAX];
    uint8_t n = 2;
    uint16_t bytes = 0;
    for (uint8_t s = 0; s < count; s++) {
      const uint8_t item[] = {LIST_FROM_BLOCK, (uint8_t)(bytes + 1), spans[s].bytes, spans[s].block,
                              spans[s].byte};
      memcpy(request + n, item, sizeof(item));
      n += sizeof(item);
      starts[s] = bytes;
      bytes += spans[s].bytes;
      if (bytes > BMW_LIST_BYTES_MAX) {
        return false;
      }
    }
    if (const uint8_t code = defineList(port, x, request, n, bytes)) {
      refusedSize_ = count;
      refusedByBlock_ = true;
      refusal_ = code;
      return false;
    }
    addList(bytes);
    for (uint8_t i = 0; i < valueCount_; i++) {
      Value &v = values_[i];
      if (spanOf[i] != NONE) {
        const Span &s = spans[spanOf[i]];
        v.group = 0;
        v.offset = starts[spanOf[i]] + (v.address && s.address ? v.address - s.address : 0);
      }
    }
    return true;
  }

  // Makes the longest list that the ECU accepts, with the most wanted values first.
  bool makeList(Stream &port, BmwExchange &x) {
    uint8_t order[BMW_VALUES_MAX] = {0, 1}; // engine speed and MAP
    uint8_t count = 2;
    for (BmwTier tier : {BMW_EVERY_PASS, BMW_OFTEN, BMW_SELDOM}) {
      for (bool ramOnly : {true, false}) { // the others can also come from a data block
        for (uint8_t i = 2; i < valueCount_; i++) {
          if (values_[i].tier == tier && values_[i].entry->ramOnly() == ramOnly &&
              values_[i].address) {
            order[count++] = i;
          }
        }
      }
    }
    if (tryList(port, x, order, min(count, BMW_LIST_MAX))) {
      return true;
    }
    for (uint8_t size : {36, 32, 28, 24, 20, 16, 12, 10, 8, 6, 4}) {
      if (size < min(count, BMW_LIST_MAX) && size >= BMW_LIST_MIN && tryList(port, x, order, size)) {
        return true;
      }
    }
    return false;
  }

  bool tryList(Stream &port, BmwExchange &x, const uint8_t *order, uint8_t count) {
    uint8_t request[2 + 6 * BMW_LIST_MAX] = {KWP_DEFINE_LIST, BMW_OWN_BLOCK};
    uint8_t n = 2;
    uint8_t bytes = 0;
    for (uint8_t i = 0; i < count; i++) {
      const Value &v = values_[order[i]];
      const uint8_t item[] = {LIST_FROM_MEMORY, (uint8_t)(bytes + 1), v.entry->len,
                              0, (uint8_t)(v.address >> 8), (uint8_t)(v.address & 0xFF)};
      memcpy(request + n, item, sizeof(item));
      n += sizeof(item);
      bytes += v.entry->len;
    }
    if (const uint8_t code = defineList(port, x, request, n, bytes)) {
      refusedSize_ = count;
      refusedByBlock_ = false;
      refusal_ = code;
      return false;
    }
    addList(bytes);
    for (uint8_t i = 0, offset = 0; i < count; i++) {
      Value &v = values_[order[i]];
      v.group = 0;
      v.offset = offset;
      offset += v.entry->len;
    }
    return true;
  }

  // Makes the list the only group.
  void addList(uint8_t bytes) {
    Group &g = *newGroup(bytes); // there are no others yet, so there is room
    g.isList = true;
    g.bytes = bytes;
    dataUsed_ = bytes;
    groupCount_ = 1;
  }

  // ---- Stretches of memory ----

  // Groups the values by how close together they are in memory. Only for places in the catalog: the
  // others are scattered, and faster to get from a data block.
  void makeStretches() {
    uint8_t order[BMW_VALUES_MAX];
    uint8_t count = 0;
    for (uint8_t i = 0; i < valueCount_; i++) {
      if (values_[i].entry->ram && !comesWithBlock(values_[i])) {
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
      if (!o.entry->ram && o.entry->block == v.entry->block &&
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
      // The ECU's own table is right about what a value is, so for those places a rough check is
      // enough. Several of them change too fast for a close one.
      const int32_t part = e->ram ? 20 : 4;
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

  Value values_[BMW_VALUES_MAX];
  Group groups_[BMW_GROUPS_MAX];
  uint8_t data_[255];
  uint8_t valueCount_ = 0, groupCount_ = 0, dataUsed_ = 0, failures_ = 0;
  uint8_t refusedSize_ = 0, refusal_ = 0;
  bool refusedByBlock_ = false;
  bool byBlock_ = false; // the list names data block bytes
  Table tables_[8];
  uint8_t tableCount_ = 0;
  bool active_ = false, checkedRunning_ = false;
};
