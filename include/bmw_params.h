#pragma once

#include <math.h>

#include "bmw_diag.h"
#include "pids.h"

// Parameters for BMW logging, and how to find and scale them in the ECU's data blocks.
// One request returns a whole block, so extra values from a block already being read are free.
//
// Names shared with PID_CATALOG use the same units, so logs from both modes line up.
// Checked against BMW's ISTA on a 2006 R53, except where marked; see NOTES_bmw_kline.md.
// Columns: name, 0, bytes, block, first payload byte, signed, factor, offset, decimals, bit mask,
// memory address, noisy. Entries without a data block are known only from the ECU's memory.
//
// The order is that of the picker on the device, three to a row, split into BMW_PAGES.
constexpr PidCatalogEntry BMW_CATALOG[] = {
    // Engine and air
    {"RPM", 0, 2, 0x18, 2, false, 1.0f, 0.0f, 0, 0, 0xC950},
    {"Load", 0, 1, 0x18, 9, false, 0.39215686f, 0.0f, 1, 0, 0xC40F}, // %
    {"Speed", 0, 1, 0x18, 1, false, 1.0f, 0.0f, 0, 0, 0xC5F8}, // km/h
    {"AirMass", 0, 2, 0x16, 0, false, 0.25f, 0.0f, 2, 0, 0xC9AC}, // kg/h, calculated by the ECU
    {"MAP", 0, 2, 0x13, 2, false, 0.0036621653f, 0.0f, 1, 0, 0xC9B8}, // kPa absolute, after the charger
    {"IAT", 0, 1, 0x13, 1, false, 0.75f, -48.0f, 1, 0, 0xC583}, // degC
    {"MAPset", 0, 2, 0x16, 2, false, 0.0036621653f, 0.0f, 1, 0, 0xCB90},
    {"MAPup", 0, 2, 0x13, 4, false, 0.0036621653f, 0.0f, 1, 0, 0xE4BE}, // kPa, between throttle and charger
    {"MAPupSet", 0, 2, 0x16, 4, false, 0.0036621653f, 0.0f, 1, 0, 0xCB92},
    {"Pedal", 0, 1, 0x13, 17, false, 0.39215686f, 0.0f, 1, 0, 0xC56B}, // %
    {"ThrDeg", 0, 2, 0x13, 10, false, 0.001823f, 0.0f, 2},    // throttle sensor 1, degrees
    {"ThrPos", 0, 1, 0x13, 14, false, 0.46862745f, 0.0f, 1}, // degrees, coarser than ThrDeg
    {"ThrSet", 0, 2, 0x16, 6, false, 0.001823f, 0.0f, 2, 0, 0xCB8E},
    {"IdleSet", 0, 2, 0x16, 20, false, 1.0f, 0.0f, 0},        // rpm
    {"Cool", 0, 1, 0x13, 0, false, 0.75f, -48.0f, 1, 0, 0xC580}, // degC
    {"Battery", 0, 1, 0x18, 0, false, 0.11294118f, 0.0f, 2, 0, 0xC5EF}, // V
    {"Altern", 0, 2, 0x11, 5, false, 0.001525902f, 0.0f, 1}, // % alternator load
    {"AcPress", 0, 2, 0x13, 8, false, 0.15686275f, 0.0f, 1}, // bar
    // Fuel
    {"InjTime", 0, 2, 0x19, 4, false, 0.0039999542f, 0.0f, 3, 0, 0xCBEC}, // ms; 0xCBAC stays 0 in cranking
    {"InjPre", 0, 2, 0x19, 0, false, 0.016f, 0.0f, 3}, // ms, maybe the priming pulse (unconfirmed)
    {"LAMBDA", PID_ANALOG_LAMBDA_RATIO, 0},
    {"AFR", PID_ANALOG_AFR, 0},
    {"LAMBDA_V", PID_ANALOG_LAMBDA, 0},
    {"O2pre", 0, 2, 0x13, 18, false, 0.004887586f, 0.0f, 3}, // V, before the cat
    {"O2post", 0, 2, 0x13, 20, false, 0.004887586f, 0.0f, 3}, // V, after the cat
    {"STFT1", 0, 2, 0x17, 0, true, 0.001525902f, 0.0f, 1},    // %
    {"STFTavg", 0, 2, 0x17, 2, true, 0.001525902f, 0.0f, 1}, // %
    {"ClLoop", 0, 1, 0x11, 2, false, 1.0f, 0.0f, 0, 0x02, 0xC4B1}, // 1 = O2 control on; the memory is a copy
    {"LTFTadd", 0, 2, 0x17, 6, true, 0.004f, 0.0f, 3, 0, 0xC928}, // ms, 0 off idle
    {"LTFTmul", 0, 2, 0x17, 10, true, 0.001525902f, 0.0f, 1, 0, 0xC926}, // %, 0 at idle
    {"Purge", 0, 1, 0x18, 8, false, 0.39215686f, 0.0f, 1, 0, 0xC359},    // %, probably the tank vent valve
    // Ignition
    {"Ign1", 0, 1, 0x14, 9, false, -0.375f, 72.0f, 2}, // deg before TDC, by cylinder
    {"Ign2", 0, 1, 0x14, 10, false, -0.375f, 72.0f, 2},
    {"Ign3", 0, 1, 0x14, 11, false, -0.375f, 72.0f, 2},
    {"Ign4", 0, 1, 0x14, 12, false, -0.375f, 72.0f, 2},
    {"Ign", 0, 1, BMW_OWN_BLOCK, 0xFF, false, 0.375f, -23.625f, 2, 0, 0xC416}, // deg, all cylinders
    {"IgnSet", 0, 1, 0x14, 13, false, 0.375f, -23.625f, 2, 0, 0xC418}, // reads 72 for most of off idle
    // Knock, a row for each cylinder. The ECU keeps cylinder 1 first, then the others in an order taken to
    // be the firing order: 1, 3, 4, 2. Its data blocks only have the values of cylinder 1.
    {"KnkCor1", 0, 2, 0x14, 2, true, 0.001459144f, 0.0f, 2, 0, 0xC8DE}, // deg; negative = timing pulled
    {"KnkLvl1", 0, 1, 0x14, 8, false, 1.0f, 0.0f, 0, 0, 0xC460, true}, // background noise, not a count
    {"KnkEn1", 0, 2, 0x14, 6, false, 1.0f, 0.0f, 0, 0, 0xC8EA, true}, // energy of the last combustion
    {"KnkCor2", 0, 2, BMW_OWN_BLOCK, 0xFF, true, 0.001459144f, 0.0f, 2, 0, 0xC8E4},
    {"KnkLvl2", 0, 1, BMW_OWN_BLOCK, 0xFF, false, 1.0f, 0.0f, 0, 0, 0xC463, true},
    {"KnkEn2", 0, 2, BMW_OWN_BLOCK, 0xFF, false, 1.0f, 0.0f, 0, 0, 0xC8F0, true},
    {"KnkCor3", 0, 2, BMW_OWN_BLOCK, 0xFF, true, 0.001459144f, 0.0f, 2, 0, 0xC8E0},
    {"KnkLvl3", 0, 1, BMW_OWN_BLOCK, 0xFF, false, 1.0f, 0.0f, 0, 0, 0xC461, true},
    {"KnkEn3", 0, 2, BMW_OWN_BLOCK, 0xFF, false, 1.0f, 0.0f, 0, 0, 0xC8EC, true},
    {"KnkCor4", 0, 2, BMW_OWN_BLOCK, 0xFF, true, 0.001459144f, 0.0f, 2, 0, 0xC8E2},
    {"KnkLvl4", 0, 1, BMW_OWN_BLOCK, 0xFF, false, 1.0f, 0.0f, 0, 0, 0xC462, true},
    {"KnkEn4", 0, 2, BMW_OWN_BLOCK, 0xFF, false, 1.0f, 0.0f, 0, 0, 0xC8EE, true},
    {"KnkCorAv", 0, 2, BMW_OWN_BLOCK, 0xFF, true, 0.001459144f, 0.0f, 2, 0, 0xC8E6}, // of all cylinders
    {"KnkStart", 0, 1, 0x14, 4, false, 1.0f, 0.0f, 0},        // knock window, degrees
    {"KnkLen", 0, 1, 0x14, 5, false, 1.0f, 0.0f, 0},
    {"KnockV", 0, 2, 0x14, 0, false, 0.00489f, 0.0f, 3}, // knock sensor, V
};
constexpr uint8_t BMW_CATALOG_SIZE = sizeof(BMW_CATALOG) / sizeof(BMW_CATALOG[0]);
constexpr PickPage BMW_PAGES[] = {
    {"ENGINE AND AIR", 18}, {"FUEL", 13}, {"IGNITION", 6}, {"KNOCK", 16}};

// Names used up to 6b7021b, which may still be in KCONFIG.TXT. Logs made then have them too.
struct RenamedParam {
  const char *before;
  const char *now;
};
constexpr RenamedParam BMW_RENAMED[] = {
    {"KnockCor", "KnkCor1"}, {"KnkCorA", "KnkCor3"},  {"KnkCorB", "KnkCor4"}, {"KnkCorC", "KnkCor2"},
    {"KnkCorD", "KnkCorAv"}, {"KnockLvl", "KnkLvl1"}, {"KnockEn", "KnkEn1"},
};

inline const char *bmwCurrentName(const char *name) {
  for (const RenamedParam &r : BMW_RENAMED) {
    if (strcasecmp(name, r.before) == 0) {
      return r.now;
    }
  }
  return name;
}

// The number at p, high byte first, before scaling.
inline int32_t bmwRaw(const PidCatalogEntry *entry, const uint8_t *p) {
  int32_t raw = entry->len == 2 ? p[0] << 8 | p[1] : p[0];
  if (entry->isSigned && raw > 32767) {
    raw -= 65536;
  }
  return raw;
}

// Converts to fixed point with valueDecimals() places.
inline int32_t bmwScale(const PidCatalogEntry *entry, int32_t raw) {
  if (entry->mask) {
    raw = (raw & entry->mask) != 0;
  }
  return lroundf((raw * entry->factor + entry->offset) * pow10i(entry->decimals));
}

// Reads one value out of a block's payload (the bytes after 61 <block>). Returns false if the block
// is too short to hold it.
inline bool bmwDecode(const PidCatalogEntry *entry, const uint8_t *payload, size_t len,
                      int32_t &value) {
  if ((size_t)entry->first + entry->len > len) {
    return false;
  }
  value = bmwScale(entry, bmwRaw(entry, payload + entry->first));
  return true;
}
