#pragma once

#include <Arduino.h>
#include <string.h>

// Catalog of parameters the SD config file can name, and how to scale them.
// Settings you are likely to change (fast list, lambda curve, screen decimals...) are at the
// top of src/main.cpp, not here. Only edit this file to add a new OBD-II parameter:
//   1. add a row to PID_CATALOG (name, mode 0x01 PID, payload bytes),
//   2. add its formula to scalePid(), and
//   3. count it in PID_PAGES.

struct PidCatalogEntry {
  const char *name;
  uint8_t pid;
  uint8_t len; // response payload size in bytes (1 or 2); 0 = analog input, not a K-line PID

  // Only for BMW logging (see bmw_params.h). block 0 means a standard PID or an analog input.
  uint8_t block = 0;
  uint8_t first = 0; // first byte in the block's payload
  bool isSigned = false;
  float factor = 0;
  float offset = 0;
  uint8_t decimals = 0; // kept in the log; the screen shows one fewer
  uint8_t mask = 0;     // set for on/off flags
  uint16_t ram = 0;     // where the ECU's memory holds it, if known (see bmw_groups.h)
  bool ramNoisy = false; // changes with every spark, so it can't be compared with its block

  bool ramOnly() const { return ram && first == 0xFF; }
};

// Pseudo-PIDs for the external lambda sensor, measured on GPIO35 (see board.h), not the K-line.
constexpr uint8_t PID_ANALOG_LAMBDA = 0xFE;       // sensor volts
constexpr uint8_t PID_ANALOG_LAMBDA_RATIO = 0xFD; // lambda
constexpr uint8_t PID_ANALOG_AFR = 0xFC;          // air-fuel ratio

// A page of the parameter picker on the device: the next count entries of a catalog.
struct PickPage {
  const char *title;
  uint8_t count;
};

// The order is that of the picker, three to a row.
constexpr PidCatalogEntry PID_CATALOG[] = {
    {"RPM", 0x0C, 2},       {"Load", 0x04, 1},   {"Speed", 0x0D, 1},
    {"MAP", 0x0B, 1},       {"MAF", 0x10, 2},    {"IAT", 0x0F, 1},
    {"Throttle", 0x11, 1},  {"Timing", 0x0E, 1}, {"Cool", 0x05, 1},
    {"STFT1", 0x06, 1},     {"LTFT1", 0x07, 1},  {"FuelSys", 0x03, 2},
    {"STFT2", 0x08, 1},     {"LTFT2", 0x09, 1},  {"LAMBDA", PID_ANALOG_LAMBDA_RATIO, 0},
    {"AFR", PID_ANALOG_AFR, 0}, {"LAMBDA_V", PID_ANALOG_LAMBDA, 0},
};
constexpr uint8_t PID_CATALOG_SIZE = sizeof(PID_CATALOG) / sizeof(PID_CATALOG[0]);
constexpr PickPage PID_PAGES[] = {{"ENGINE, AIR AND FUEL", 17}};

// Whether the pages cover a catalog exactly, with no more than most entries on any of them.
template <size_t N>
constexpr bool pagesHold(const PickPage (&pages)[N], uint8_t size, uint8_t most, size_t i = 0) {
  return i == N ? size == 0
                : pages[i].count <= most && pages[i].count <= size &&
                      pagesHold(pages, size - pages[i].count, most, i + 1);
}

// Case-insensitive lookup of a parameter name.
inline const PidCatalogEntry *findInCatalog(const PidCatalogEntry *catalog, uint8_t size,
                                            const char *name) {
  for (uint8_t i = 0; i < size; i++) {
    if (strcasecmp(name, catalog[i].name) == 0) {
      return &catalog[i];
    }
  }
  return nullptr;
}

inline bool isAnalogPid(const PidCatalogEntry *entry) { return entry->len == 0; }

// ------------------------------------------------------------ fixed point ----
// Every value is held as an integer scaled by 10^decimals, so 1234 with 1 decimal is 123.4.
// K-line values carry tenths, with exceptions listed in valueDecimals().

constexpr uint8_t KLINE_VALUE_DECIMALS = 1;

inline uint8_t valueDecimals(const PidCatalogEntry *entry) {
  if (entry->block) {
    return entry->decimals;
  }
  switch (entry->pid) {
  case 0x03: // fuel system status is a code, not a measurement
    return 0;
  case PID_ANALOG_LAMBDA: // millivolts
  case PID_ANALOG_LAMBDA_RATIO:
    return 3;
  case PID_ANALOG_AFR:
  case 0x10: // MAF: the PID itself resolves 0.01 g/s
    return 2;
  default:
    return KLINE_VALUE_DECIMALS;
  }
}

inline int32_t pow10i(uint8_t decimals) {
  int32_t p = 1;
  while (decimals--) {
    p *= 10;
  }
  return p;
}

// Integer division rounded to nearest, halves away from zero.
inline int32_t divRound(int32_t num, int32_t den) {
  return num >= 0 ? (num + den / 2) / den : -((-num + den / 2) / den);
}

// Writes a fixed-point value rounded to outDecimals places (0 = whole number).
inline int formatFixed(int32_t value, uint8_t decimals, uint8_t outDecimals, char *buf,
                       size_t size) {
  if (outDecimals > decimals) {
    outDecimals = decimals;
  }
  value = divRound(value, pow10i(decimals - outDecimals));
  const char *sign = value < 0 ? "-" : "";
  uint32_t mag = value < 0 ? (uint32_t)(-value) : (uint32_t)value;
  if (outDecimals == 0) {
    return snprintf(buf, size, "%s%lu", sign, (unsigned long)mag);
  }
  uint32_t p = pow10i(outDecimals);
  return snprintf(buf, size, "%s%lu.%0*lu", sign, (unsigned long)(mag / p), (int)outDecimals,
                  (unsigned long)(mag % p));
}

// ---------------------------------------------------------------- scaling ----
// Standard mode-0x01 formulas (SAE J1979 / ISO 9141-2), returned as fixed point with
// valueDecimals() places: usually tenths of the unit.
// raw is the payload as one integer (A for 1-byte, A*256+B for 2-byte PIDs).
inline int32_t scalePid(uint8_t pid, uint16_t raw) {
  const int32_t r = raw;
  switch (pid) {
  case 0x03: // Fuel system status, bank 1       A (B is bank 2)
             // 1 open loop, not warm yet; 2 closed loop; 4 open loop, load or fuel cut;
             // 8 open loop, fault; 16 closed loop, O2 sensor fault
    return r >> 8;
  case 0x04: // Calculated engine load, %       A*100/255
  case 0x11: // Throttle position, %            A*100/255
    return divRound(r * 1000, 255);
  case 0x05: // Coolant temp, degC              A-40
  case 0x0F: // Intake air temperature, degC    A-40
    return (r - 40) * 10;
  case 0x06:
  case 0x07:
  case 0x08:
  case 0x09: // Fuel trims, %                   (A-128)*100/128
    return divRound((r - 128) * 1000, 128);
  case 0x0B: // Intake manifold pressure, kPa   A
  case 0x0D: // Vehicle speed, km/h             A
    return r * 10;
  case 0x0C: // Engine speed, RPM               (A*256+B)/4
    return divRound(r * 10, 4);
  case 0x0E: // Timing advance, deg before TDC  A/2-64
    return r * 5 - 640;
  case 0x10: // MAF air flow rate, g/s          (A*256+B)/100
    return r; // already in hundredths
  default: // Unrecognized PID: raw payload unscaled.
    return r * 10;
  }
}
