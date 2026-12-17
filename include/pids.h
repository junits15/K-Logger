#pragma once

#include <Arduino.h>
#include <string.h>

// Named parameters the SD config file can reference (OBD-II mode 0x01, SAE J1979).
// To add one, add an entry here and teach scalePid() how to scale it.
struct PidCatalogEntry {
  const char *name;
  uint8_t pid;
  uint8_t len; // response payload size in bytes (1 or 2); 0 = analog input, not a K-line PID
};

// Pseudo-PIDs for the external lambda sensor, measured on GPIO35 (see board.h), not the K-line.
constexpr uint8_t PID_ANALOG_LAMBDA = 0xFE;
constexpr uint8_t PID_ANALOG_LAMBDA_RATIO = 0xFD;
constexpr uint8_t PID_ANALOG_AFR = 0xFC;

struct LambdaCalibrationPoint {
  float voltage;
  float lambda;
};

// Default wideband curve: 0-5 V maps to lambda 0.50-1.50. Adjust to match the controller.
constexpr LambdaCalibrationPoint LAMBDA_CALIBRATION[] = {
    {0.500f, 0.741f}, {1.000f, 0.809f}, {1.500f, 0.876f}, {2.000f, 0.944f},
    {2.500f, 1.011f}, {3.000f, 1.078f}, {3.500f, 1.146f}, {4.000f, 1.213f},
    {4.500f, 1.281f}, {5.000f, 1.348f},
};
constexpr uint8_t LAMBDA_CALIBRATION_SIZE =
    sizeof(LAMBDA_CALIBRATION) / sizeof(LAMBDA_CALIBRATION[0]);
constexpr uint16_t GASOLINE_STOICH_AFR_CENTI = 1470;

inline uint16_t lambdaMilliFromVoltage(uint32_t millivolts) {
  const float voltage = millivolts / 1000.0f;
  if (voltage <= LAMBDA_CALIBRATION[0].voltage) {
    return (uint16_t)(LAMBDA_CALIBRATION[0].lambda * 1000.0f + 0.5f);
  }
  for (uint8_t i = 1; i < LAMBDA_CALIBRATION_SIZE; i++) {
    const LambdaCalibrationPoint &lower = LAMBDA_CALIBRATION[i - 1];
    const LambdaCalibrationPoint &upper = LAMBDA_CALIBRATION[i];
    if (voltage <= upper.voltage) {
      float lambda = lower.lambda + (voltage - lower.voltage) *
                                         (upper.lambda - lower.lambda) /
                                         (upper.voltage - lower.voltage);
      return (uint16_t)(lambda * 1000.0f + 0.5f);
    }
  }
  return (uint16_t)(LAMBDA_CALIBRATION[LAMBDA_CALIBRATION_SIZE - 1].lambda * 1000.0f + 0.5f);
}

constexpr PidCatalogEntry PID_CATALOG[] = {
    {"Load", 0x04, 1},  {"Cool", 0x05, 1},  {"STFT1", 0x06, 1},
    {"LTFT1", 0x07, 1}, {"STFT2", 0x08, 1}, {"LTFT2", 0x09, 1},
    {"MAP", 0x0B, 1},   {"RPM", 0x0C, 2},   {"Speed", 0x0D, 1},
    {"Timing", 0x0E, 1}, {"IAT", 0x0F, 1},  {"MAF", 0x10, 2},
    {"Throttle", 0x11, 1},
    {"LAMBDA_V", PID_ANALOG_LAMBDA, 0},
    {"LAMBDA", PID_ANALOG_LAMBDA_RATIO, 0},
    {"AFR", PID_ANALOG_AFR, 0},
};
constexpr uint8_t PID_CATALOG_SIZE = sizeof(PID_CATALOG) / sizeof(PID_CATALOG[0]);

// Used for a freshly generated config file and as the fallback without an SD card.
constexpr const char *DEFAULT_PARAM_NAMES[] = {"RPM",   "Load",  "MAP",
                                                "STFT1", "LTFT1", "Speed",
                                                "LAMBDA_V", "LAMBDA", "AFR"};
constexpr uint8_t DEFAULT_PARAM_COUNT =
    sizeof(DEFAULT_PARAM_NAMES) / sizeof(DEFAULT_PARAM_NAMES[0]);

// Case-insensitive lookup of a parameter name.
inline const PidCatalogEntry *findPidInCatalog(const char *name) {
  for (uint8_t i = 0; i < PID_CATALOG_SIZE; i++) {
    if (strcasecmp(name, PID_CATALOG[i].name) == 0) {
      return &PID_CATALOG[i];
    }
  }
  return nullptr;
}

inline bool isAnalogPid(const PidCatalogEntry *entry) { return entry->len == 0; }

// Formats analog values in their display units; non-analog values remain integers.
inline int formatPidValue(const PidCatalogEntry *entry, int16_t value, char *buf, size_t size,
                          uint8_t voltDecimals) {
  if (!isAnalogPid(entry)) {
    return snprintf(buf, size, "%d", value);
  }
  if (entry->pid == PID_ANALOG_LAMBDA_RATIO) {
    return snprintf(buf, size, "%d.%03d", value / 1000, value % 1000);
  }
  if (entry->pid == PID_ANALOG_AFR) {
    return snprintf(buf, size, "%d.%02d", value / 100, value % 100);
  }
  if (voltDecimals >= 3) {
    return snprintf(buf, size, "%d.%03d", value / 1000, value % 1000);
  }
  int centivolts = (value + 5) / 10;
  return snprintf(buf, size, "%d.%02d", centivolts / 100, centivolts % 100);
}

// Standard mode-0x01 scaling formulas (SAE J1979 / ISO 9141-2).
// raw is the payload as one integer (A for 1-byte, A*256+B for 2-byte PIDs).
inline int16_t scalePid(uint8_t pid, uint16_t raw) {
  switch (pid) {
  case 0x04: // Calculated engine load, %
    return (int16_t)(raw * 100L / 255);
  case 0x05: // Coolant temp, degC
    return (int16_t)raw - 40;
  case 0x0C: // Engine speed, RPM
    return (int16_t)(raw / 4);
  case 0x0F: // Intake air temperature, degC
    return (int16_t)raw - 40;
  case 0x10: // MAF air flow rate, g/s
    return (int16_t)(raw / 100);
  case 0x0E: // Timing advance, degrees before TDC
    return (int16_t)(raw / 2) - 64;
  case 0x11: // Throttle position, %
    return (int16_t)(raw * 100L / 255);
  case 0x0B: // Intake manifold absolute pressure, kPa
    return (int16_t)raw;
  case 0x06:
  case 0x07:
  case 0x08:
  case 0x09: // Fuel trims, %
    return (int16_t)((raw - 128) * 100L / 128);
  default: // Unrecognized PID: raw payload unscaled.
    return (int16_t)raw;
  }
}
