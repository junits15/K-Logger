// K-Line logger for the JC2432W328C.
//
// Core 0: logger task  - K-line polling and SD writes (never touches the display).
// Core 1: Arduino loop - display and touch (never touches the K-line or SD card).
// The two sides only share a small snapshot guarded by a spinlock, plus a
// "logging requested" flag set by the touch button.

#include <Arduino.h>
#include <OBD9141.h>
#include <SD.h>
#include <SPI.h>
#include <atomic>

#include "board.h"
#include "pids.h"

// =============================================================================
// USER SETTINGS
// Everything you are likely to change is in this block.
// Pin assignments are in include/board.h. New OBD-II parameters go in include/pids.h.
// =============================================================================

// ---- What gets polled, and how often ---------------------------------------
//
// One "pass" reads each due parameter once and writes one CSV row. The rate shown on
// screen (Hz) is passes per second, which is the update rate of the FAST parameters.
//
// FAST parameters are read on every pass. Every other K-line parameter in the log list is
// SLOW: it is read on one pass out of SLOW_POLL_DIVIDER. The slow ones are spread across
// the passes (not all bunched on the same pass) so every pass takes about the same time.
//
// The lambda inputs (LAMBDA_V, LAMBDA, AFR) come from the ADC, not the K-line. They cost
// almost nothing, so they are always read on every pass and need not be listed here.
//
// A parameter is only logged if it is also listed in KCONFIG.TXT on the SD card.
const char *const FAST_PARAM_NAMES[] = {"RPM", "Timing", "Throttle", "MAP"};
constexpr uint8_t SLOW_POLL_DIVIDER = 3; // 1 = read everything every pass

// What a SLOW parameter's CSV cell holds on the passes where it was not read:
//   true  = repeat its latest reading (sample-and-hold; plots as a continuous line)
//   false = leave the cell empty (only real readings appear in the file)
// A failed read always leaves the cell empty.
constexpr bool SLOW_PARAM_REPEAT_LAST = true;

// Written to a new KCONFIG.TXT, and used when there is no SD card.
// An existing KCONFIG.TXT is never overwritten: edit it, or delete it to get this list.
const char *const DEFAULT_PARAM_NAMES[] = {
    "RPM", "Timing", "Throttle", "MAP", "LAMBDA_V", "LAMBDA", "AFR", // fast
    "Load", "STFT1", "LTFT1", "Speed", "Cool",                       // slow
};

// ---- K-line timing ---------------------------------------------------------
//
// Gap in ms between the bytes of each request. The ISO 9141-2 spec says 5 ms, which costs
// about 30 ms per parameter. Many ECUs accept 0. Start fast; if the car never answers at the
// fast setting, the logger automatically falls back to the safe setting until the next reboot
// (the serial monitor prints "falling back" when that happens).
constexpr uint8_t KLINE_FAST_INTERBYTE_MS = 0;
constexpr uint8_t KLINE_SAFE_INTERBYTE_MS = 5;

// Passes in a row with no good K-line reads before the link is treated as lost.
constexpr uint8_t MAX_BAD_PASSES = 3;

// ---- External lambda sensor (GPIO35) ----------------------------------------
//
// Sensor volts = ADC pin volts * LAMBDA_DIVIDER_RATIO (undoes any resistor divider).
//   2.0 = equal-value 1:2 divider fitted (e.g. 10k sensor->GPIO35, 10k GPIO35->GND)
//   1.0 = sensor wired straight to GPIO35 (no divider)
// The divider is required: without it the ADC tops out at about 3.1 V (about lambda 1.09 on
// the curve below), so leaner readings clip, and over about 3.6 V can damage the ESP32 pin.
constexpr float LAMBDA_DIVIDER_RATIO = 2.0f;

// ADC readings averaged per pass to reduce noise (each takes about 0.1 ms).
constexpr uint8_t LAMBDA_ADC_SAMPLES = 8;

// Sensor volts -> lambda curve from the wideband controller. Points must be in rising voltage
// order; values in between are interpolated, values outside are clamped to the end points.
struct LambdaCalibrationPoint {
  float voltage;
  float lambda;
};
constexpr LambdaCalibrationPoint LAMBDA_CALIBRATION[] = {
    {0.500f, 0.741f}, {1.000f, 0.809f}, {1.500f, 0.876f}, {2.000f, 0.944f},
    {2.500f, 1.011f}, {3.000f, 1.078f}, {3.500f, 1.146f}, {4.000f, 1.213f},
    {4.500f, 1.281f}, {5.000f, 1.348f},
};

// AFR = lambda * stoichiometric ratio. 14.70 is gasoline; E85 is about 9.8.
constexpr float STOICH_AFR = 14.70f;

// ---- Screen -----------------------------------------------------------------
//
// Decimal places shown on screen. The SD log always keeps full resolution (K-line values to
// tenths, volts and lambda to 3 places, AFR to 2).
constexpr uint8_t SCREEN_DECIMALS_KLINE = 0;
constexpr uint8_t SCREEN_DECIMALS_LAMBDA_V = 2;
constexpr uint8_t SCREEN_DECIMALS_LAMBDA = 2;
constexpr uint8_t SCREEN_DECIMALS_AFR = 1;

constexpr uint8_t SCREEN_BRIGHTNESS = 255; // backlight, 0-255
constexpr uint8_t LED_BRIGHTNESS = 128;    // onboard RGB status LED, 0-255

// ---- SD card ----------------------------------------------------------------
//
// Rows are buffered in RAM and synced to the card on this interval. It is the most data lost
// if power is cut while logging. Shorter = safer but more card writes.
constexpr uint32_t SD_FLUSH_INTERVAL_MS = 2000;

constexpr const char *CONFIG_FILENAME = "/KCONFIG.TXT";
constexpr const char *SD_LOG_PREFIX = "KLOG_"; // files are KLOG_0.CSV, KLOG_1.CSV, ...
constexpr const char *SD_LOG_SUFFIX = ".CSV";
constexpr uint32_t SD_SPI_HZ = 25000000; // lower (e.g. 10000000) if a card is unreliable

// =============================================================================
// END OF USER SETTINGS
// =============================================================================

constexpr uint8_t MAX_LOG_PARAMS = 20;
constexpr uint8_t MAX_SHOWN_PARAMS = 12; // what fits on screen
constexpr size_t SD_BLOCK_SIZE = 4096;   // write to the card in multiples of 512
constexpr size_t LOG_LINE_MAX = 256;     // 10 digits + 20 params * 9 chars + slack

constexpr uint8_t FAST_PARAM_COUNT = sizeof(FAST_PARAM_NAMES) / sizeof(FAST_PARAM_NAMES[0]);
constexpr uint8_t DEFAULT_PARAM_COUNT =
    sizeof(DEFAULT_PARAM_NAMES) / sizeof(DEFAULT_PARAM_NAMES[0]);
constexpr uint8_t LAMBDA_CALIBRATION_SIZE =
    sizeof(LAMBDA_CALIBRATION) / sizeof(LAMBDA_CALIBRATION[0]);
static_assert(SLOW_POLL_DIVIDER >= 1, "SLOW_POLL_DIVIDER must be at least 1");

const PidCatalogEntry *logPids[MAX_LOG_PARAMS];
uint8_t logPidCount = 0;

// Pass slot each parameter is read on: EVERY_PASS, or 0..SLOW_POLL_DIVIDER-1.
constexpr uint8_t EVERY_PASS = 0xFF;
uint8_t pollSlot[MAX_LOG_PARAMS];

uint8_t screenDecimals(const PidCatalogEntry *entry) {
  switch (entry->pid) {
  case PID_ANALOG_LAMBDA:
    return SCREEN_DECIMALS_LAMBDA_V;
  case PID_ANALOG_LAMBDA_RATIO:
    return SCREEN_DECIMALS_LAMBDA;
  case PID_ANALOG_AFR:
    return SCREEN_DECIMALS_AFR;
  default:
    return SCREEN_DECIMALS_KLINE;
  }
}

// ---------------------------------------------------------- shared state ----

enum class LinkState : uint8_t { Connecting, Ok, Failed };

struct SharedState {
  int32_t values[MAX_LOG_PARAMS]; // fixed point, see valueDecimals()
  bool valid[MAX_LOG_PARAMS];
  LinkState link;
  bool sdMounted;
  bool sdError;   // last logging attempt failed
  bool logging;   // file is open and receiving rows
  uint16_t passesPerSec;
  char logName[20];
};

// Only the logger task and the SD monitor task touch the card; this serializes them.
SemaphoreHandle_t sdMutex;

struct SdLock {
  SdLock() { xSemaphoreTake(sdMutex, portMAX_DELAY); }
  ~SdLock() { xSemaphoreGive(sdMutex); }
};

SharedState shared = {};
portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<bool> loggingRequested{false};

SharedState snapshot() {
  SharedState copy;
  portENTER_CRITICAL(&sharedMux);
  copy = shared;
  portEXIT_CRITICAL(&sharedMux);
  return copy;
}

template <typename F> void updateShared(F fn) {
  portENTER_CRITICAL(&sharedMux);
  fn(shared);
  portEXIT_CRITICAL(&sharedMux);
}

// ---------------------------------------------------------- config file ----

void useBuiltInDefaultParams() {
  logPidCount = 0;
  for (uint8_t i = 0; i < DEFAULT_PARAM_COUNT; i++) {
    const PidCatalogEntry *entry = findPidInCatalog(DEFAULT_PARAM_NAMES[i]);
    if (entry && logPidCount < MAX_LOG_PARAMS) {
      logPids[logPidCount++] = entry;
    }
  }
}

void writeDefaultConfig() {
  File f = SD.open(CONFIG_FILENAME, FILE_WRITE);
  if (!f) {
    Serial.println("Config: failed to create KCONFIG.TXT");
    return;
  }
  f.println("# K-Line Logger configuration");
  f.println("# Available parameters (name : hex PID : payload bytes):");
  for (uint8_t i = 0; i < PID_CATALOG_SIZE; i++) {
    if (isAnalogPid(&PID_CATALOG[i])) {
      const char *unit = PID_CATALOG[i].pid == PID_ANALOG_LAMBDA
                             ? "volts"
                             : (PID_CATALOG[i].pid == PID_ANALOG_LAMBDA_RATIO ? "lambda" : "AFR");
      f.printf("# %-10s: GPIO35 analog, %s\n", PID_CATALOG[i].name, unit);
      continue;
    }
    f.printf("# %-10s: 0x%02X : %u\n", PID_CATALOG[i].name, PID_CATALOG[i].pid,
             PID_CATALOG[i].len);
  }
  f.println("#");
  f.println("# List one parameter name per line under [LOG], max 20.");
  f.println("# The first 12 are shown on screen; all are logged.");
  f.print("# Read every pass:");
  for (uint8_t i = 0; i < FAST_PARAM_COUNT; i++) {
    f.printf(" %s", FAST_PARAM_NAMES[i]);
  }
  f.println(", LAMBDA_V, LAMBDA, AFR");
  f.printf("# All other K-line parameters are read every %u passes.\n", SLOW_POLL_DIVIDER);
  f.println("# Fewer K-line parameters = higher sample rate.");
  f.println("# The fast list, lambda curve and other settings are at the top of src/main.cpp.");
  f.println();
  f.println("[LOG]");
  for (uint8_t i = 0; i < DEFAULT_PARAM_COUNT; i++) {
    f.println(DEFAULT_PARAM_NAMES[i]);
  }
  f.close();
  Serial.println("Config: created default KCONFIG.TXT");
}

void parseConfigFile() {
  File f = SD.open(CONFIG_FILENAME, FILE_READ);
  if (!f) {
    Serial.println("Config: failed to open KCONFIG.TXT, using defaults");
    useBuiltInDefaultParams();
    return;
  }

  bool inLogSection = false;
  logPidCount = 0;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line[0] == '#') {
      continue;
    }
    if (line[0] == '[') {
      inLogSection = line.equalsIgnoreCase("[LOG]");
      continue;
    }
    if (!inLogSection) {
      continue;
    }
    const PidCatalogEntry *entry = findPidInCatalog(line.c_str());
    if (!entry) {
      Serial.printf("Config: unknown parameter '%s', skipping\n", line.c_str());
      continue;
    }
    if (logPidCount < MAX_LOG_PARAMS) {
      logPids[logPidCount++] = entry;
    }
  }
  f.close();

  if (logPidCount == 0) {
    Serial.println("Config: no valid [LOG] entries, using defaults");
    useBuiltInDefaultParams();
  }
}

bool isFastParam(const PidCatalogEntry *entry) {
  if (isAnalogPid(entry)) {
    return true;
  }
  for (uint8_t i = 0; i < FAST_PARAM_COUNT; i++) {
    if (strcasecmp(entry->name, FAST_PARAM_NAMES[i]) == 0) {
      return true;
    }
  }
  return false;
}

// Assigns each slow parameter to one of the SLOW_POLL_DIVIDER pass slots, round-robin.
void buildPollSchedule() {
  for (uint8_t i = 0; i < FAST_PARAM_COUNT; i++) {
    if (!findPidInCatalog(FAST_PARAM_NAMES[i])) {
      Serial.printf("Settings: unknown fast parameter '%s'\n", FAST_PARAM_NAMES[i]);
    }
  }
  uint8_t slowIndex = 0;
  Serial.print("Poll: every pass:");
  for (uint8_t i = 0; i < logPidCount; i++) {
    if (isFastParam(logPids[i])) {
      pollSlot[i] = EVERY_PASS;
      Serial.printf(" %s", logPids[i]->name);
    } else {
      pollSlot[i] = slowIndex++ % SLOW_POLL_DIVIDER;
    }
  }
  Serial.printf("\nPoll: every %u passes:", SLOW_POLL_DIVIDER);
  for (uint8_t i = 0; i < logPidCount; i++) {
    if (pollSlot[i] != EVERY_PASS) {
      Serial.printf(" %s", logPids[i]->name);
    }
  }
  Serial.println();
}

// Runs once at boot, before the logger task exists, so the SD card has one user.
void loadConfig() {
  bool mounted = SD.begin(PIN_SD_CS, SPI, SD_SPI_HZ);
  if (!mounted) {
    Serial.println("SD card: NOT FOUND (check card)");
    Serial.println("Config: using built-in defaults");
    useBuiltInDefaultParams();
  } else {
    Serial.println("SD card: FOUND");
    if (!SD.exists(CONFIG_FILENAME)) {
      Serial.println("Config: KCONFIG.TXT missing, creating it");
      writeDefaultConfig();
    } else {
      Serial.println("Config: KCONFIG.TXT found");
    }
    parseConfigFile();
  }

  Serial.printf("Config: %u log parameters:", logPidCount);
  for (uint8_t i = 0; i < logPidCount; i++) {
    Serial.printf(" %s", logPids[i]->name);
  }
  Serial.println();
  buildPollSchedule();

  portENTER_CRITICAL(&sharedMux);
  shared.sdMounted = mounted;
  portEXIT_CRITICAL(&sharedMux);
}

// ---------------------------------------------------------- lambda input ----

// Returns the sensor voltage in millivolts, undoing the input divider.
uint32_t readLambdaMilliVolts() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < LAMBDA_ADC_SAMPLES; i++) {
    sum += analogReadMilliVolts(PIN_LAMBDA_ADC);
  }
  return (uint32_t)(sum * LAMBDA_DIVIDER_RATIO / LAMBDA_ADC_SAMPLES + 0.5f);
}

float lambdaFromVoltage(float voltage) {
  if (voltage <= LAMBDA_CALIBRATION[0].voltage) {
    return LAMBDA_CALIBRATION[0].lambda;
  }
  for (uint8_t i = 1; i < LAMBDA_CALIBRATION_SIZE; i++) {
    const LambdaCalibrationPoint &lower = LAMBDA_CALIBRATION[i - 1];
    const LambdaCalibrationPoint &upper = LAMBDA_CALIBRATION[i];
    if (voltage <= upper.voltage) {
      return lower.lambda + (voltage - lower.voltage) * (upper.lambda - lower.lambda) /
                                (upper.voltage - lower.voltage);
    }
  }
  return LAMBDA_CALIBRATION[LAMBDA_CALIBRATION_SIZE - 1].lambda;
}

// Value of an analog pseudo-PID in its fixed-point form (see valueDecimals()).
int32_t analogValue(const PidCatalogEntry *entry, uint32_t milliVolts) {
  if (entry->pid == PID_ANALOG_LAMBDA) {
    return (int32_t)milliVolts;
  }
  float lambda = lambdaFromVoltage(milliVolts / 1000.0f);
  if (entry->pid == PID_ANALOG_AFR) {
    return (int32_t)(lambda * STOICH_AFR * 100.0f + 0.5f);
  }
  return (int32_t)(lambda * 1000.0f + 0.5f);
}

// ------------------------------------------------------------ logger core ----

OBD9141 obd;
File logFile;
char sdBuf[SD_BLOCK_SIZE + LOG_LINE_MAX];
size_t sdLen = 0;
uint32_t lastSdFlush = 0;

// Latest reading of each parameter, owned by the logger task.
int32_t lastValue[MAX_LOG_PARAMS];
bool lastValid[MAX_LOG_PARAMS];

uint16_t findNextLogNumber() {
  int32_t highest = -1;
  File root = SD.open("/");
  for (File entry = root.openNextFile(); entry; entry = root.openNextFile()) {
    String name = entry.name();
    entry.close();
    name = name.substring(name.lastIndexOf('/') + 1);
    name.toUpperCase();
    if (name.startsWith(SD_LOG_PREFIX) && name.endsWith(SD_LOG_SUFFIX)) {
      String numPart = name.substring(strlen(SD_LOG_PREFIX),
                                       name.length() - strlen(SD_LOG_SUFFIX));
      int32_t n = numPart.toInt();
      if (n > highest) {
        highest = n;
      }
    }
  }
  root.close();
  return (uint16_t)(highest + 1);
}

bool flushSdBuffer(bool syncToCard) {
  if (sdLen > 0) {
    size_t written = logFile.write((const uint8_t *)sdBuf, sdLen);
    bool ok = written == sdLen;
    sdLen = 0;
    if (!ok) {
      return false;
    }
  }
  if (syncToCard) {
    logFile.flush();
    lastSdFlush = millis();
  }
  return true;
}

void stopLogging(bool error) {
  if (logFile) {
    if (!error) {
      flushSdBuffer(true);
    }
    logFile.close();
    Serial.println(error ? "SD logging: stopped (write error)" : "SD logging: stopped, file closed");
  }
  sdLen = 0;
  if (error) {
    loggingRequested = false;
  }
  updateShared([&](SharedState &s) {
    s.logging = false;
    s.sdError = error;
    if (error) {
      s.sdMounted = false;
    }
  });
}

void startLogging() {
  bool mounted = snapshot().sdMounted;
  if (!mounted) {
    SD.end();
    mounted = SD.begin(PIN_SD_CS, SPI, SD_SPI_HZ);
  }
  if (!mounted) {
    Serial.println("SD init: FAILED, cannot log");
    loggingRequested = false;
    updateShared([](SharedState &s) { s.sdMounted = false; s.sdError = true; });
    return;
  }

  char path[24];
  snprintf(path, sizeof(path), "/%s%u%s", SD_LOG_PREFIX, findNextLogNumber(), SD_LOG_SUFFIX);
  logFile = SD.open(path, FILE_WRITE);
  if (!logFile) {
    Serial.println("SD file open: FAILED");
    loggingRequested = false;
    updateShared([](SharedState &s) { s.sdError = true; });
    return;
  }

  // millis() is the timestamp; there is no RTC for wall-clock time.
  sdLen = snprintf(sdBuf, sizeof(sdBuf), "millis");
  for (uint8_t i = 0; i < logPidCount; i++) {
    sdLen += snprintf(sdBuf + sdLen, sizeof(sdBuf) - sdLen, ",%s", logPids[i]->name);
  }
  sdBuf[sdLen++] = '\n';
  flushSdBuffer(true);

  Serial.printf("SD init: OK, logging to %s\n", path);
  updateShared([&](SharedState &s) {
    s.sdMounted = true;
    s.sdError = false;
    s.logging = true;
    strlcpy(s.logName, path + 1, sizeof(s.logName));
  });
}

// Applies the UI's start/stop request; only called while the K-line is up.
void serviceLoggingRequest() {
  bool wanted = loggingRequested;
  bool active = logFile;
  if (wanted && !active) {
    startLogging();
  } else if (!wanted && active) {
    stopLogging(false);
  }
}

void appendRow(const char *line, size_t n) {
  if (sdLen + n > sizeof(sdBuf)) {
    if (!flushSdBuffer(false)) {
      stopLogging(true);
      return;
    }
  }
  memcpy(sdBuf + sdLen, line, n);
  sdLen += n;

  // Write full blocks as they fill; sync to the card on a timer.
  if (sdLen >= SD_BLOCK_SIZE) {
    if (!flushSdBuffer(false)) {
      stopLogging(true);
      return;
    }
  }
  if (millis() - lastSdFlush >= SD_FLUSH_INTERVAL_MS) {
    if (!flushSdBuffer(true)) {
      stopLogging(true);
    }
  }
}

struct PassResult {
  uint8_t attempted; // K-line reads tried this pass
  uint8_t good;      // ... and answered correctly
};

// Reads every parameter due on this pass and logs one row.
PassResult pollOnce(uint32_t passIndex) {
  char line[LOG_LINE_MAX];
  size_t n = snprintf(line, sizeof(line), "%lu", (unsigned long)millis());
  PassResult result = {0, 0};
  const uint8_t slot = passIndex % SLOW_POLL_DIVIDER;
  uint32_t lambdaMilliVolts = 0;
  bool lambdaRead = false;

  for (uint8_t i = 0; i < logPidCount; i++) {
    const PidCatalogEntry *entry = logPids[i];
    bool fresh = false;

    if (isAnalogPid(entry)) {
      // Not a K-line read, so it doesn't count toward link health.
      if (!lambdaRead) {
        lambdaMilliVolts = readLambdaMilliVolts();
        lambdaRead = true;
      }
      lastValue[i] = analogValue(entry, lambdaMilliVolts);
      lastValid[i] = true;
      fresh = true;
    } else if (pollSlot[i] == EVERY_PASS || pollSlot[i] == slot) {
      // The UART read blocks in FreeRTOS while waiting for the ECU, so no extra yield is needed.
      result.attempted++;
      fresh = true;
      lastValid[i] = obd.getCurrentPID(entry->pid, entry->len);
      if (lastValid[i]) {
        uint16_t raw = (entry->len == 2) ? obd.readUint16() : obd.readUint8();
        lastValue[i] = scalePidTenths(entry->pid, raw);
        result.good++;
      }
    }

    if (fresh) {
      portENTER_CRITICAL(&sharedMux);
      shared.values[i] = lastValue[i];
      shared.valid[i] = lastValid[i];
      portEXIT_CRITICAL(&sharedMux);
    }

    line[n++] = ',';
    if (lastValid[i] && (fresh || SLOW_PARAM_REPEAT_LAST)) {
      uint8_t d = valueDecimals(entry);
      n += formatFixed(lastValue[i], d, d, line + n, sizeof(line) - n);
    }
  }
  line[n++] = '\n';

  if (logFile) {
    SdLock lock;
    if (logFile) {
      appendRow(line, n);
    }
  }
  return result;
}

void loggerTask(void *) {
  obd.begin(Serial1, PIN_KLINE_RX, PIN_KLINE_TX);
  uint8_t interbyteMs = KLINE_FAST_INTERBYTE_MS;

  for (;;) {
    obd.setIntersymbolWait(interbyteMs);
    updateShared([](SharedState &s) { s.link = LinkState::Connecting; });
    Serial.println("K-line: initializing (5-baud init, takes a few seconds)...");
    if (!obd.init()) {
      Serial.println("K-line: init FAILED, retrying");
      updateShared([](SharedState &s) { s.link = LinkState::Failed; });
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    Serial.printf("K-line: link ESTABLISHED (inter-byte gap %u ms)\n", interbyteMs);
    updateShared([](SharedState &s) { s.link = LinkState::Ok; });

    memset(lastValid, 0, sizeof(lastValid));
    uint8_t badPasses = 0;
    uint16_t passes = 0;
    uint32_t passIndex = 0;
    bool anyGood = false;
    uint32_t rateStart = millis();

    for (;;) {
      {
        SdLock lock;
        serviceLoggingRequest();
      }

      PassResult r = pollOnce(passIndex++);
      if (r.good > 0) {
        anyGood = true;
      }
      if (r.attempted > 0 && r.good == 0) {
        if (++badPasses >= MAX_BAD_PASSES) {
          break;
        }
      } else {
        badPasses = 0;
      }
      // Lets the idle task run (watchdog) even if a pass made no blocking K-line reads.
      vTaskDelay(1);

      passes++;
      uint32_t now = millis();
      if (now - rateStart >= 1000) {
        uint16_t rate = passes * 1000UL / (now - rateStart);
        updateShared([&](SharedState &s) { s.passesPerSec = rate; });
        Serial.printf("Passes/s: %u\n", rate);
        passes = 0;
        rateStart = now;
      }
    }

    Serial.println("K-line: link LOST, will retry");
    if (!anyGood && interbyteMs < KLINE_SAFE_INTERBYTE_MS) {
      interbyteMs = KLINE_SAFE_INTERBYTE_MS;
      Serial.printf("K-line: no answers at fast timing, falling back to %u ms inter-byte gap\n",
                    interbyteMs);
    }
    if (logFile) {
      SdLock lock;
      stopLogging(false);
    }
    loggingRequested = false;
    updateShared([](SharedState &s) {
      s.link = LinkState::Failed;
      s.passesPerSec = 0;
      memset(s.valid, 0, sizeof(s.valid));
    });
  }
}

// Without a card-detect switch, presence is inferred: while idle, opening the root directory
// forces a status command to the card, which fails once the card is gone. While unmounted,
// remounting is retried until a card answers. Runs separately from the logger task because
// K-line init blocks that task for seconds. Never touches the card while a log is open;
// write errors cover that case.
constexpr uint32_t SD_PROBE_INTERVAL_MS = 1000;
constexpr uint32_t SD_REMOUNT_INTERVAL_MS = 2000;

void sdMonitorTask(void *) {
  uint32_t lastRemount = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(SD_PROBE_INTERVAL_MS));
    SdLock lock;
    if (logFile) {
      continue;
    }

    if (snapshot().sdMounted) {
      File root = SD.open("/");
      bool present = root;
      root.close();
      if (!present) {
        Serial.println("SD card: removed");
        SD.end();
        updateShared([](SharedState &s) { s.sdMounted = false; });
        lastRemount = millis();
      }
    } else if (millis() - lastRemount >= SD_REMOUNT_INTERVAL_MS) {
      lastRemount = millis();
      SD.end();
      if (SD.begin(PIN_SD_CS, SPI, SD_SPI_HZ)) {
        Serial.println("SD card: inserted");
        updateShared([](SharedState &s) {
          s.sdMounted = true;
          s.sdError = false;
        });
      }
    }
  }
}

// -------------------------------------------------------------------- UI ----

LGFX lcd;
LGFX_Sprite statusSpr(&lcd);
LGFX_Sprite cellSpr(&lcd);
LGFX_Sprite buttonSpr(&lcd);

constexpr int16_t SCREEN_W = 240;
constexpr int16_t STATUS_H = 48;
constexpr int16_t CELL_W = SCREEN_W / 2;
constexpr int16_t CELL_H = 34;
constexpr int16_t GRID_Y = STATUS_H + 4;
constexpr int16_t BUTTON_Y = 264;
constexpr int16_t BUTTON_H = 52;
constexpr size_t CELL_TEXT_MAX = 12;

constexpr uint16_t C_BG = 0x0000;
constexpr uint16_t C_CELL = 0x10A2;
constexpr uint16_t C_TEXT = 0xFFFF;
constexpr uint16_t C_DIM = 0x8410;
constexpr uint16_t C_GOOD = 0x07E0;
constexpr uint16_t C_WARN = 0xFFE0;
constexpr uint16_t C_BAD = 0xF800;
constexpr uint16_t C_BTN_OFF = 0x0320;
constexpr uint16_t C_BTN_ON = 0xA000;
constexpr uint16_t C_BTN_DISABLED = 0x2104;

void drawStatus(const SharedState &s) {
  statusSpr.fillSprite(C_BG);
  statusSpr.setFont(&fonts::Font2);
  statusSpr.setTextDatum(lgfx::top_left);

  const char *linkText = "CONNECTING...";
  uint16_t linkColor = C_WARN;
  if (s.link == LinkState::Ok) {
    linkText = "CONNECTED";
    linkColor = C_GOOD;
  } else if (s.link == LinkState::Failed) {
    linkText = "NO LINK - RETRYING";
    linkColor = C_BAD;
  }
  statusSpr.setTextColor(C_DIM);
  statusSpr.drawString("K-LINE", 4, 4);
  statusSpr.setTextColor(linkColor);
  statusSpr.drawString(linkText, 60, 4);

  const char *sdText = "SD: OK";
  uint16_t sdColor = C_GOOD;
  if (s.logging) {
    sdText = s.logName;
    sdColor = C_BAD;
  } else if (s.sdError || !s.sdMounted) {
    sdText = "SD: NO CARD";
    sdColor = C_BAD;
  }
  statusSpr.setTextColor(sdColor);
  statusSpr.drawString(sdText, 4, 26);

  char rate[16];
  snprintf(rate, sizeof(rate), "%u Hz", s.passesPerSec);
  statusSpr.setTextColor(C_TEXT);
  statusSpr.setTextDatum(lgfx::top_right);
  statusSpr.drawString(rate, SCREEN_W - 4, 26);

  statusSpr.pushSprite(0, 0);
}

void drawCell(uint8_t i, const char *text, bool valid) {
  cellSpr.fillSprite(C_CELL);
  cellSpr.setFont(&fonts::Font2);
  cellSpr.setTextColor(C_DIM);
  cellSpr.setTextDatum(lgfx::middle_left);
  cellSpr.drawString(logPids[i]->name, 6, CELL_H / 2);

  cellSpr.setFont(&fonts::Font4);
  cellSpr.setTextColor(valid ? C_TEXT : C_DIM);
  cellSpr.setTextDatum(lgfx::middle_right);
  cellSpr.drawString(text, CELL_W - 6, CELL_H / 2);

  int16_t x = (i % 2) * CELL_W;
  int16_t y = GRID_Y + (i / 2) * (CELL_H + 2);
  cellSpr.pushSprite(x, y);
}

void drawButton(bool linkOk, bool requested) {
  uint16_t color = !linkOk ? C_BTN_DISABLED : (requested ? C_BTN_ON : C_BTN_OFF);
  const char *label = !linkOk ? "NO K-LINE"
                              : (requested ? "STOP LOGGING" : "START LOGGING");
  buttonSpr.fillSprite(C_BG);
  buttonSpr.fillRoundRect(4, 0, SCREEN_W - 8, BUTTON_H, 8, color);
  buttonSpr.setFont(&fonts::Font4);
  buttonSpr.setTextColor(linkOk ? C_TEXT : C_DIM);
  buttonSpr.setTextDatum(lgfx::middle_center);
  buttonSpr.drawString(label, SCREEN_W / 2, BUTTON_H / 2);
  buttonSpr.pushSprite(0, BUTTON_Y);
}

uint8_t shownCount() { return min<uint8_t>(logPidCount, MAX_SHOWN_PARAMS); }

SharedState lastDrawn;
char lastCellText[MAX_SHOWN_PARAMS][CELL_TEXT_MAX];
bool lastCellValid[MAX_SHOWN_PARAMS];
bool lastRequested = false;
bool firstDraw = true;

void renderIfChanged() {
  SharedState s = snapshot();
  bool requested = loggingRequested;

  bool statusChanged = firstDraw || s.link != lastDrawn.link ||
                       s.sdMounted != lastDrawn.sdMounted ||
                       s.sdError != lastDrawn.sdError || s.logging != lastDrawn.logging ||
                       s.passesPerSec != lastDrawn.passesPerSec ||
                       strcmp(s.logName, lastDrawn.logName) != 0;
  if (statusChanged) {
    drawStatus(s);
  }

  // Redraw a cell only when its on-screen text changes, not on every tenth.
  for (uint8_t i = 0; i < shownCount(); i++) {
    char text[CELL_TEXT_MAX];
    if (s.valid[i]) {
      formatFixed(s.values[i], valueDecimals(logPids[i]), screenDecimals(logPids[i]), text,
                  sizeof(text));
    } else {
      strcpy(text, "--");
    }
    if (firstDraw || s.valid[i] != lastCellValid[i] || strcmp(text, lastCellText[i]) != 0) {
      drawCell(i, text, s.valid[i]);
      strlcpy(lastCellText[i], text, sizeof(lastCellText[i]));
      lastCellValid[i] = s.valid[i];
    }
  }

  if (firstDraw || requested != lastRequested ||
      (s.link == LinkState::Ok) != (lastDrawn.link == LinkState::Ok)) {
    drawButton(s.link == LinkState::Ok, requested);
  }

  lastDrawn = s;
  lastRequested = requested;
  firstDraw = false;
}

bool wasTouched = false;
uint32_t lastTapMs = 0;

void handleTouch() {
  int32_t x, y;
  bool touched = lcd.getTouch(&x, &y);
  if (touched && !wasTouched && millis() - lastTapMs > 250) {
    lastTapMs = millis();
    if (y >= BUTTON_Y && y < BUTTON_Y + BUTTON_H && lastDrawn.link == LinkState::Ok) {
      bool next = !loggingRequested;
      loggingRequested = next;
      Serial.printf("Touch: logging %s\n", next ? "requested" : "stop requested");
    }
  }
  wasTouched = touched;
}

// ------------------------------------------------------------ status LED ----

constexpr uint8_t LED_PWM_BITS = 8;
constexpr uint32_t LED_PWM_FREQ = 5000;
constexpr uint8_t LED_CH_R = 0; // LovyanGFX's backlight uses channel 7
constexpr uint8_t LED_CH_G = 1;
constexpr uint8_t LED_CH_B = 2;

struct Rgb {
  uint8_t r, g, b;
};
constexpr Rgb LED_OFF = {0, 0, 0};
constexpr Rgb LED_RED = {255, 0, 0};      // no K-line
constexpr Rgb LED_YELLOW = {255, 200, 0}; // no SD card
constexpr Rgb LED_AMBER = {255, 60, 0};   // armed: K-line up, logging not started
constexpr Rgb LED_GREEN = {0, 255, 0};    // logging

Rgb indicatorColor(const SharedState &s) {
  if (s.link != LinkState::Ok) {
    return LED_RED;
  }
  if (!s.sdMounted || s.sdError) {
    return LED_YELLOW;
  }
  return s.logging ? LED_GREEN : LED_AMBER;
}

// Active-low LED: a PWM duty of 255 is off.
void writeLed(Rgb c) {
  ledcWrite(PIN_LED_R, 255 - c.r * LED_BRIGHTNESS / 255);
  ledcWrite(PIN_LED_G, 255 - c.g * LED_BRIGHTNESS / 255);
  ledcWrite(PIN_LED_B, 255 - c.b * LED_BRIGHTNESS / 255);
}

void initIndicators() {
  ledcAttachChannel(PIN_LED_R, LED_PWM_FREQ, LED_PWM_BITS, LED_CH_R);
  ledcAttachChannel(PIN_LED_G, LED_PWM_FREQ, LED_PWM_BITS, LED_CH_G);
  ledcAttachChannel(PIN_LED_B, LED_PWM_FREQ, LED_PWM_BITS, LED_CH_B);
  writeLed(LED_OFF);
}

Rgb ledColor = LED_OFF;

void updateIndicators() {
  Rgb color = indicatorColor(snapshot());
  if (color.r != ledColor.r || color.g != ledColor.g || color.b != ledColor.b) {
    ledColor = color;
    writeLed(ledColor);
  }
}

// ----------------------------------------------------------------- setup ----

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("=== K-Line Logger (ESP32) boot ===");

  sdMutex = xSemaphoreCreateMutex();
  initIndicators();

  lcd.init();
  lcd.setRotation(0);
  lcd.setBrightness(SCREEN_BRIGHTNESS);
  lcd.fillScreen(C_BG);

  statusSpr.setColorDepth(16);
  statusSpr.createSprite(SCREEN_W, STATUS_H);
  cellSpr.setColorDepth(16);
  cellSpr.createSprite(CELL_W, CELL_H);
  buttonSpr.setColorDepth(16);
  buttonSpr.createSprite(SCREEN_W, BUTTON_H);

  // 11 dB attenuation covers roughly 0-3.1 V at the pin.
  pinMode(PIN_LAMBDA_ADC, INPUT);
  analogSetPinAttenuation(PIN_LAMBDA_ADC, ADC_11db);

  loadConfig();

  // Logger runs on core 0; the Arduino loop (UI) stays on core 1.
  xTaskCreatePinnedToCore(loggerTask, "logger", 8192, nullptr, 3, nullptr, 0);
  xTaskCreatePinnedToCore(sdMonitorTask, "sdmon", 4096, nullptr, 2, nullptr, 0);
  Serial.println("=== Ready ===");
}

void loop() {
  handleTouch();
  updateIndicators();
  renderIfChanged();
  vTaskDelay(pdMS_TO_TICKS(10));
}
