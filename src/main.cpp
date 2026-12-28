// K-Line logger for the JC2432W328C.
//
// Core 0: logger task  - K-line polling (never touches the display). A second task saves the rows.
// Core 1: Arduino loop - display and touch (never touches the K-line or SD card).
// The two sides only share a small snapshot guarded by a spinlock, plus the mode and the
// requests set by the touch buttons.
// Wi-Fi link mode pauses the K-line and turns on Wi-Fi, which is off at all other times.

#include <Arduino.h>
#include <OBD9141.h>
#include <Preferences.h>
#include <SD.h>
#include <SPI.h>
#include <StreamString.h>
#include <WiFi.h>
#include <atomic>
#include <initializer_list>

#include "bmw_diag.h"
#include "bmw_groups.h"
#include "bmw_params.h"
#include "board.h"
#include "dtc.h"
#include "log_server.h"
#include "pids.h"
#include "supported_pids.h"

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
const char *const FAST_PARAM_NAMES[] = {"RPM", "Timing", "Throttle", "MAP", "MAF"};
constexpr uint8_t SLOW_POLL_DIVIDER = 10; // 1 = read everything every pass

// What a SLOW parameter's CSV cell holds on the passes where it was not read:
//   true  = repeat its latest reading (sample-and-hold; plots as a continuous line)
//   false = leave the cell empty (only real readings appear in the file)
// A failed read always leaves the cell empty.
constexpr bool SLOW_PARAM_REPEAT_LAST = true;

// Written to a new KCONFIG.TXT, and used when there is no SD card.
// An existing KCONFIG.TXT only changes when parameters are saved from the menu on the device.
// Edit it there or on a PC, or delete it to get this list.
const char *const DEFAULT_PARAM_NAMES[] = {
    "RPM", "Timing", "Throttle", "MAP", "LAMBDA_V", "LAMBDA", "AFR", // fast
    "Load", "STFT1", "LTFT1", "Speed", "Cool",                       // slow
};

// ---- BMW logging ------------------------------------------------------------
//
// The same idea for BMW LOGGING mode, using the names in include/bmw_params.h. Several values come
// with each request (see include/bmw_groups.h), so what costs time is the number of requests:
// - FAST values are read on every pass.
// - TURN values are fast too, but their requests take turns, one on every pass.
// - All other values take turns on every BMW_SLOW_EVERY-th pass.
// A value that comes with a more wanted one is read as often as that one.
// If grouping does not work with this ECU, data blocks are read as in normal logging: those with a
// fast value on every pass, the others on one pass out of SLOW_POLL_DIVIDER.
const char *const BMW_FAST_PARAM_NAMES[] = {"RPM",      "MAP",      "AirMass", "InjTime",
                                            "KnkCor1",  "KnkLvl1",  "KnockV",  "Ign1"};
const char *const BMW_TURN_PARAM_NAMES[] = {"KnkCor1", "KnkCor2", "KnkCor3", "KnkCor4", "KnkCorAv",
                                            "KnkLvl1", "KnkLvl2", "KnkLvl3", "KnkLvl4", "KnockV",
                                            "KnkEn1",  "KnkEn2",  "KnkEn3",  "KnkEn4",  "Ign",
                                            "Ign1"};
constexpr uint8_t BMW_SLOW_EVERY = 5;
constexpr uint8_t BMW_MAX_RESTARTS = 5; // of grouping, then only blocks until the next connection

// Used until the [BMW] section of KCONFIG.TXT lists something else.
const char *const BMW_DEFAULT_PARAM_NAMES[] = {
    "RPM", "MAP", "AirMass", "InjTime", "Ign", "KnkCor1", // the first 12 are on the screen
    "KnkCor2", "KnkCor3", "KnkCor4", "LAMBDA", "Load", "Cool",
    "KnkLvl1", "KnkLvl2", "KnkLvl3", "KnkLvl4", "IAT", "Pedal", "LAMBDA_V", "AFR", "Ign1", "Ign2", "Ign3", "Ign4",
    "Speed", "ThrDeg", "STFT1", "ClLoop", // these need slow blocks
};

// Quiet time in ms before each request. Starts with none, which a 2006 R53 accepts. If reads keep
// failing, it is lengthened until the next reboot, up to the 20 ms that BMW's own software uses.
constexpr uint8_t BMW_FAST_GAP_MS = 0;
constexpr uint8_t BMW_SAFE_GAP_MS = 20;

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
// tenths, MAF to hundredths, volts and lambda to 3 places, AFR to 2).
constexpr uint8_t SCREEN_DECIMALS_KLINE = 0;
constexpr uint8_t SCREEN_DECIMALS_LAMBDA_V = 2;
constexpr uint8_t SCREEN_DECIMALS_LAMBDA = 2;
constexpr uint8_t SCREEN_DECIMALS_AFR = 1;

constexpr uint32_t SPLASH_MS = 3000;       // how long the name is shown at power-on
constexpr bool SHOW_BMW_TEST = false;      // true puts BMW TEST in the menu, for research
constexpr uint8_t SCREEN_BRIGHTNESS = 255; // backlight, 0-255
constexpr uint8_t LED_BRIGHTNESS = 64;     // onboard RGB status LED, 0-255

// ---- SD card ----------------------------------------------------------------
//
// Rows are buffered in RAM and synced to the card on this interval. It is the most data lost
// if power is cut while logging. Shorter = safer but more card writes.
constexpr uint32_t SD_FLUSH_INTERVAL_MS = 2000;

constexpr const char *CONFIG_FILENAME = "/KCONFIG.TXT";
constexpr const char *CONFIG_TEMP_FILENAME = "/KCONFIG.NEW"; // only exists during a save
constexpr const char *PID_REPORT_FILENAME = "/PIDS.TXT"; // rewritten each boot
constexpr const char *BMW_REPORT_PREFIX = "BMW_"; // files are BMW_0.TXT, BMW_1.TXT, ...
constexpr const char *BMW_REPORT_SUFFIX = ".TXT";
constexpr const char *BMW_GROUPS_FILENAME = "/BMWLIST.TXT"; // how BMW logging last read the values
constexpr const char *SD_LOG_PREFIX = "KLOG_"; // files are KLOG_0.CSV, KLOG_1.CSV, ...
constexpr const char *SD_LOG_SUFFIX = ".CSV";
constexpr uint32_t SD_SPI_HZ = 25000000; // lower (e.g. 10000000) if a card is unreliable

// ---- Wi-Fi ------------------------------------------------------------------
//
// Name of the network the logger makes in Wi-Fi link mode. Each unit makes up its own password
// the first time, keeps it, and shows it on screen.
constexpr const char *WIFI_NAME = "K-Logger";

// =============================================================================
// END OF USER SETTINGS
// =============================================================================

constexpr uint8_t MAX_LOG_PARAMS = 53;
constexpr uint8_t MAX_SHOWN_PARAMS = 12; // what fits on screen
constexpr size_t SD_BLOCK_SIZE = 4096;   // write to the card in multiples of 512
constexpr size_t LOG_LINE_MAX = 600;     // 10 digits + 53 params * 11 chars

template <typename T, size_t N> constexpr uint8_t countOf(const T (&)[N]) { return N; }

constexpr uint8_t LAMBDA_CALIBRATION_SIZE =
    sizeof(LAMBDA_CALIBRATION) / sizeof(LAMBDA_CALIBRATION[0]);
static_assert(SLOW_POLL_DIVIDER >= 1, "SLOW_POLL_DIVIDER must be at least 1");

constexpr uint8_t EVERY_PASS = 0xFF;

// What can be logged in one logging mode, and what the user chose.
struct ParamList {
  const char *section; // in KCONFIG.TXT
  const PidCatalogEntry *catalog;
  uint8_t catalogSize;
  const PickPage *pages; // of the parameter picker
  uint8_t pageCount;
  const char *const *fastNames;
  uint8_t fastCount;
  const char *const *defaultNames;
  uint8_t defaultCount;

  uint8_t count;
  const PidCatalogEntry *pids[MAX_LOG_PARAMS];
  uint8_t slot[MAX_LOG_PARAMS]; // pass it is read on: EVERY_PASS, or 0..SLOW_POLL_DIVIDER-1

  const PidCatalogEntry *find(const char *name) const {
    return findInCatalog(catalog, catalogSize, name);
  }
};

ParamList obdParams = {"[LOG]", PID_CATALOG, PID_CATALOG_SIZE, PID_PAGES, countOf(PID_PAGES),
                       FAST_PARAM_NAMES, countOf(FAST_PARAM_NAMES),
                       DEFAULT_PARAM_NAMES, countOf(DEFAULT_PARAM_NAMES)};
ParamList bmwParams = {"[BMW]", BMW_CATALOG, BMW_CATALOG_SIZE, BMW_PAGES, countOf(BMW_PAGES),
                       BMW_FAST_PARAM_NAMES, countOf(BMW_FAST_PARAM_NAMES),
                       BMW_DEFAULT_PARAM_NAMES, countOf(BMW_DEFAULT_PARAM_NAMES)};

// The choices in a list (count, pids, slot) are only changed by the UI, and never while logging.
// The UI holds this lock to change them; the logger task holds it while using them.
// If both locks are needed, take this one before SdLock.
SemaphoreHandle_t paramMutex;

struct ParamLock {
  ParamLock() { xSemaphoreTake(paramMutex, portMAX_DELAY); }
  ~ParamLock() { xSemaphoreGive(paramMutex); }
};

uint8_t screenDecimals(const PidCatalogEntry *entry) {
  if (entry->block) {
    return entry->decimals ? entry->decimals - 1 : 0;
  }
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

// The unit boots into the log mode used last, see loadLogMode().
enum class AppMode : uint8_t { Logging, Codes, BmwTest, BmwLog, WifiLink };

bool isLogMode(AppMode mode) { return mode == AppMode::Logging || mode == AppMode::BmwLog; }

// These talk to the ECU at 9600 baud, in its own protocol.
bool isBmwMode(AppMode mode) { return mode == AppMode::BmwTest || mode == AppMode::BmwLog; }

// These use the OBD link that the logger task sets up.
bool isObdMode(AppMode mode) { return mode == AppMode::Logging || mode == AppMode::Codes; }

ParamList &paramsFor(AppMode mode) { return isBmwMode(mode) ? bmwParams : obdParams; }

enum class ScanState : uint8_t { Waiting, Reading, Clearing, Done, Failed };
enum class ClearResult : uint8_t { None, Accepted, Failed };

struct CodesState {
  ScanState state;
  ClearResult clearResult; // of the last clear since entering code mode
  bool statusKnown;        // status holds a reading
  MonitorStatus status;
  DtcScan scan; // meaningful when state is Done
};

enum class BmwState : uint8_t { Waiting, Running, Done };

struct BmwTestState {
  BmwState state;
  uint8_t step; // requests finished, out of steps
  uint8_t steps;
  bool answered;  // the ECU replied to the identification request
  uint8_t blocks; // data blocks the ECU sent
  bool running;   // the engine was running
  bool revs;      // the driver should change the revs now
  bool badEcho;   // a request was not heard back on the wire
  bool saved;
  char fileName[20];
};

enum class WifiState : uint8_t { Off, Starting, Ready, Failed };

constexpr uint8_t WIFI_PASSWORD_LEN = 8; // the shortest WPA2 allows

enum class UpdateState : uint8_t { None, Receiving, Ready, Installing, Failed };

struct FirmwareUpload {
  UpdateState state;
  uint8_t percent; // received so far
  char version[FIRMWARE_VERSION_MAX]; // of the uploaded file, when Ready
  const char *error; // when Failed
};

struct TransferState {
  WifiState wifi;
  uint8_t phones; // connected to our network
  char password[WIFI_PASSWORD_LEN + 1];
  char address[16];
  SendState send; // of the last file asked for
  char fileName[LOG_SERVER_NAME_MAX];
  FirmwareUpload update;
};

struct SharedState {
  AppMode mode; // what the logger task is doing, and so what values belong to
  int32_t values[MAX_LOG_PARAMS]; // fixed point, see valueDecimals()
  bool valid[MAX_LOG_PARAMS];
  LinkState link;
  bool sdMounted;
  bool sdError;   // last logging attempt failed
  bool logging;   // file is open and receiving rows
  uint16_t passesPerSec;
  char logName[20];
  CodesState codes;
  BmwTestState bmw;
  TransferState transfer;
};

// Serializes the users of the card: the logger and SD monitor tasks, the log server, and the UI
// when it saves parameters.
SemaphoreHandle_t sdMutex;

struct SdLock {
  SdLock() { xSemaphoreTake(sdMutex, portMAX_DELAY); }
  ~SdLock() { xSemaphoreGive(sdMutex); }
};

// Where settings are kept in flash (Preferences).
constexpr char PREFS_NAME[] = "klogger";

SharedState shared = {};
portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<bool> loggingRequested{false};
std::atomic<AppMode> appMode{AppMode::Logging};
std::atomic<bool> scanRequested{false};
std::atomic<bool> clearRequested{false};
std::atomic<bool> bmwTestRequested{false};

// What to tell the user about a firmware update after the restart. Checking lasts until the new
// firmware is kept.
enum class UpdateNotice : uint8_t { None, Checking, Updated, Reverted };
std::atomic<UpdateNotice> updateNotice{UpdateNotice::None};
std::atomic<uint32_t> uiPasses{0}; // shows that the screen task is running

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

void useBuiltInDefaultParams(ParamList &list) {
  list.count = 0;
  for (uint8_t i = 0; i < list.defaultCount; i++) {
    const PidCatalogEntry *entry = list.find(list.defaultNames[i]);
    if (entry && list.count < MAX_LOG_PARAMS) {
      list.pids[list.count++] = entry;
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
  f.println("# FuelSys codes: 1 = open loop (warming up), 2 = closed loop, 4 = open loop (load or");
  f.println("# fuel cut), 8 = open loop (fault), 16 = closed loop (O2 sensor fault)");
  f.println("#");
  f.println("# List one parameter name per line under [LOG], or [BMW] for BMW logging.");
  f.println("# The first 12 are shown on screen; all are logged.");
  f.print("# Read every pass:");
  for (uint8_t i = 0; i < obdParams.fastCount; i++) {
    f.printf(" %s", FAST_PARAM_NAMES[i]);
  }
  f.println(", LAMBDA_V, LAMBDA, AFR");
  f.printf("# All other K-line parameters are read every %u passes.\n", SLOW_POLL_DIVIDER);
  f.println("# Fewer K-line parameters = higher sample rate.");
  f.println("# The fast list, lambda curve and other settings are at the top of src/main.cpp.");
  f.println();
  f.println("[LOG]");
  for (const char *name : DEFAULT_PARAM_NAMES) {
    f.println(name);
  }
  f.println();
  f.print("# Available for [BMW]:");
  for (uint8_t i = 0; i < BMW_CATALOG_SIZE; i++) {
    f.printf("%s%s", i % 8 ? " " : "\n#   ", BMW_CATALOG[i].name);
  }
  f.println();
  f.println();
  f.println("[BMW]");
  for (const char *name : BMW_DEFAULT_PARAM_NAMES) {
    f.println(name);
  }
  f.close();
  Serial.println("Config: created default KCONFIG.TXT");
}

void parseConfigFile() {
  File f = SD.open(CONFIG_FILENAME, FILE_READ);
  if (!f) {
    Serial.println("Config: failed to open KCONFIG.TXT, using defaults");
    useBuiltInDefaultParams(obdParams);
    useBuiltInDefaultParams(bmwParams);
    return;
  }

  ParamList *list = nullptr; // whose section this is
  obdParams.count = 0;
  bmwParams.count = 0;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line[0] == '#') {
      continue;
    }
    if (line[0] == '[') {
      list = line.equalsIgnoreCase(obdParams.section)   ? &obdParams
             : line.equalsIgnoreCase(bmwParams.section) ? &bmwParams
                                                        : nullptr;
      continue;
    }
    if (!list) {
      continue;
    }
    const PidCatalogEntry *entry = list->find(bmwCurrentName(line.c_str()));
    if (!entry) {
      Serial.printf("Config: unknown parameter '%s', skipping\n", line.c_str());
      continue;
    }
    if (list->count < MAX_LOG_PARAMS) {
      list->pids[list->count++] = entry;
    }
  }
  f.close();

  for (ParamList *l : {&obdParams, &bmwParams}) {
    if (l->count == 0) {
      Serial.printf("Config: no valid %s entries, using defaults\n", l->section);
      useBuiltInDefaultParams(*l);
    }
  }
}

bool isFastParam(const ParamList &list, const PidCatalogEntry *entry) {
  if (isAnalogPid(entry)) {
    return true;
  }
  for (uint8_t i = 0; i < list.fastCount; i++) {
    if (strcasecmp(entry->name, list.fastNames[i]) == 0) {
      return true;
    }
  }
  return false;
}

// Whether reading a also reads b: BMW values in the same block arrive together.
bool sameRequest(const PidCatalogEntry *a, const PidCatalogEntry *b) {
  return a == b || (a->block && a->block == b->block);
}

// Assigns each slow request to one of the SLOW_POLL_DIVIDER pass slots, round-robin.
void buildPollSchedule(ParamList &list) {
  for (uint8_t i = 0; i < list.fastCount; i++) {
    if (!list.find(list.fastNames[i])) {
      Serial.printf("Settings: unknown fast parameter '%s'\n", list.fastNames[i]);
    }
  }
  // With no fast K-line parameter, most passes would read nothing and log repeated rows as
  // fast as they can, so everything is read on every pass instead.
  bool anyFastKline = false;
  for (uint8_t i = 0; i < list.count; i++) {
    anyFastKline |= !isAnalogPid(list.pids[i]) && isFastParam(list, list.pids[i]);
  }
  uint8_t slowIndex = 0;
  for (uint8_t i = 0; i < list.count; i++) {
    bool fast = !anyFastKline;
    for (uint8_t j = 0; j < list.count && !fast; j++) {
      fast = sameRequest(list.pids[i], list.pids[j]) && isFastParam(list, list.pids[j]);
    }
    uint8_t earlier = 0;
    while (!sameRequest(list.pids[i], list.pids[earlier])) {
      earlier++;
    }
    if (fast) {
      list.slot[i] = EVERY_PASS;
    } else if (earlier < i) {
      list.slot[i] = list.slot[earlier];
    } else {
      list.slot[i] = slowIndex++ % SLOW_POLL_DIVIDER;
    }
  }
  for (bool fast : {true, false}) {
    Serial.printf("Poll %s: every %u passes:", list.section, fast ? 1 : SLOW_POLL_DIVIDER);
    for (uint8_t i = 0; i < list.count; i++) {
      if ((list.slot[i] == EVERY_PASS) == fast) {
        Serial.printf(" %s", list.pids[i]->name);
      }
    }
    Serial.println();
  }
}

void loadConfig() {
  bool mounted = SD.begin(PIN_SD_CS, SPI, SD_SPI_HZ);
  if (!mounted) {
    Serial.println("SD card: NOT FOUND (check card)");
    Serial.println("Config: using built-in defaults");
    useBuiltInDefaultParams(obdParams);
    useBuiltInDefaultParams(bmwParams);
  } else {
    Serial.println("SD card: FOUND");
    if (!SD.exists(CONFIG_FILENAME) && SD.exists(CONFIG_TEMP_FILENAME)) {
      Serial.println("Config: finishing an interrupted save");
      SD.rename(CONFIG_TEMP_FILENAME, CONFIG_FILENAME);
    }
    if (!SD.exists(CONFIG_FILENAME)) {
      Serial.println("Config: KCONFIG.TXT missing, creating it");
      writeDefaultConfig();
    } else {
      Serial.println("Config: KCONFIG.TXT found");
    }
    parseConfigFile();
  }

  buildPollSchedule(obdParams);
  buildPollSchedule(bmwParams);

  portENTER_CRITICAL(&sharedMux);
  shared.sdMounted = mounted;
  portEXIT_CRITICAL(&sharedMux);
}

// Rewrites one list's section of KCONFIG.TXT with the current choices, keeping its comments and
// the other sections. The new file is complete before the old one is removed.
bool saveConfig(const ParamList &list) {
  SdLock lock;
  if (!snapshot().sdMounted) {
    return false;
  }
  if (!SD.exists(CONFIG_FILENAME)) {
    writeDefaultConfig();
  }
  File in = SD.open(CONFIG_FILENAME, FILE_READ);
  File out = SD.open(CONFIG_TEMP_FILENAME, FILE_WRITE);
  if (!in || !out) {
    return false;
  }

  bool ok = true;
  auto writeLine = [&](const char *text) {
    size_t len = strlen(text);
    ok = ok && out.print(text) == len && out.print("\r\n") == 2;
  };
  auto writeParams = [&]() {
    for (uint8_t i = 0; i < list.count; i++) {
      writeLine(list.pids[i]->name);
    }
  };

  bool inSection = false;
  bool written = false;
  while (in.available()) {
    String line = in.readStringUntil('\n');
    line.trim();
    if (line[0] == '[') {
      inSection = line.equalsIgnoreCase(list.section);
      writeLine(line.c_str());
      if (inSection && !written) {
        writeParams();
        written = true;
      }
    } else if (!inSection || line.length() == 0 || line[0] == '#') {
      writeLine(line.c_str());
    }
  }
  if (!written) {
    writeLine("");
    writeLine(list.section);
    writeParams();
  }
  in.close();
  out.flush();
  ok = ok && out.getWriteError() == 0;
  out.close();

  if (!ok) {
    SD.remove(CONFIG_TEMP_FILENAME);
    return false;
  }
  SD.remove(CONFIG_FILENAME);
  return SD.rename(CONFIG_TEMP_FILENAME, CONFIG_FILENAME);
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
File logFile;                    // only touch it while holding SdLock
std::atomic<bool> logOpen{false}; // the same as logFile being open, but safe to read without the lock

// Rows wait here for the task that saves them, so a slow card does not hold up reading the ECU. Only
// the logger task adds rows. Taking them out needs SdLock.
constexpr size_t ROW_QUEUE_SIZE = 8192; // about 4 s of rows or more
uint8_t rowQueueStorage[ROW_QUEUE_SIZE + 1];
StaticStreamBuffer_t rowQueueState;
StreamBufferHandle_t rowQueue;
uint32_t rowsLost = 0; // in this log, because the queue was full

char sdBuf[SD_BLOCK_SIZE + LOG_LINE_MAX];
size_t sdLen = 0;
uint32_t lastSdFlush = 0;

// Latest reading of each parameter, owned by the logger task.
int32_t lastValue[MAX_LOG_PARAMS];
bool lastValid[MAX_LOG_PARAMS];

// The mode the logger task is in. It follows appMode once the current log is closed.
AppMode runMode = AppMode::Logging;

// First unused number for files named <prefix><number><suffix>.
uint16_t findNextFileNumber(const char *prefix, const char *suffix) {
  int32_t highest = -1;
  File root = SD.open("/");
  for (File entry = root.openNextFile(); entry; entry = root.openNextFile()) {
    String name = entry.name();
    entry.close();
    name = name.substring(name.lastIndexOf('/') + 1);
    name.toUpperCase();
    if (name.startsWith(prefix) && name.endsWith(suffix)) {
      String numPart = name.substring(strlen(prefix), name.length() - strlen(suffix));
      int32_t n = numPart.toInt();
      if (n > highest) {
        highest = n;
      }
    }
  }
  root.close();
  return (uint16_t)(highest + 1);
}

// Whether a name is one that the logger makes with findNextFileNumber(), such as KLOG_12.CSV.
bool isNumberedFile(const char *name, const char *prefix, const char *suffix) {
  if (strncasecmp(name, prefix, strlen(prefix)) != 0) {
    return false;
  }
  const char *number = name + strlen(prefix);
  const size_t digits = strspn(number, "0123456789");
  return digits > 0 && strcasecmp(number + digits, suffix) == 0;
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

// Moves the waiting rows to the card's buffer, and writes that whenever a block is full.
bool saveQueuedRows() {
  while (size_t n = xStreamBufferReceive(rowQueue, sdBuf + sdLen, sizeof(sdBuf) - sdLen, 0)) {
    sdLen += n;
    if (sdLen >= SD_BLOCK_SIZE && !flushSdBuffer(false)) {
      return false;
    }
  }
  return true;
}

void stopLogging(bool error) {
  if (logFile) {
    if (!error) {
      error = !saveQueuedRows() || !flushSdBuffer(true);
    }
    logFile.close();
    if (rowsLost) {
      Serial.printf("SD logging: %lu rows lost, the card was too slow\n", (unsigned long)rowsLost);
    }
    Serial.println(error ? "SD logging: stopped (write error)" : "SD logging: stopped, file closed");
  }
  sdLen = 0;
  if (error) {
    loggingRequested = false;
  }
  logOpen = false;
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
  snprintf(path, sizeof(path), "/%s%u%s", SD_LOG_PREFIX,
           findNextFileNumber(SD_LOG_PREFIX, SD_LOG_SUFFIX), SD_LOG_SUFFIX);
  logFile = SD.open(path, FILE_WRITE);
  if (!logFile) {
    Serial.println("SD file open: FAILED");
    loggingRequested = false;
    updateShared([](SharedState &s) { s.sdError = true; });
    return;
  }

  // millis() is the timestamp; there is no RTC for wall-clock time.
  sdLen = snprintf(sdBuf, sizeof(sdBuf), "millis");
  const ParamList &list = paramsFor(runMode);
  for (uint8_t i = 0; i < list.count; i++) {
    sdLen += snprintf(sdBuf + sdLen, sizeof(sdBuf) - sdLen, ",%s", list.pids[i]->name);
  }
  sdBuf[sdLen++] = '\n';
  flushSdBuffer(true);
  xStreamBufferReset(rowQueue); // rows left by a log that ended with a write error
  rowsLost = 0;
  logOpen = true;

  Serial.printf("SD init: OK, logging to %s\n", path);
  updateShared([&](SharedState &s) {
    s.sdMounted = true;
    s.sdError = false;
    s.logging = true;
    strlcpy(s.logName, path + 1, sizeof(s.logName));
  });
}

bool loggingWanted() { return loggingRequested && appMode == runMode && isLogMode(runMode); }

// Leaves a row for sdWriterTask(). Never waits.
void queueRow(const char *line, size_t n) {
  if (xStreamBufferSpacesAvailable(rowQueue) < n) {
    rowsLost++; // all of the row, never a part
    return;
  }
  xStreamBufferSend(rowQueue, line, n, 0);
}

// Saves the queued rows. Its priority is below that of the logger task, which shares its core.
constexpr uint32_t SD_WRITER_INTERVAL_MS = 50;

void sdWriterTask(void *) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(SD_WRITER_INTERVAL_MS));
    if (!logOpen) {
      continue;
    }
    SdLock lock;
    if (!logFile) {
      continue;
    }
    // Write full blocks as they fill; sync to the card on a timer.
    if (!saveQueuedRows() ||
        (millis() - lastSdFlush >= SD_FLUSH_INTERVAL_MS && !flushSdBuffer(true))) {
      stopLogging(true);
    }
  }
}

// The blocks read so far in one pass of BMW logging.
struct BmwPass {
  struct Block {
    uint8_t id;
    bool ok;
    uint8_t len;
    uint8_t payload[32]; // more than any logged value needs
  };
  Block blocks[8];
  uint8_t count;
};

uint8_t bmwGapMs = BMW_FAST_GAP_MS;
constexpr uint32_t BMW_LOG_TIMEOUT_MS = 300;
constexpr uint8_t BMW_GAP_FAILURES = 3; // failed reads before the gap is lengthened

// Returns the block, asking the ECU for it the first time in a pass.
const BmwPass::Block &readBmwBlock(BmwPass &pass, uint8_t id) {
  static BmwExchange x; // too big for the task stack
  static uint8_t failures = 0;
  for (uint8_t i = 0; i < pass.count; i++) {
    if (pass.blocks[i].id == id) {
      return pass.blocks[i];
    }
  }
  if (pass.count == countOf(pass.blocks)) {
    pass.count--; // cannot happen with today's catalog; costs a repeat read if it does
  }
  BmwPass::Block &b = pass.blocks[pass.count++];
  const uint8_t read[] = {KWP_READ_BLOCK, id};
  bmwExchange(Serial1, read, sizeof(read), bmwGapMs, x, BMW_LOG_TIMEOUT_MS);
  b.id = id;
  b.ok = x.result == BmwResult::Ok;
  b.len = 0;
  if (b.ok) {
    b.len = min<size_t>(x.rx[3] - 2, sizeof(b.payload)); // the length counts 61 <block>
    memcpy(b.payload, x.rx + 6, b.len);
  } else {
    Serial.printf("BMW block %02X: %s\n", id, bmwResultName(x.result));
    if (bmwGapMs < BMW_SAFE_GAP_MS && ++failures >= BMW_GAP_FAILURES) {
      failures = 0;
      bmwGapMs = min<uint8_t>(bmwGapMs ? bmwGapMs * 2 : 5, BMW_SAFE_GAP_MS);
      Serial.printf("BMW: reads failing, gap is now %u ms\n", bmwGapMs);
    }
  }
  return b;
}

struct PassResult {
  uint8_t attempted; // K-line reads tried this pass
  uint8_t good;      // ... and answered correctly
};

BmwGroups bmwGroups;
std::atomic<bool> bmwGroupsStale{false}; // the choice of parameters changed

BmwTier bmwTierOf(const PidCatalogEntry *entry) {
  for (const char *name : BMW_TURN_PARAM_NAMES) {
    if (strcasecmp(entry->name, name) == 0) {
      return BMW_OFTEN;
    }
  }
  return isFastParam(bmwParams, entry) ? BMW_EVERY_PASS : BMW_SELDOM;
}

// How often a data block is wanted for values that no group supplies.
BmwTier bmwBlockTier(const ParamList &list, uint8_t block) {
  BmwTier tier = BMW_NOT_LOGGED;
  for (uint8_t i = 0; i < list.count; i++) {
    if (list.pids[i]->block == block && bmwGroups.groupOf(list.pids[i]) == BmwGroups::NONE) {
      tier = min(tier, bmwTierOf(list.pids[i]));
    }
  }
  return tier;
}

// The one extra request of a pass: a group or a data block, or neither.
struct BmwTurn {
  uint8_t group = BmwGroups::NONE;
  uint8_t block = 0;
};

BmwTurn bmwNextTurn(const ParamList &list, uint32_t passIndex) {
  static uint8_t turns[BMW_NOT_LOGGED] = {};
  for (BmwTier tier : {BMW_SELDOM, BMW_OFTEN}) {
    if (tier == BMW_SELDOM && passIndex % BMW_SLOW_EVERY != 0) {
      continue;
    }
    BmwTurn due[BMW_GROUPS_MAX + MAX_LOG_PARAMS];
    uint8_t count = 0;
    for (uint8_t g = 0; g < bmwGroups.groupCount(); g++) {
      if (bmwGroups.tier(g) == tier) {
        due[count++].group = g;
      }
    }
    for (uint8_t i = 0; i < list.count; i++) {
      const uint8_t block = list.pids[i]->block;
      bool listed = !block || block == BMW_OWN_BLOCK;
      for (uint8_t j = 0; j < count && !listed; j++) {
        listed = due[j].block == block;
      }
      if (!listed && bmwBlockTier(list, block) == tier) {
        due[count++].block = block;
      }
    }
    if (count) {
      return due[turns[tier]++ % count];
    }
  }
  return {};
}

// Reads every parameter due on this pass and logs one row.
PassResult pollOnce(uint32_t passIndex) {
  ParamLock params;
  const ParamList &list = paramsFor(runMode);
  BmwPass bmw;
  bmw.count = 0;
  char line[LOG_LINE_MAX];
  size_t n = snprintf(line, sizeof(line), "%lu", (unsigned long)millis());
  PassResult result = {0, 0};
  const uint8_t slot = passIndex % SLOW_POLL_DIVIDER;
  uint32_t lambdaMilliVolts = 0;
  bool lambdaRead = false;

  const bool useGroups = runMode == AppMode::BmwLog && bmwGroups.active();
  const BmwTurn turn = useGroups ? bmwNextTurn(list, passIndex) : BmwTurn();
  bool groupRead[BMW_GROUPS_MAX] = {};
  for (uint8_t g = 0; useGroups && g < bmwGroups.groupCount(); g++) {
    if (bmwGroups.tier(g) == BMW_EVERY_PASS || g == turn.group) {
      static BmwExchange x; // too big for the task stack
      groupRead[g] = true;
      result.attempted++;
      result.good += bmwGroups.read(g, Serial1, x, bmwGapMs, BMW_LOG_TIMEOUT_MS);
    }
  }

  for (uint8_t i = 0; i < list.count; i++) {
    const PidCatalogEntry *entry = list.pids[i];
    const uint8_t group = useGroups ? bmwGroups.groupOf(entry) : BmwGroups::NONE;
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
    } else if (group != BmwGroups::NONE) {
      if (groupRead[group]) {
        fresh = true;
        lastValid[i] = bmwGroups.value(entry, lastValue[i]);
      }
    } else if (entry->block == BMW_OWN_BLOCK) {
      lastValid[i] = false; // only a group has it
    } else if (useGroups ? entry->block == turn.block ||
                               bmwBlockTier(list, entry->block) == BMW_EVERY_PASS
                         : entry->block && (list.slot[i] == EVERY_PASS || list.slot[i] == slot)) {
      const uint8_t before = bmw.count;
      const BmwPass::Block &b = readBmwBlock(bmw, entry->block);
      if (bmw.count != before) { // count each request once, not each value
        result.attempted++;
        result.good += b.ok;
      }
      fresh = true;
      lastValid[i] = b.ok && bmwDecode(entry, b.payload, b.len, lastValue[i]);
    } else if (!entry->block && (list.slot[i] == EVERY_PASS || list.slot[i] == slot)) {
      // The UART read blocks in FreeRTOS while waiting for the ECU, so no extra yield is needed.
      result.attempted++;
      fresh = true;
      lastValid[i] = obd.getCurrentPID(entry->pid, entry->len);
      if (lastValid[i]) {
        uint16_t raw = (entry->len == 2) ? obd.readUint16() : obd.readUint8();
        lastValue[i] = scalePid(entry->pid, raw);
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

  if (logOpen) {
    queueRow(line, n);
  }
  return result;
}

// How often code mode checks in with the ECU. The link drops after 5 s without a request.
constexpr uint32_t CODES_KEEPALIVE_MS = 1000;
uint32_t lastKeepalive = 0;

void setScanState(ScanState state) {
  updateShared([&](SharedState &s) { s.codes.state = state; });
}

bool refreshMonitorStatus(MonitorStatus &status) {
  bool ok = readMonitorStatus(Serial1, obd.getIntersymbolWait(), status);
  lastKeepalive = millis();
  updateShared([&](SharedState &s) {
    s.codes.statusKnown = ok;
    s.codes.status = status;
  });
  return ok;
}

// Reads all codes and publishes them. Returns whether the ECU answered.
bool runScan() {
  Serial.println("Codes: reading...");
  setScanState(ScanState::Reading);
  MonitorStatus status = {};
  bool statusOk = refreshMonitorStatus(status);
  DtcScan scan = {};
  bool ok = scanDtcs(Serial1, obd.getIntersymbolWait(), statusOk ? &status : nullptr, scan);
  updateShared([&](SharedState &s) {
    s.codes.scan = scan;
    s.codes.state = ok ? ScanState::Done : ScanState::Failed;
  });
  if (!ok) {
    Serial.println("Codes: read FAILED");
    return statusOk;
  }
  Serial.printf("Codes: %u stored, %u pending%s\n", scan.stored, scan.pending,
                scan.incomplete ? " (ECU reports more stored codes than it sent)" : "");
  for (uint8_t i = 0; i < scan.kept; i++) {
    char code[6];
    formatDtc(scan.codes[i], code);
    Serial.printf("  %s %s\n", code, i < scan.keptStored ? "stored" : "pending");
  }
  return true;
}

// Clears the codes, then reads them back so the screen shows what is really left.
bool runClear() {
  Serial.println("Codes: clearing...");
  setScanState(ScanState::Clearing);
  bool ok = clearDtcs(Serial1, obd.getIntersymbolWait());
  Serial.println(ok ? "Codes: clear accepted" : "Codes: clear FAILED");
  updateShared([&](SharedState &s) {
    s.codes.clearResult = ok ? ClearResult::Accepted : ClearResult::Failed;
  });
  return runScan() || ok;
}

// One round of code mode: does what the screen asked for, or keeps the link alive.
PassResult codesPass() {
  if (clearRequested.exchange(false)) {
    scanRequested = false;
    return {1, (uint8_t)(runClear() ? 1 : 0)};
  }
  if (scanRequested.exchange(false)) {
    return {1, (uint8_t)(runScan() ? 1 : 0)};
  }
  if (millis() - lastKeepalive >= CODES_KEEPALIVE_MS) {
    MonitorStatus status = {};
    return {1, (uint8_t)(refreshMonitorStatus(status) ? 1 : 0)};
  }
  vTaskDelay(pdMS_TO_TICKS(20));
  return {0, 0};
}

// Starts the given mode from a clean slate: no stale readings, and never a leftover clear.
// Any log must already be closed, because its columns belong to the old mode.
void enterMode(AppMode mode) {
  runMode = mode;
  clearRequested = false;
  scanRequested = mode == AppMode::Codes;
  bmwTestRequested = mode == AppMode::BmwTest;
  memset(lastValid, 0, sizeof(lastValid));
  updateShared([&](SharedState &s) {
    s.mode = mode;
    s.passesPerSec = 0;
    memset(s.valid, 0, sizeof(s.valid));
    s.codes = {};
    s.bmw = {};
  });
  static const char *const NAMES[] = {"logging", "code scan", "BMW test", "BMW logging",
                                      "Wi-Fi link"};
  Serial.printf("Mode: %s\n", NAMES[(uint8_t)mode]);
}

// Reports which PIDs the ECU supports, on serial and in PIDS.TXT. Returns whether it is done;
// if not, it is tried again on the next connection. Never stops the logger from running.
bool reportSupportedPids() {
  SupportedPids pids = readSupportedPids(Serial1, obd.getIntersymbolWait());
  if (pids.rangesRead == 0) {
    Serial.println("PID check: no answer");
    return false;
  }
  ParamLock params;
  printSupportedPids(Serial, pids, obdParams.pids, obdParams.count);

  SdLock lock;
  if (!snapshot().sdMounted) {
    Serial.println("PID check: no SD card, PIDS.TXT not written");
    return pids.complete;
  }
  File f = SD.open(PID_REPORT_FILENAME, FILE_WRITE);
  if (!f) {
    Serial.println("PID check: could not write PIDS.TXT");
    return pids.complete;
  }
  printSupportedPids(f, pids, obdParams.pids, obdParams.count);
  f.close();
  Serial.println("PID check: saved to PIDS.TXT");
  return pids.complete;
}

// Counts passes and publishes the rate once a second.
class RateMeter {
public:
  void restart() {
    passes_ = 0;
    start_ = millis();
  }
  void countPass() {
    passes_++;
    uint32_t elapsed = millis() - start_;
    if (elapsed >= 1000) {
      uint16_t rate = passes_ * 1000UL / elapsed;
      updateShared([&](SharedState &s) { s.passesPerSec = rate; });
      Serial.printf("Passes/s: %u\n", rate);
      restart();
    }
  }

private:
  uint16_t passes_ = 0;
  uint32_t start_ = millis();
};

// Call when the ECU stops answering. Recording never resumes by itself.
void handleLinkLost() {
  Serial.println("K-line: link LOST, will retry");
  if (logOpen) {
    SdLock lock;
    if (logFile) { // it may just have ended with a write error
      stopLogging(false);
    }
  }
  loggingRequested = false;
  updateShared([](SharedState &s) {
    s.link = LinkState::Failed;
    s.passesPerSec = 0;
    memset(s.valid, 0, sizeof(s.valid));
    s.codes.statusKnown = false;
  });
}

// Applies the UI's start/stop request; only called while the K-line is up. It runs on every pass, so it
// takes the lock only if there is something to do: the card may be busy with a save.
void applyLoggingRequest() {
  if (loggingWanted() == logOpen) {
    return;
  }
  SdLock lock;
  const bool wanted = loggingWanted(); // a write error may just have ended the log
  if (wanted && !logFile) {
    startLogging();
  } else if (!wanted && logFile) {
    stopLogging(false);
  }
}

// ----------------------------------------------------------- BMW modes ----

// The ECU ends an OBD session after 5 s of silence. Until then it may ignore 9600 baud.
constexpr uint32_t BMW_QUIET_MS = 5500;

// Waits while the K-line stays quiet. Returns false if the user left the mode meanwhile.
bool bmwQuietWait(AppMode mode) {
  for (uint32_t start = millis(); millis() - start < BMW_QUIET_MS;) {
    if (appMode != mode) {
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  return true;
}

// Collects the text of one test. It goes to the card in parts, because it can be too big for RAM.
class BmwReport {
public:
  StreamString text;

  // Moves the text so far to the next free BMW_<n>.TXT. After a failure it only drops the text.
  void save() {
    ok_ = ok_ && append();
    static_cast<String &>(text) = "";
  }
  void saveIfBig() {
    if (text.length() > 4096) {
      save();
    }
  }
  bool ok() const { return ok_; }
  const char *fileName() const { return path_[0] ? path_ + 1 : path_; }

private:
  bool append() {
    SdLock lock;
    if (!snapshot().sdMounted) {
      Serial.println("BMW test: no SD card, report not saved");
      return false;
    }
    if (!path_[0]) {
      snprintf(path_, sizeof(path_), "/%s%u%s", BMW_REPORT_PREFIX,
               findNextFileNumber(BMW_REPORT_PREFIX, BMW_REPORT_SUFFIX), BMW_REPORT_SUFFIX);
    }
    File f = SD.open(path_, FILE_APPEND);
    bool ok = f && f.print(text) == text.length();
    if (f) {
      f.flush();
      ok = ok && f.getWriteError() == 0;
      f.close();
    }
    if (!ok) {
      Serial.printf("BMW test: could not write %s\n", path_);
    }
    return ok;
  }

  char path_[20] = "";
  bool ok_ = true;
};

// Saves the ECU's tables of where each data block's bytes are in memory, then tries the groups that
// BMW logging would use (see include/bmw_groups.h) with every value. Only runs with the engine off.
template <typename Publish, typename Left>
void bmwGroupTest(BmwReport &file, BmwExchange &x, BmwTestState &t, Publish publish, Left left) {
  auto ask = [&](const char *name, std::initializer_list<uint8_t> request) {
    bmwExchange(Serial1, request.begin(), request.size(), BMW_REQUEST_GAP_MS, x);
    bmwPrintExchange(file.text, name, x);
    return x.result == BmwResult::Ok;
  };

  file.text.println("\nAddress tables, each read through the block before it");
  ask("Open session", {KWP_OPEN_SESSION, BMW_STANDARD_SESSION});
  for (uint8_t i = 0; i < BMW_BLOCK_COUNT && !left(); i++) {
    ask("Clear", {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_CLEAR});
    if (ask("Table", {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_FROM_BLOCK, 1, BMW_TABLE_BYTES,
                      BMW_BLOCKS[i].id, 0})) {
      ask("Read", {KWP_READ_BLOCK, BMW_OWN_BLOCK});
    }
    file.saveIfBig();
    t.step++;
    publish();
  }
  ask("Clear", {KWP_DEFINE_LIST, BMW_OWN_BLOCK, LIST_CLEAR});
  ask("Close session", {KWP_CLOSE_SESSION});
  if (left()) {
    return;
  }

  const PidCatalogEntry *all[BMW_CATALOG_SIZE];
  for (uint8_t i = 0; i < BMW_CATALOG_SIZE; i++) {
    all[i] = &BMW_CATALOG[i];
  }
  bmwGroups.plan(all, BMW_CATALOG_SIZE, bmwTierOf);
  bmwGroups.start(Serial1, x);
  file.text.println();
  bmwGroups.describe(file.text);
  uint16_t good = 0, asked = 0;
  const uint32_t start = millis();
  for (uint8_t i = 0; i < BMW_GROUP_TEST_PASSES && bmwGroups.active(); i++) {
    for (uint8_t g = 0; g < bmwGroups.groupCount(); g++) {
      if (bmwGroups.tier(g) == BMW_EVERY_PASS) {
        asked++;
        good += bmwGroups.read(g, Serial1, x, BMW_FAST_GAP_MS, BMW_REPLY_TIMEOUT_MS);
      }
    }
  }
  file.text.printf("Speed: %u of %u reads OK in %lu ms, %u passes\n", good, asked,
                   (unsigned long)(millis() - start), BMW_GROUP_TEST_PASSES);
  if (bmwGroups.usesList()) {
    bmwGroups.stop(Serial1, x);
  }
  t.step++;
}

// One read of the memory test, added to the report with its time.
void bmwMemoryRead(BmwReport &file, BmwExchange &x, const BmwMemoryRead &r) {
  char name[32];
  uint8_t request[5];
  uint8_t len;
  if (r.block) {
    request[0] = KWP_READ_BLOCK;
    request[1] = r.block;
    len = 2;
    snprintf(name, sizeof(name), "Block %02X @%lu", r.block, (unsigned long)millis());
  } else {
    request[0] = KWP_READ_MEMORY;
    request[1] = 0;
    request[2] = r.address >> 8;
    request[3] = r.address & 0xFF;
    request[4] = r.size;
    len = 5;
    snprintf(name, sizeof(name), "RAM %04X @%lu", r.address, (unsigned long)millis());
  }
  bmwExchange(Serial1, request, len, BMW_FAST_GAP_MS, x);
  bmwPrintExchange(file.text, name, x);
}

// Compares memory with the data blocks while the driver changes the revs.
template <typename Publish, typename Left>
void bmwMemoryTest(BmwReport &file, BmwExchange &x, BmwTestState &t, Publish publish, Left left) {
  file.text.println("\nMemory test, with changing revs. @ = ms since power-on");
  t.revs = true;
  publish();
  for (uint8_t round = 0; round < BMW_MEMORY_ROUNDS && !left(); round++) {
    for (const BmwMemoryRead &r : BMW_MEMORY_ROUND) {
      bmwMemoryRead(file, x, r);
      int32_t correction = 0;
      if (r.block == 0x14 && x.result == BmwResult::Ok &&
          bmwDecode(findInCatalog(BMW_CATALOG, BMW_CATALOG_SIZE, "KnkCor1"), x.rx + 6, x.rxLen - 7,
                    correction) &&
          correction != 0) {
        for (const BmwMemoryRead &k : BMW_KNOCK_MEMORY) {
          bmwMemoryRead(file, x, k);
        }
      }
    }
    file.saveIfBig();
    t.step++;
    publish();
  }
  t.revs = false;
}

// Asks the ECU to identify itself and reads every known data block. Then, with the engine off, it
// tests the fast way to read; with the engine running, it compares memory with the blocks. Saves the
// raw messages. Stops early if the user leaves the mode.
void runBmwTest() {
  static BmwExchange x; // too big for the task stack
  BmwReport file;
  StreamString &report = file.text;
  BmwTestState t = {};
  t.state = BmwState::Running;
  t.steps = 1 + BMW_BLOCK_COUNT;
  auto publish = [&] { updateShared([&](SharedState &s) { s.bmw = t; }); };
  auto left = [] { return appMode != AppMode::BmwTest; };
  auto print = [&](const char *name) {
    bmwPrintExchange(report, name, x);
    bmwPrintExchange(Serial, name, x);
  };

  publish();
  updateShared([](SharedState &s) { s.link = LinkState::Connecting; });
  report.printf("BMW diagnostic test, %lu baud, even parity\n", (unsigned long)BMW_BAUD);
  report.println("> request, < reply (raw hex), ms = first request byte to last reply byte\n");
  if (!bmwQuietWait(AppMode::BmwTest)) {
    return;
  }

  const uint8_t ident[] = {KWP_READ_IDENT, 0x80};
  for (uint8_t i = 0; i < BMW_IDENT_ATTEMPTS && !t.answered && !left(); i++) {
    bmwExchange(Serial1, ident, sizeof(ident), BMW_REQUEST_GAP_MS, x);
    print("Ident");
    t.badEcho |= x.result == BmwResult::BadEcho;
    t.answered = x.result == BmwResult::Ok || x.result == BmwResult::Refused;
  }
  t.step++;
  publish();
  updateShared([&](SharedState &s) {
    s.link = t.answered ? LinkState::Ok : LinkState::Failed;
  });

  for (uint8_t i = 0; t.answered && i < BMW_BLOCK_COUNT && !left(); i++) {
    char name[64];
    snprintf(name, sizeof(name), "Block %02X %s", BMW_BLOCKS[i].id, BMW_BLOCKS[i].name);
    const uint8_t read[] = {KWP_READ_BLOCK, BMW_BLOCKS[i].id};
    bmwExchange(Serial1, read, sizeof(read), BMW_REQUEST_GAP_MS, x);
    print(name);
    t.blocks += x.result == BmwResult::Ok;
    if (BMW_BLOCKS[i].id == 0x18 && x.result == BmwResult::Ok) {
      t.running = x.rx[8] || x.rx[9]; // RPM
    }
    t.step++;
    publish();
  }

  if (t.running && !left()) {
    t.steps += BMW_MEMORY_ROUNDS;
    bmwMemoryTest(file, x, t, publish, left);
  } else if (t.blocks && !left()) {
    t.steps += BMW_BLOCK_COUNT + 1;
    publish();
    bmwGroupTest(file, x, t, publish, left);
  }
  if (left()) {
    if (file.fileName()[0]) {
      report.println("\nStopped before the end");
      file.save();
    }
    return;
  }

  report.printf("\nECU answered: %s, blocks read: %u of %u, engine %s\n",
                t.answered ? "yes" : "no", t.blocks, BMW_BLOCK_COUNT,
                t.running ? "running" : "off");
  file.save();
  const bool saved = file.ok();
  Serial.printf("BMW test: %s %s\n", saved ? "saved" : "could not save", file.fileName());
  updateShared([&](SharedState &s) {
    s.bmw.saved = saved;
    strlcpy(s.bmw.fileName, file.fileName(), sizeof(s.bmw.fileName));
    s.bmw.state = BmwState::Done;
  });
}

void openBmwPort() {
  Serial1.end();
  Serial1.begin(BMW_BAUD, SERIAL_8E1, PIN_KLINE_RX, PIN_KLINE_TX);
}

// Owns the K-line until the user picks another mode. The OBD link must be set up again after.
void bmwTestMode() {
  enterMode(AppMode::BmwTest);
  openBmwPort();
  while (appMode == AppMode::BmwTest) {
    if (bmwTestRequested.exchange(false)) {
      runBmwTest();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Leaves the K-line alone until the user picks another mode. The ECU drops the link meanwhile, so
// it must be set up again after.
void waitWhileSendingLogs() {
  enterMode(AppMode::WifiLink);
  updateShared([](SharedState &s) { s.link = LinkState::Connecting; });
  while (appMode == AppMode::WifiLink) {
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Prints how BMW logging reads the values, and keeps it on the card for later questions.
void reportBmwGroups() {
  bmwGroups.describe(Serial);
  SdLock lock;
  if (!snapshot().sdMounted) {
    return;
  }
  File f = SD.open(BMW_GROUPS_FILENAME, FILE_WRITE);
  if (f) {
    bmwGroups.describe(f);
    f.close();
  }
}

// Groups the chosen parameters. If that fails, logging goes on with data blocks.
void startBmwGroups(BmwExchange &x) {
  {
    ParamLock lock;
    bmwGroupsStale = false;
    bmwGroups.plan(bmwParams.pids, bmwParams.count, bmwTierOf);
  }
  bmwGroups.start(Serial1, x);
  reportBmwGroups();
}

// Logs BMW values from the engine ECU until the user picks another mode.
void bmwLogMode() {
  static BmwExchange x; // too big for the task stack
  enterMode(AppMode::BmwLog);
  openBmwPort();
  updateShared([](SharedState &s) { s.link = LinkState::Connecting; });
  Serial.println("BMW: waiting for the ECU to end its OBD session...");
  if (!bmwQuietWait(AppMode::BmwLog)) {
    return;
  }

  while (appMode == AppMode::BmwLog) {
    updateShared([](SharedState &s) { s.link = LinkState::Connecting; });
    const uint8_t ident[] = {KWP_READ_IDENT, 0x80};
    bmwExchange(Serial1, ident, sizeof(ident), BMW_REQUEST_GAP_MS, x);
    if (x.result != BmwResult::Ok) {
      Serial.printf("BMW: no link (%s), retrying\n", bmwResultName(x.result));
      updateShared([](SharedState &s) { s.link = LinkState::Failed; });
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    Serial.println("BMW: link ESTABLISHED");
    startBmwGroups(x);
    updateShared([](SharedState &s) { s.link = LinkState::Ok; });

    memset(lastValid, 0, sizeof(lastValid));
    uint8_t badPasses = 0;
    uint32_t passIndex = 0;
    RateMeter rate;
    uint8_t restarts = 0;
    bool grouped = bmwGroups.active();
    while (appMode == AppMode::BmwLog && badPasses < MAX_BAD_PASSES) {
      applyLoggingRequest();
      const bool dropped = grouped && !bmwGroups.active(); // for example if the key was turned
      if (bmwGroupsStale || (dropped && restarts < BMW_MAX_RESTARTS)) {
        restarts += dropped;
        startBmwGroups(x);
      } else if (bmwGroups.needsRunningCheck() && !snapshot().logging) { // it would leave a gap
        bmwGroups.check(Serial1, x);
        reportBmwGroups();
      }
      grouped = bmwGroups.active();
      PassResult r = pollOnce(passIndex++);
      badPasses = r.attempted > 0 && r.good == 0 ? badPasses + 1 : 0;
      vTaskDelay(1); // lets the idle task run (watchdog)
      rate.countPass();
    }
    if (badPasses >= MAX_BAD_PASSES) {
      handleLinkLost();
    }
  }
  if (bmwGroups.usesList()) {
    bmwGroups.stop(Serial1, x);
  }
  applyLoggingRequest(); // closes a log that was open when the mode changed
}

void loggerTask(void *) {
  obd.begin(Serial1, PIN_KLINE_RX, PIN_KLINE_TX);
  uint8_t interbyteMs = KLINE_FAST_INTERBYTE_MS;
  bool pidsReported = false;

  for (;;) {
    const AppMode wanted = appMode;
    if (wanted == AppMode::BmwTest) {
      bmwTestMode();
      continue;
    }
    if (wanted == AppMode::BmwLog) {
      bmwLogMode();
      continue;
    }
    if (wanted == AppMode::WifiLink) {
      waitWhileSendingLogs();
      continue;
    }
    if (wanted != runMode) {
      enterMode(wanted);
    }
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
    // A clear asked for before the link dropped must not run now, but an unfinished read should.
    clearRequested = false;
    if (runMode == AppMode::Codes && snapshot().codes.state != ScanState::Done) {
      scanRequested = true;
    }
    updateShared([](SharedState &s) { s.link = LinkState::Ok; });
    if (!pidsReported) {
      pidsReported = reportSupportedPids();
    }

    memset(lastValid, 0, sizeof(lastValid));
    uint8_t badPasses = 0;
    uint32_t passIndex = 0;
    bool anyGood = false;
    RateMeter rate;

    for (;;) {
      applyLoggingRequest();

      const AppMode next = appMode;
      if (!isObdMode(next)) {
        break;
      }
      if (next != runMode) {
        applyLoggingRequest(); // in case the mode changed just after the call above
        enterMode(next);
        rate.restart();
      }

      PassResult r = runMode == AppMode::Codes ? codesPass() : pollOnce(passIndex++);
      if (r.good > 0) {
        anyGood = true;
      }
      if (r.attempted > 0 && r.good == 0) {
        if (++badPasses >= MAX_BAD_PASSES) {
          break;
        }
      } else if (r.good > 0 || runMode == AppMode::Logging) {
        badPasses = 0;
      }
      // Lets the idle task run (watchdog) even if a pass made no blocking K-line reads.
      vTaskDelay(1);
      if (runMode == AppMode::Logging) {
        rate.countPass();
      }
    }

    if (!isObdMode(appMode)) {
      applyLoggingRequest(); // closes a log that was open when the mode changed
      continue;
    }
    handleLinkLost();
    if (!anyGood && interbyteMs < KLINE_SAFE_INTERBYTE_MS) {
      interbyteMs = KLINE_SAFE_INTERBYTE_MS;
      Serial.printf("K-line: no answers at fast timing, falling back to %u ms inter-byte gap\n",
                    interbyteMs);
    }
  }
}

// Without a card-detect switch, presence is inferred: while idle, opening the root directory
// forces a status command to the card, which fails once the card is gone. While unmounted,
// remounting is retried until a card answers. Runs separately from the logger task because
// K-line init blocks that task for seconds. Never touches the card while a log is open or a file
// is being sent; write and read errors cover those cases.
constexpr uint32_t SD_PROBE_INTERVAL_MS = 1000;
constexpr uint32_t SD_REMOUNT_INTERVAL_MS = 2000;

void sdMonitorTask(void *) {
  uint32_t lastRemount = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(SD_PROBE_INTERVAL_MS));
    SdLock lock;
    if (logFile || logServerUsingCard) {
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

// ------------------------------------------------------------- Wi-Fi link ---

// Returns this unit's Wi-Fi password, making one up the first time. Wi-Fi must be on already:
// the radio is what makes esp_random() truly random.
String wifiPassword() {
  Preferences prefs;
  prefs.begin(PREFS_NAME);
  String password = prefs.getString("wifipass", "");
  if (password.length() != WIFI_PASSWORD_LEN) {
    const char letters[] = "abcdefghjkmnpqrstuvwxyz23456789"; // none that look alike
    password = "";
    for (uint8_t i = 0; i < WIFI_PASSWORD_LEN; i++) {
      password += letters[esp_random() % (sizeof(letters) - 1)];
    }
    prefs.putString("wifipass", password);
  }
  prefs.end();
  return password;
}

// Moves the upload to a new state, if it is in one of the given states.
bool claimUpdate(std::initializer_list<UpdateState> from, UpdateState to) {
  bool claimed = false;
  updateShared([&](SharedState &s) {
    for (UpdateState state : from) {
      claimed = claimed || s.transfer.update.state == state;
    }
    if (claimed) {
      s.transfer.update.state = to;
    }
  });
  return claimed;
}

FirmwareUpdateHooks firmwareHooks() {
  FirmwareUpdateHooks hooks = {};
  hooks.begin = [] {
    if (!claimUpdate({UpdateState::None, UpdateState::Failed}, UpdateState::Receiving)) {
      return false;
    }
    updateShared([](SharedState &s) { s.transfer.update.percent = 0; });
    return true;
  };
  hooks.allowed = [] { return appMode == AppMode::WifiLink; };
  hooks.onProgress = [](uint8_t percent) {
    updateShared([&](SharedState &s) { s.transfer.update.percent = percent; });
  };
  hooks.onReady = [](const char *version) {
    updateShared([&](SharedState &s) {
      strlcpy(s.transfer.update.version, version, sizeof(s.transfer.update.version));
      s.transfer.update.state = UpdateState::Ready;
    });
  };
  hooks.onFailed = [](const char *reason) {
    updateShared([&](SharedState &s) {
      s.transfer.update.error = reason;
      s.transfer.update.state = UpdateState::Failed;
    });
  };
  return hooks;
}

bool startTransfer() {
  updateShared([](SharedState &s) {
    s.transfer = {};
    s.transfer.wifi = WifiState::Starting;
  });
  LogServerHooks hooks = {};
  hooks.cardMutex = sdMutex;
  hooks.cardReady = [] {
    return appMode == AppMode::WifiLink && !logOpen && snapshot().sdMounted;
  };
  // Only what logging and BMW TEST save. That leaves out the settings, the reports that the logger
  // writes again by itself, and anything else on the card.
  hooks.mayDelete = [](const char *fileName) {
    return isNumberedFile(fileName, SD_LOG_PREFIX, SD_LOG_SUFFIX) ||
           isNumberedFile(fileName, BMW_REPORT_PREFIX, BMW_REPORT_SUFFIX);
  };
  hooks.onSend = [](const char *fileName, SendState state) {
    if (state != SendState::Sending) {
      Serial.printf("Wi-Fi: %s %s\n", fileName, state == SendState::Sent ? "sent" : "NOT sent");
    }
    updateShared([&](SharedState &s) {
      s.transfer.send = state;
      strlcpy(s.transfer.fileName, fileName, sizeof(s.transfer.fileName));
    });
  };

  WiFi.persistent(false);
  if (!WiFi.mode(WIFI_AP)) {
    return false;
  }
  String password = wifiPassword();
  if (!WiFi.softAP(WIFI_NAME, password) || !startLogServer(hooks, firmwareHooks())) {
    return false;
  }
  String address = WiFi.softAPIP().toString();
  Serial.printf("Wi-Fi: network %s is on, page at http://%s\n", WIFI_NAME, address.c_str());
  updateShared([&](SharedState &s) {
    strlcpy(s.transfer.password, password.c_str(), sizeof(s.transfer.password));
    strlcpy(s.transfer.address, address.c_str(), sizeof(s.transfer.address));
    s.transfer.wifi = WifiState::Ready;
  });
  return true;
}

void stopTransfer() {
  stopLogServer();
  WiFi.mode(WIFI_OFF);
  Serial.println("Wi-Fi: off");
}

// The slot of the firmware being installed, kept in flash until the user has been told how it went.
constexpr char PREF_UPDATE_SLOT[] = "updateslot";
constexpr uint32_t TRIAL_MS = 10000; // how long new firmware has to run before it is kept

// Restarts into the uploaded firmware. Only returns if that fails.
void installUpdate() {
  Preferences prefs;
  prefs.begin(PREFS_NAME);
  prefs.putUInt(PREF_UPDATE_SLOT, esp_ota_get_next_update_partition(nullptr)->address);
  if (installFirmware()) {
    Serial.println("Update: restarting into the new version");
    prefs.end();
    ESP.restart();
  }
  prefs.remove(PREF_UPDATE_SLOT);
  prefs.end();
}

// Replaces a weak function of the framework, which would keep new firmware before setup() has run.
extern "C" bool verifyRollbackLater() { return true; }

// Finds out what this start means for an update. Called before the tasks start.
UpdateNotice noticeAtStart() {
  if (isFirmwareOnTrial()) {
    return UpdateNotice::Checking;
  }
  Preferences prefs;
  prefs.begin(PREFS_NAME);
  const uint32_t slot = prefs.getUInt(PREF_UPDATE_SLOT, 0);
  if (slot != 0) {
    prefs.remove(PREF_UPDATE_SLOT);
  }
  prefs.end();
  if (slot == 0) {
    return UpdateNotice::None;
  }
  return slot == esp_ota_get_running_partition()->address ? UpdateNotice::Updated
                                                          : UpdateNotice::Reverted;
}

// Keeps new firmware once it has shown that it can take the next update: Wi-Fi and the page start,
// and the screen task runs. Goes back to the old firmware otherwise. A crash or power cut before
// then also goes back.
void finishTrial() {
  Serial.printf("Update: checking version %s\n", runningFirmwareVersion());
  const bool wifiWorks = startTransfer();
  stopTransfer();
  updateShared([](SharedState &s) { s.transfer = {}; });
  const uint32_t passes = uiPasses;
  while (millis() < TRIAL_MS) {
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  if (!wifiWorks || uiPasses == passes) {
    Serial.println("Update: this version does not work, going back");
    revertFirmware();
    Serial.println("Update: there is no older version to go back to");
  }
  keepFirmware();
  Preferences prefs;
  prefs.begin(PREFS_NAME);
  prefs.remove(PREF_UPDATE_SLOT);
  prefs.end();
  Serial.println("Update: the new version is kept");
  updateNotice = UpdateNotice::Updated;
}

// Turns Wi-Fi on and off with the mode. Runs in its own task because both take a while, and the
// logger task can be busy for seconds with K-line init.
void transferTask(void *) {
  if (updateNotice == UpdateNotice::Checking) {
    finishTrial();
  }
  bool on = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(50));
    bool wanted = appMode == AppMode::WifiLink;
    if (wanted && !on) {
      on = true;
      if (!startTransfer()) {
        Serial.println("Wi-Fi: could not start");
        stopTransfer();
        updateShared([](SharedState &s) { s.transfer.wifi = WifiState::Failed; });
      }
    } else if (!wanted && on) {
      on = false;
      stopTransfer();
      updateShared([](SharedState &s) { s.transfer = {}; });
    } else if (on && snapshot().transfer.wifi == WifiState::Ready) {
      uint8_t phones = WiFi.softAPgetStationNum();
      updateShared([&](SharedState &s) { s.transfer.phones = phones; });
    }
  }
}

// -------------------------------------------------------------------- UI ----

LGFX lcd;
LGFX_Sprite statusSpr(&lcd);
LGFX_Sprite cellSpr(&lcd);
LGFX_Sprite buttonSpr(&lcd);

constexpr int16_t SCREEN_W = 240;
constexpr int16_t SCREEN_H = 320;
constexpr int16_t STATUS_H = 48;
constexpr int16_t CELL_W = SCREEN_W / 2;
constexpr int16_t CELL_H = 34;
constexpr int16_t GRID_Y = STATUS_H + 4;
constexpr int16_t BUTTON_Y = 272;
constexpr int16_t BUTTON_H = 44;
constexpr size_t CELL_TEXT_MAX = 12;
constexpr int16_t MENU_BTN_W = 62;
constexpr int16_t MENU_BTN_X = SCREEN_W - MENU_BTN_W;

// Between the status bar and the bottom buttons.
constexpr int16_t BODY_Y = STATUS_H;
constexpr int16_t BODY_H = BUTTON_Y - STATUS_H;

// Menu: one large button per mode, and one for the parameter picker.
constexpr int16_t MENU_ITEM_Y = BODY_Y + 4;
constexpr uint8_t MENU_ITEMS = SHOW_BMW_TEST ? 6 : 5;
constexpr int16_t MENU_ITEM_PITCH = (SCREEN_H - MENU_ITEM_Y) / MENU_ITEMS;
constexpr int16_t MENU_ITEM_H = MENU_ITEM_PITCH - 4;

// Parameter picker: a titled grid of catalog entries, in the pages listed with the catalog.
constexpr uint8_t PICK_COLS = 3;
constexpr uint8_t PICK_ROWS = 6;
constexpr int16_t PICK_TITLE_H = 18;
constexpr int16_t PICK_Y = STATUS_H + 2 + PICK_TITLE_H;
constexpr int16_t PICK_W = SCREEN_W / PICK_COLS;
constexpr int16_t PICK_H = 34;
constexpr uint8_t PICK_PER_PAGE = PICK_COLS * PICK_ROWS;
static_assert(PID_CATALOG_SIZE <= MAX_LOG_PARAMS && BMW_CATALOG_SIZE <= MAX_LOG_PARAMS,
              "every parameter must be loggable at once");
static_assert(pagesHold(PID_PAGES, PID_CATALOG_SIZE, PICK_PER_PAGE) &&
                  pagesHold(BMW_PAGES, BMW_CATALOG_SIZE, PICK_PER_PAGE),
              "the picker's pages must list every parameter once, without overfilling a page");
static_assert(GRID_Y + (MAX_SHOWN_PARAMS + 1) / 2 * (CELL_H + 2) <= BUTTON_Y,
              "the values overlap the logging button");
static_assert(PICK_Y + PICK_ROWS * PICK_H <= BUTTON_Y, "parameter picker overlaps the buttons");

// Code list: a two-column grid under two header lines.
constexpr int16_t CODES_GRID_Y = 100;
constexpr uint8_t CODES_PER_PAGE = 8;

// Wi-Fi link: a heading, a QR code, and two lines of text.
constexpr int16_t QR_SIZE = 116; // 4 pixels per module for up to 53 characters
constexpr int16_t QR_MARGIN = 16; // scanners need 4 white modules around the code
constexpr int16_t QR_Y = 74;

constexpr uint16_t C_BG = 0x0000;
constexpr uint16_t C_CELL = 0x10A2;
constexpr uint16_t C_TEXT = 0xFFFF;
constexpr uint16_t C_DIM = 0x8410;
constexpr uint16_t C_LABEL = 0xDEFB; // names of the values
constexpr uint16_t C_GOOD = 0x07E0;
constexpr uint16_t C_WARN = 0xFFE0;
constexpr uint16_t C_BAD = 0xF800;
constexpr uint16_t C_BTN_OFF = 0x0320;
constexpr uint16_t C_BTN_ON = 0xA000;
constexpr uint16_t C_BTN_DISABLED = 0x2104;
constexpr uint16_t C_BTN_MENU = 0x2A6B;

// Every screen but Mode is drawn over the current mode, which keeps running behind it.
enum class Screen : uint8_t { Mode, Menu, ConfirmClear, Params, ParamsNotSaved, UpdateNotice };
Screen screen = Screen::Mode;
uint8_t codesPage = 0;

void drawSplash() {
  lcd.fillScreen(C_BG);
  lcd.setFont(&fonts::FreeSansBold24pt7b);
  lcd.setTextDatum(lgfx::middle_center);
  lcd.setTextColor(C_TEXT);
  lcd.drawString("K-Logger", SCREEN_W / 2, SCREEN_H / 2);
}

void drawStatus(const SharedState &s) {
  statusSpr.fillSprite(C_BG);
  statusSpr.setFont(&fonts::Font2);
  statusSpr.setTextDatum(lgfx::top_left);

  const char *linkText = "CONNECTING...";
  uint16_t linkColor = C_WARN;
  if (appMode == AppMode::WifiLink) {
    linkText = "PAUSED";
    linkColor = C_DIM;
  } else if (s.link == LinkState::Ok) {
    linkText = "CONNECTED";
    linkColor = C_GOOD;
  } else if (s.link == LinkState::Failed) {
    linkText = "NO LINK";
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

  if (isLogMode(appMode)) {
    char rate[16];
    snprintf(rate, sizeof(rate), "%u Hz", s.passesPerSec);
    statusSpr.setTextColor(C_TEXT);
    statusSpr.setTextDatum(lgfx::top_right);
    statusSpr.drawString(rate, MENU_BTN_X - 6, 26);
  }

  statusSpr.fillRoundRect(MENU_BTN_X, 2, MENU_BTN_W - 4, STATUS_H - 6, 6, C_BTN_MENU);
  statusSpr.setTextColor(C_TEXT);
  statusSpr.setTextDatum(lgfx::middle_center);
  statusSpr.drawString(screen == Screen::Menu || screen == Screen::Params ? "BACK" : "MENU",
                       MENU_BTN_X + (MENU_BTN_W - 4) / 2, STATUS_H / 2 - 1);

  statusSpr.pushSprite(0, 0);
}

void drawCell(uint8_t i, const PidCatalogEntry *entry, const char *text, bool valid) {
  cellSpr.fillSprite(C_CELL);
  cellSpr.setFont(&fonts::Font2);
  cellSpr.setTextColor(C_LABEL);
  cellSpr.setTextDatum(lgfx::middle_left);
  cellSpr.drawString(entry->name, 6, CELL_H / 2);

  cellSpr.setFont(&fonts::Font4);
  cellSpr.setTextColor(valid ? C_TEXT : C_DIM);
  cellSpr.setTextDatum(lgfx::middle_right);
  cellSpr.drawString(text, CELL_W - 6, CELL_H / 2);

  int16_t x = (i % 2) * CELL_W;
  int16_t y = GRID_Y + (i / 2) * (CELL_H + 2);
  cellSpr.pushSprite(x, y);
}

// Two half-width buttons in the bottom button area.
void drawButtonPair(const char *left, uint16_t leftColor, const char *right, uint16_t rightColor,
                    bool enabled) {
  buttonSpr.fillSprite(C_BG);
  buttonSpr.setFont(&fonts::Font4);
  buttonSpr.setTextColor(enabled ? C_TEXT : C_DIM);
  buttonSpr.setTextDatum(lgfx::middle_center);
  constexpr int16_t half = SCREEN_W / 2;
  buttonSpr.fillRoundRect(4, 0, half - 8, BUTTON_H, 8, enabled ? leftColor : C_BTN_DISABLED);
  buttonSpr.fillRoundRect(half + 4, 0, half - 8, BUTTON_H, 8,
                          enabled ? rightColor : C_BTN_DISABLED);
  buttonSpr.drawString(left, half / 2, BUTTON_H / 2);
  buttonSpr.drawString(right, half + half / 2, BUTTON_H / 2);
  buttonSpr.pushSprite(0, BUTTON_Y);
}

void drawMenuItem(uint8_t index, const char *title, const char *detail, uint16_t color) {
  int16_t y = MENU_ITEM_Y + index * MENU_ITEM_PITCH;
  lcd.fillRoundRect(4, y, SCREEN_W - 8, MENU_ITEM_H, 8, color);
  lcd.setTextDatum(lgfx::middle_center);
  lcd.setTextColor(C_TEXT);
  lcd.setFont(&fonts::Font4);
  lcd.drawString(title, SCREEN_W / 2, y + MENU_ITEM_H / 2 - 7);
  lcd.setFont(&fonts::Font2);
  lcd.drawString(detail, SCREEN_W / 2, y + MENU_ITEM_H / 2 + 12);
}

// The columns of an open log are fixed, so parameters cannot change while logging. Logs can only be
// sent when none is being written.
bool loggingActive(const SharedState &s) { return s.logging || loggingRequested; }

void drawMenu(bool logging) {
  const AppMode mode = appMode;
  auto modeItem = [&](uint8_t index, AppMode itemMode, const char *title, const char *detail) {
    const bool current = mode == itemMode;
    drawMenuItem(index, title,
                 current                                  ? "Current mode"
                 : logging && !isLogMode(itemMode)        ? "Stops the current log"
                                                          : detail,
                 current ? C_BTN_OFF : C_BTN_MENU);
  };
  modeItem(0, AppMode::Logging, "LOGGING", "Standard OBD values");
  modeItem(1, AppMode::BmwLog, "BMW LOGGING", "Air mass, injection, knock");
  modeItem(2, AppMode::Codes, "CODE SCAN", "Read and clear codes");
  drawMenuItem(3, "PARAMETERS",
               logging           ? "Stop logging first"
               : isBmwMode(mode) ? "Choose what BMW logging logs"
                                 : "Choose what is logged",
               logging ? C_BTN_DISABLED : C_BTN_MENU);
  const bool sending = mode == AppMode::WifiLink;
  drawMenuItem(4, "WIFI LINK",
               sending   ? "Current mode"
               : logging ? "Stop logging first"
                         : "Logs and updates by phone",
               sending   ? C_BTN_OFF
               : logging ? C_BTN_DISABLED
                         : C_BTN_MENU);
  if (SHOW_BMW_TEST) {
    modeItem(5, AppMode::BmwTest, "BMW TEST", "Save raw engine data");
  }
}

// ------------------------------------------------------ parameter picker ----

ParamList *pickList = &obdParams; // the list being edited
uint8_t picked[MAX_LOG_PARAMS];   // catalog indexes, in the order they were tapped
uint8_t pickedCount = 0;
uint8_t pickPage = 0;
uint32_t pickRevision = 0;     // bumped on every change so the screen is redrawn

// Place of a parameter in the selection, from 1, or 0 if it is not selected.
uint8_t pickedPlace(uint8_t index) {
  for (uint8_t i = 0; i < pickedCount; i++) {
    if (picked[i] == index) {
      return i + 1;
    }
  }
  return 0;
}

// Adds a parameter at the end, or takes it out and moves those after it up.
void togglePicked(uint8_t index) {
  const uint8_t place = pickedPlace(index);
  if (place) {
    pickedCount--;
    memmove(&picked[place - 1], &picked[place], pickedCount - (place - 1));
  } else {
    picked[pickedCount++] = index;
  }
}

void openParamPicker() {
  pickList = &paramsFor(appMode);
  pickPage = 0;
  pickedCount = 0;
  for (uint8_t i = 0; i < pickList->count; i++) {
    const uint8_t index = pickList->pids[i] - pickList->catalog;
    if (!pickedPlace(index)) { // KCONFIG.TXT may list it twice
      picked[pickedCount++] = index;
    }
  }
  screen = Screen::Params;
}

// Catalog index of the first parameter on the page being shown.
uint8_t pickPageStart() {
  uint8_t start = 0;
  for (uint8_t i = 0; i < pickPage; i++) {
    start += pickList->pages[i].count;
  }
  return start;
}

// SAVE, CLEAR and, if there is more than one page, a button for the next page. BACK leaves without
// saving.
void drawPickerButtons() {
  const uint8_t pages = pickList->pageCount;
  char next[12];
  snprintf(next, sizeof(next), "%u/%u >", pickPage + 1, pages);
  const char *const labels[] = {"SAVE", "CLEAR", next};
  const uint16_t edit = pickedCount ? C_BTN_OFF : C_BTN_DISABLED;
  const uint16_t colors[] = {edit, pickedCount ? C_BTN_MENU : C_BTN_DISABLED, C_BTN_MENU};
  const uint8_t buttons = pages > 1 ? 3 : 2;
  const int16_t w = SCREEN_W / buttons;
  buttonSpr.fillSprite(C_BG);
  buttonSpr.setFont(pages > 1 ? (const lgfx::IFont *)&fonts::Font2 : &fonts::Font4);
  buttonSpr.setTextColor(C_TEXT);
  buttonSpr.setTextDatum(lgfx::middle_center);
  for (uint8_t i = 0; i < buttons; i++) {
    buttonSpr.fillRoundRect(i * w + 4, 0, w - 8, BUTTON_H, 8, colors[i]);
    buttonSpr.drawString(labels[i], i * w + w / 2, BUTTON_H / 2);
  }
  buttonSpr.pushSprite(0, BUTTON_Y);
}

// The number on a selected parameter is its place on the logging screen and in the log. Those that do
// not fit on the screen have another color.
void drawParamPicker() {
  const PickPage &page = pickList->pages[pickPage];
  const uint8_t start = pickPageStart();
  char text[20];
  lcd.setFont(&fonts::Font2);
  lcd.fillRect(0, PICK_Y - PICK_TITLE_H, SCREEN_W, PICK_TITLE_H, C_BG);
  lcd.setTextColor(C_TEXT);
  lcd.setTextDatum(lgfx::middle_left);
  lcd.drawString(page.title, 4, PICK_Y - PICK_TITLE_H / 2);
  snprintf(text, sizeof(text), "1-%u on screen", MAX_SHOWN_PARAMS);
  lcd.setTextColor(C_LABEL);
  lcd.setTextDatum(lgfx::middle_right);
  lcd.drawString(text, SCREEN_W - 4, PICK_Y - PICK_TITLE_H / 2);
  for (uint8_t cell = 0; cell < PICK_PER_PAGE; cell++) {
    const uint8_t i = start + cell;
    int16_t x = (cell % PICK_COLS) * PICK_W;
    int16_t y = PICK_Y + (cell / PICK_COLS) * PICK_H;
    if (cell >= page.count) {
      lcd.fillRect(x, y, PICK_W, PICK_H, C_BG); // left over from a fuller page
      continue;
    }
    const uint8_t place = pickedPlace(i);
    lcd.fillRoundRect(x + 2, y + 1, PICK_W - 4, PICK_H - 3, 5,
                      !place                      ? C_CELL
                      : place <= MAX_SHOWN_PARAMS ? C_BTN_OFF
                                                  : C_BTN_MENU);
    lcd.setTextColor(place ? C_TEXT : C_LABEL);
    lcd.setFont(&fonts::Font2);
    lcd.setTextDatum(lgfx::middle_center);
    lcd.drawString(pickList->catalog[i].name, x + PICK_W / 2, y + PICK_H / 2 + (place ? 5 : 0));
    if (place) {
      snprintf(text, sizeof(text), "%u", place);
      lcd.setFont(&fonts::Font8x8C64);
      lcd.setTextDatum(lgfx::top_left);
      lcd.drawString(text, x + 6, y + 4);
    }
  }
  drawPickerButtons();
}

// Makes the picked parameters the log list, in the order they were tapped. The first 12 are shown on
// screen, left to right and then down.
void applyPickedParams() {
  ParamLock lock;
  for (uint8_t i = 0; i < pickedCount; i++) {
    pickList->pids[i] = &pickList->catalog[picked[i]];
  }
  pickList->count = pickedCount;
  buildPollSchedule(*pickList);
  bmwGroupsStale = true;
  memset(lastValid, 0, sizeof(lastValid)); // readings belong to the old positions
  updateShared([](SharedState &s) { memset(s.valid, 0, sizeof(s.valid)); });
}

void saveParamPicker() {
  applyPickedParams();
  bool saved = saveConfig(*pickList);
  Serial.println(saved ? "Config: parameters saved to KCONFIG.TXT"
                       : "Config: parameters changed, but NOT saved to the card");
  screen = saved ? Screen::Mode : Screen::ParamsNotSaved;
}

void drawConfirmClear() {
  lcd.setTextDatum(lgfx::middle_center);
  lcd.setTextColor(C_WARN);
  lcd.setFont(&fonts::Font4);
  lcd.drawString("CLEAR CODES?", SCREEN_W / 2, 84);
  lcd.setTextColor(C_TEXT);
  lcd.setFont(&fonts::Font2);
  const char *const lines[] = {
      "Erases all trouble codes, their",
      "freeze-frame data and the",
      "emissions readiness monitors.",
      "This cannot be undone.",
      "",
      "Ignition ON, engine OFF.",
  };
  int16_t y = 118;
  for (const char *line : lines) {
    lcd.drawString(line, SCREEN_W / 2, y);
    y += 20;
  }
  drawButtonPair("CLEAR", C_BTN_ON, "CANCEL", C_BTN_MENU, true);
}

bool codesBusy(const SharedState &s) {
  return s.codes.state == ScanState::Reading || s.codes.state == ScanState::Clearing ||
         scanRequested || clearRequested;
}

bool codesButtonsEnabled(const SharedState &s) {
  return s.link == LinkState::Ok && s.codes.state != ScanState::Waiting && !codesBusy(s);
}

uint8_t codesPageCount(const SharedState &s) {
  return s.codes.state == ScanState::Done
             ? max(1, (s.codes.scan.kept + CODES_PER_PAGE - 1) / CODES_PER_PAGE)
             : 1;
}

void drawCodesMessage(const char *title, uint16_t color, const char *detail) {
  lcd.setTextDatum(lgfx::middle_center);
  lcd.setTextColor(color);
  lcd.setFont(&fonts::Font4);
  lcd.drawString(title, SCREEN_W / 2, 150);
  lcd.setTextColor(C_DIM);
  lcd.setFont(&fonts::Font2);
  lcd.drawString(detail, SCREEN_W / 2, 180);
}

void drawCodesBody(const SharedState &s) {
  const CodesState &c = s.codes;
  char text[40];
  lcd.fillRect(0, BODY_Y, SCREEN_W, BODY_H, C_BG);

  lcd.setFont(&fonts::Font2);
  lcd.setTextDatum(lgfx::top_left);
  lcd.setTextColor(C_DIM);
  lcd.drawString("CHECK ENGINE LIGHT", 4, 56);
  lcd.setTextDatum(lgfx::top_right);
  lcd.setTextColor(!c.statusKnown ? C_DIM : (c.status.milOn ? C_BAD : C_GOOD));
  lcd.drawString(!c.statusKnown ? "--" : (c.status.milOn ? "ON" : "OFF"), SCREEN_W - 4, 56);

  // Shown whatever the read-back finds, so a refused clear is never missed.
  if (c.clearResult != ClearResult::None && c.state != ScanState::Clearing) {
    bool ok = c.clearResult == ClearResult::Accepted;
    lcd.setTextDatum(lgfx::middle_center);
    lcd.setTextColor(ok ? C_GOOD : C_BAD);
    lcd.drawString(ok ? "Clear accepted by ECU" : "CLEAR FAILED - try engine off", SCREEN_W / 2, 252);
  }

  switch (c.state) {
  case ScanState::Waiting:
    drawCodesMessage(s.link == LinkState::Ok ? "PLEASE WAIT" : "NO K-LINE", C_DIM,
                     s.link == LinkState::Ok ? "" : "Codes are read once connected");
    return;
  case ScanState::Reading:
    drawCodesMessage("READING...", C_WARN, "");
    return;
  case ScanState::Clearing:
    drawCodesMessage("CLEARING...", C_WARN, "Keep the ignition on");
    return;
  case ScanState::Failed:
    drawCodesMessage("READ FAILED", C_BAD, "The ECU did not send its codes");
    return;
  case ScanState::Done:
    break;
  }

  const DtcScan &scan = c.scan;
  lcd.setTextDatum(lgfx::top_left);
  lcd.setTextColor(scan.stored ? C_BAD : C_DIM);
  snprintf(text, sizeof(text), "STORED %u", scan.stored);
  lcd.drawString(text, 4, 78);
  lcd.setTextColor(scan.pending ? C_WARN : C_DIM);
  if (scan.pendingKnown) {
    snprintf(text, sizeof(text), "PENDING %u", scan.pending);
  } else {
    strcpy(text, "PENDING --");
  }
  lcd.drawString(text, 84, 78);
  uint8_t pages = codesPageCount(s);
  if (pages > 1) {
    snprintf(text, sizeof(text), "%u/%u >", codesPage + 1, pages);
    lcd.setTextColor(C_TEXT);
    lcd.setTextDatum(lgfx::top_right);
    lcd.drawString(text, SCREEN_W - 4, 78);
  }

  if (scan.kept == 0) {
    if (scan.incomplete) {
      drawCodesMessage("READ AGAIN", C_WARN, "The ECU has codes it did not send");
    } else {
      drawCodesMessage("NO CODES", C_GOOD, scan.pendingKnown ? "" : "Pending codes not supported");
    }
    return;
  }

  for (uint8_t row = 0; row < CODES_PER_PAGE; row++) {
    uint8_t i = codesPage * CODES_PER_PAGE + row;
    if (i >= scan.kept) {
      break;
    }
    int16_t x = (row % 2) * CELL_W;
    int16_t y = CODES_GRID_Y + (row / 2) * (CELL_H - 2);
    formatDtc(scan.codes[i], text);
    lcd.fillRect(x + 1, y, CELL_W - 2, CELL_H - 4, C_CELL);
    lcd.setFont(&fonts::Font4);
    lcd.setTextDatum(lgfx::middle_center);
    lcd.setTextColor(i < scan.keptStored ? C_BAD : C_WARN);
    lcd.drawString(text, x + CELL_W / 2, y + (CELL_H - 4) / 2);
  }
  if (scan.incomplete) {
    snprintf(text, sizeof(text), "ECU reports %u stored codes", c.status.stored);
    lcd.setFont(&fonts::Font2);
    lcd.setTextDatum(lgfx::middle_center);
    lcd.setTextColor(C_WARN);
    lcd.drawString(text, SCREEN_W / 2, 234);
  }
}

void drawBmwBody(const SharedState &s) {
  const BmwTestState &t = s.bmw;
  char text[40];
  lcd.fillRect(0, BODY_Y, SCREEN_W, BODY_H, C_BG);
  if (t.state == BmwState::Waiting) {
    drawCodesMessage("PLEASE WAIT", C_DIM, "Finishing the last K-line task");
    return;
  }
  if (t.state == BmwState::Running) {
    if (t.revs) {
      snprintf(text, sizeof(text), "Round %u of %u", t.step - BMW_BLOCK_COUNT, BMW_MEMORY_ROUNDS);
      drawCodesMessage("CHANGE THE REVS", C_WARN, "Slowly: idle to 3000 and back");
      lcd.drawString(text, SCREEN_W / 2, 210);
      return;
    }
    snprintf(text, sizeof(text), "Request %u of %u", t.step + 1, t.steps);
    drawCodesMessage("TESTING...", C_WARN,
                     t.step == 0 ? "Waiting for a quiet K-line first" : text);
    return;
  }

  if (!t.answered) {
    drawCodesMessage("NO ANSWER", C_BAD,
                     t.badEcho ? "K-line fault: check the wiring" : "Is the ignition on?");
  } else {
    snprintf(text, sizeof(text), "%u of %u data blocks read", t.blocks, BMW_BLOCK_COUNT);
    drawCodesMessage("ECU ANSWERED", C_GOOD, text);
  }
  lcd.setTextColor(t.saved ? C_TEXT : C_BAD);
  snprintf(text, sizeof(text), "Saved to %s", t.fileName);
  lcd.drawString(t.saved ? text : "NOT SAVED: check the SD card", SCREEN_W / 2, 210);
  if (t.answered) {
    lcd.setTextColor(C_DIM);
    lcd.drawString(t.running ? "Memory test done" : "Settings test done",
                   SCREEN_W / 2, 234);
  }
}

void drawWideButton(const char *label, uint16_t color, uint16_t textColor) {
  buttonSpr.fillSprite(C_BG);
  buttonSpr.fillRoundRect(4, 0, SCREEN_W - 8, BUTTON_H, 8, color);
  buttonSpr.setFont(&fonts::Font4);
  buttonSpr.setTextColor(textColor);
  buttonSpr.setTextDatum(lgfx::middle_center);
  buttonSpr.drawString(label, SCREEN_W / 2, BUTTON_H / 2);
  buttonSpr.pushSprite(0, BUTTON_Y);
}

void drawButton(bool linkOk, bool requested) {
  if (!linkOk) {
    drawWideButton("NO K-LINE", C_BTN_DISABLED, C_DIM);
  } else if (requested) {
    drawWideButton("STOP LOGGING", C_BTN_ON, C_TEXT);
  } else {
    drawWideButton("START LOGGING", C_BTN_OFF, C_TEXT);
  }
}

// The first code joins the logger's network. Once a phone has joined, the second opens the page.
void drawTransferBody(const TransferState &t) {
  lcd.fillRect(0, BODY_Y, SCREEN_W, BODY_H, C_BG);
  if (t.wifi == WifiState::Failed) {
    drawCodesMessage("WI-FI FAILED", C_BAD, "Tap DONE, then try again");
    return;
  }
  if (t.wifi != WifiState::Ready) {
    drawCodesMessage("STARTING...", C_WARN, "Turning on Wi-Fi");
    return;
  }

  const bool joined = t.phones > 0;
  char qr[64];
  char line[40];
  if (joined) {
    snprintf(qr, sizeof(qr), "http://%s", t.address);
    strlcpy(line, qr, sizeof(line));
  } else {
    snprintf(qr, sizeof(qr), "WIFI:T:WPA;S:%s;P:%s;;", WIFI_NAME, t.password);
    snprintf(line, sizeof(line), "Wi-Fi name: %s", WIFI_NAME);
  }
  lcd.setFont(&fonts::Font2);
  lcd.setTextDatum(lgfx::middle_center);
  lcd.setTextColor(C_TEXT);
  lcd.drawString(joined ? "2. Scan to open the page" : "1. Scan to join the Wi-Fi", SCREEN_W / 2, 61);
  const int16_t box = QR_SIZE + 2 * QR_MARGIN;
  lcd.fillRect((SCREEN_W - box) / 2, QR_Y, box, box, TFT_WHITE);
  lcd.qrcode(qr, (SCREEN_W - QR_SIZE) / 2, QR_Y + QR_MARGIN, QR_SIZE, 1);
  lcd.setTextColor(C_TEXT);
  lcd.drawString(line, SCREEN_W / 2, 233);
  if (!joined) {
    snprintf(line, sizeof(line), "Password: %s", t.password);
    lcd.drawString(line, SCREEN_W / 2, 251);
  }
}

// Bottom text line once a phone has joined: what happened to the last file.
void drawTransferProgress(const TransferState &t) {
  if (t.wifi != WifiState::Ready || t.phones == 0) {
    return;
  }
  char text[LOG_SERVER_NAME_MAX + 16] = "";
  uint16_t color = C_WARN;
  if (t.send == SendState::Sending) {
    snprintf(text, sizeof(text), "Sending %s", t.fileName);
  } else if (t.send == SendState::Sent) {
    snprintf(text, sizeof(text), "Sent %s", t.fileName);
    color = C_GOOD;
  } else if (t.send == SendState::Failed) {
    snprintf(text, sizeof(text), "NOT SENT: %s", t.fileName);
    color = C_BAD;
  }
  lcd.fillRect(0, 242, SCREEN_W, 18, C_BG);
  lcd.setFont(&fonts::Font2);
  lcd.setTextDatum(lgfx::middle_center);
  lcd.setTextColor(color);
  lcd.drawString(text, SCREEN_W / 2, 251);
}

// Replaces the codes while there is an upload to show.
void drawUpdateBody(const FirmwareUpload &u) {
  lcd.fillRect(0, BODY_Y, SCREEN_W, BODY_H, C_BG);
  char text[FIRMWARE_VERSION_MAX + 8];
  if (u.state == UpdateState::Receiving) {
    drawCodesMessage("RECEIVING UPDATE", C_WARN, "Keep the page open on the phone");
  } else if (u.state == UpdateState::Installing) {
    drawCodesMessage("INSTALLING...", C_WARN, "Do not switch off");
  } else if (u.state == UpdateState::Failed) {
    drawCodesMessage("NOT UPDATED", C_BAD, u.error);
    lcd.drawString("Try again from the page.", SCREEN_W / 2, 200);
  } else {
    drawCodesMessage("INSTALL UPDATE?", C_WARN, "The logger will restart.");
    lcd.setTextColor(C_TEXT);
    snprintf(text, sizeof(text), "New: %s", u.version);
    lcd.drawString(text, SCREEN_W / 2, 210);
    snprintf(text, sizeof(text), "Now: %s", runningFirmwareVersion());
    lcd.drawString(text, SCREEN_W / 2, 230);
  }
}

void drawUpdateProgress(uint8_t percent) {
  constexpr int16_t x = 20, y = 205, w = SCREEN_W - 2 * x, h = 14;
  const int16_t filled = (w - 4) * percent / 100;
  lcd.drawRect(x, y, w, h, C_DIM);
  lcd.fillRect(x + 2, y + 2, filled, h - 4, C_GOOD);
}

void drawUpdateNotice(UpdateNotice notice) {
  lcd.fillRect(0, BODY_Y, SCREEN_W, BODY_H, C_BG);
  char text[FIRMWARE_VERSION_MAX + 16];
  snprintf(text, sizeof(text), "Version %s", runningFirmwareVersion());
  if (notice == UpdateNotice::Checking) {
    drawCodesMessage("CHECKING UPDATE", C_WARN, "Do not switch off for 10 seconds");
    drawWideButton("PLEASE WAIT", C_BTN_DISABLED, C_DIM);
    return;
  }
  if (notice == UpdateNotice::Updated) {
    drawCodesMessage("UPDATED", C_GOOD, text);
  } else {
    drawCodesMessage("UPDATE FAILED", C_BAD, "The new version did not work.");
    snprintf(text, sizeof(text), "Still on %s", runningFirmwareVersion());
    lcd.drawString(text, SCREEN_W / 2, 200);
  }
  drawWideButton("OK", C_BTN_MENU, C_TEXT);
}

void drawParamsNotSaved() {
  drawCodesMessage("NOT SAVED", C_WARN, "No card, or it could not be written.");
  lcd.drawString("In use until power-off.", SCREEN_W / 2, 200);
  drawButtonPair("RETRY", C_BTN_OFF, "OK", C_BTN_MENU, true);
}

uint8_t shownCount() { return min<uint8_t>(paramsFor(appMode).count, MAX_SHOWN_PARAMS); }

SharedState lastDrawn;
char lastCellText[MAX_SHOWN_PARAMS][CELL_TEXT_MAX];
bool lastCellValid[MAX_SHOWN_PARAMS];
bool lastRequested = false;
bool firstDraw = true;
Screen lastScreen = Screen::Mode;
AppMode lastMode = AppMode::Logging;
uint8_t lastCodesPage = 0;
bool lastCodesEnabled = false;
bool lastLoggingActive = false;
uint32_t lastPickRevision = 0;
UpdateNotice lastNotice = UpdateNotice::None;

void renderLogging(const SharedState &s);
void renderCodes(const SharedState &s);
void renderBmwTest(const SharedState &s);
void renderTransfer(const SharedState &s);

bool codesChanged(const CodesState &a, const CodesState &b) {
  return a.state != b.state || a.clearResult != b.clearResult || a.statusKnown != b.statusKnown ||
         a.status.milOn != b.status.milOn || a.status.stored != b.status.stored;
}

void renderIfChanged() {
  SharedState s = snapshot();
  AppMode mode = appMode;
  if (screen == Screen::ConfirmClear && !codesButtonsEnabled(s)) {
    screen = Screen::Mode; // the link dropped while asking
  }
  if (screen != lastScreen || mode != lastMode) {
    firstDraw = true;
    lcd.fillRect(0, BODY_Y, SCREEN_W, lcd.height() - BODY_Y, C_BG);
  }

  bool statusChanged = firstDraw || s.link != lastDrawn.link ||
                       s.sdMounted != lastDrawn.sdMounted ||
                       s.sdError != lastDrawn.sdError || s.logging != lastDrawn.logging ||
                       s.passesPerSec != lastDrawn.passesPerSec ||
                       strcmp(s.logName, lastDrawn.logName) != 0;
  if (statusChanged) {
    drawStatus(s);
  }

  if (screen == Screen::Menu) {
    bool active = loggingActive(s);
    if (firstDraw || active != lastLoggingActive) {
      drawMenu(active);
    }
    lastLoggingActive = active;
  } else if (screen == Screen::Params) {
    if (firstDraw || pickRevision != lastPickRevision) {
      drawParamPicker();
    }
    lastPickRevision = pickRevision;
  } else if (screen == Screen::ParamsNotSaved) {
    if (firstDraw) {
      drawParamsNotSaved();
    }
  } else if (screen == Screen::UpdateNotice) {
    const UpdateNotice notice = updateNotice;
    if (firstDraw || notice != lastNotice) {
      drawUpdateNotice(notice);
    }
    lastNotice = notice;
  } else if (screen == Screen::ConfirmClear) {
    if (firstDraw) {
      drawConfirmClear();
    }
  } else if (mode == AppMode::Codes) {
    renderCodes(s);
  } else if (mode == AppMode::BmwTest) {
    renderBmwTest(s);
  } else if (mode == AppMode::WifiLink) {
    renderTransfer(s);
  } else {
    renderLogging(s);
  }

  lastDrawn = s;
  lastScreen = screen;
  lastMode = mode;
  firstDraw = false;
}

void renderCodes(const SharedState &s) {
  if (codesPage >= codesPageCount(s)) {
    codesPage = 0;
  }
  if (firstDraw || codesPage != lastCodesPage || s.link != lastDrawn.link ||
      codesChanged(s.codes, lastDrawn.codes)) {
    drawCodesBody(s);
  }
  bool enabled = codesButtonsEnabled(s);
  if (firstDraw || enabled != lastCodesEnabled) {
    drawButtonPair("READ", C_BTN_OFF, "CLEAR", C_BTN_ON, enabled);
  }
  lastCodesPage = codesPage;
  lastCodesEnabled = enabled;
}

void renderBmwTest(const SharedState &s) {
  const BmwTestState &now = s.bmw;
  const BmwTestState &before = lastDrawn.bmw;
  if (firstDraw || now.state != before.state || now.step != before.step) {
    drawBmwBody(s);
    const bool done = now.state == BmwState::Done;
    drawWideButton("RUN AGAIN", done ? C_BTN_OFF : C_BTN_DISABLED, done ? C_TEXT : C_DIM);
  }
}

void renderTransfer(const SharedState &s) {
  const TransferState &now = s.transfer;
  const TransferState &before = lastDrawn.transfer;
  const UpdateState update = now.update.state;
  const bool updateChanged = firstDraw || update != before.update.state;
  if (updateChanged) {
    if (update == UpdateState::Ready) {
      drawButtonPair("INSTALL", C_BTN_OFF, "CANCEL", C_BTN_MENU, true);
    } else if (update == UpdateState::Installing) {
      drawWideButton("PLEASE WAIT", C_BTN_DISABLED, C_DIM);
    } else {
      drawWideButton(update == UpdateState::Receiving ? "CANCEL" : "DONE", C_BTN_MENU, C_TEXT);
    }
  }
  if (update != UpdateState::None) {
    if (updateChanged) {
      drawUpdateBody(now.update);
    }
    if (update == UpdateState::Receiving &&
        (updateChanged || now.update.percent != before.update.percent)) {
      drawUpdateProgress(now.update.percent);
    }
    return;
  }
  bool bodyChanged = updateChanged || now.wifi != before.wifi ||
                     (now.phones > 0) != (before.phones > 0);
  if (bodyChanged) {
    drawTransferBody(now);
  }
  if (bodyChanged || now.send != before.send || strcmp(now.fileName, before.fileName) != 0) {
    drawTransferProgress(now);
  }
}

void renderLogging(const SharedState &s) {
  bool requested = loggingRequested;
  const AppMode mode = appMode;
  const ParamList &list = paramsFor(mode);
  // Redraw a cell only when its on-screen text changes, not on every tenth.
  for (uint8_t i = 0; i < shownCount(); i++) {
    char text[CELL_TEXT_MAX];
    const PidCatalogEntry *entry = list.pids[i];
    const bool valid = s.valid[i] && s.mode == mode; // not left over from the other list
    if (valid) {
      formatFixed(s.values[i], valueDecimals(entry), screenDecimals(entry), text, sizeof(text));
    } else {
      strcpy(text, "--");
    }
    if (firstDraw || valid != lastCellValid[i] || strcmp(text, lastCellText[i]) != 0) {
      drawCell(i, entry, text, valid);
      strlcpy(lastCellText[i], text, sizeof(lastCellText[i]));
      lastCellValid[i] = valid;
    }
  }

  if (firstDraw || requested != lastRequested ||
      (s.link == LinkState::Ok) != (lastDrawn.link == LinkState::Ok)) {
    drawButton(s.link == LinkState::Ok, requested);
  }

  lastRequested = requested;
}

bool wasTouched = false;
uint32_t lastTapMs = 0;
AppMode modeBeforeSending = AppMode::Logging; // DONE goes back to it

// The last log mode is kept in flash, so it needs no card and survives a firmware update.
constexpr char PREF_BMW_LOG[] = "bmwlog";

AppMode loadLogMode() {
  Preferences prefs;
  prefs.begin(PREFS_NAME);
  const bool bmw = prefs.getBool(PREF_BMW_LOG, false);
  prefs.end();
  return bmw ? AppMode::BmwLog : AppMode::Logging;
}

// Writes only when the choice changed, to spare the flash.
void saveLogMode(AppMode mode) {
  if (mode == loadLogMode()) {
    return;
  }
  Preferences prefs;
  prefs.begin(PREFS_NAME);
  if (prefs.putBool(PREF_BMW_LOG, mode == AppMode::BmwLog) == 0) {
    Serial.println("Mode: could not be saved for the next start");
  }
  prefs.end();
}

void selectMode(AppMode mode) {
  screen = Screen::Mode;
  if (mode == appMode) {
    return;
  }
  loggingRequested = false; // closes the log; recording never resumes by itself
  codesPage = 0;
  appMode = mode;
  if (isLogMode(mode)) {
    saveLogMode(mode);
  }
}

void handleTap(int32_t x, int32_t y) {
  const SharedState &s = lastDrawn;
  const bool onButton = y >= BUTTON_Y && y < BUTTON_Y + BUTTON_H;
  const bool leftHalf = x < SCREEN_W / 2;

  if (screen == Screen::UpdateNotice) {
    if (onButton && updateNotice != UpdateNotice::Checking) {
      screen = Screen::Mode;
    }
    return;
  }
  if (appMode == AppMode::WifiLink && s.transfer.update.state == UpdateState::Installing) {
    return;
  }

  if (y < STATUS_H) {
    if (x >= MENU_BTN_X) {
      screen = screen == Screen::Menu ? Screen::Mode : Screen::Menu;
    }
    return;
  }

  if (screen == Screen::Menu) {
    const int32_t offset = y - MENU_ITEM_Y;
    if (offset < 0 || offset >= MENU_ITEMS * MENU_ITEM_PITCH ||
        offset % MENU_ITEM_PITCH >= MENU_ITEM_H) {
      return; // above or below the buttons, or in the gap between two
    }
    switch (offset / MENU_ITEM_PITCH) {
    case 0:
      selectMode(AppMode::Logging);
      break;
    case 1:
      selectMode(AppMode::BmwLog);
      break;
    case 2:
      selectMode(AppMode::Codes);
      break;
    case 3:
      if (!loggingActive(snapshot())) {
        openParamPicker();
      }
      break;
    case 4:
      if (appMode == AppMode::WifiLink) {
        screen = Screen::Mode;
      } else if (!loggingActive(snapshot())) {
        modeBeforeSending = appMode;
        selectMode(AppMode::WifiLink);
      }
      break;
    case 5:
      selectMode(AppMode::BmwTest);
      break;
    }
  } else if (screen == Screen::Params) {
    if (onButton) {
      const uint8_t pages = pickList->pageCount;
      const uint8_t button = x / (SCREEN_W / (pages > 1 ? 3 : 2));
      if (button == 1) {
        pickedCount = 0;
        pickRevision++;
      } else if (button >= 2) {
        pickPage = (pickPage + 1) % pages;
        pickRevision++;
      } else if (pickedCount > 0) {
        saveParamPicker();
      }
    } else if (y >= PICK_Y && y < PICK_Y + PICK_ROWS * PICK_H) {
      const uint8_t cell =
          (y - PICK_Y) / PICK_H * PICK_COLS + min<int32_t>(x / PICK_W, PICK_COLS - 1);
      if (cell < pickList->pages[pickPage].count) {
        togglePicked(pickPageStart() + cell);
        pickRevision++;
      }
    }
  } else if (screen == Screen::ParamsNotSaved) {
    if (onButton && (!leftHalf || saveConfig(*pickList))) {
      screen = Screen::Mode;
    }
  } else if (screen == Screen::ConfirmClear) {
    if (onButton) {
      if (leftHalf) {
        clearRequested = true;
      }
      screen = Screen::Mode;
    }
  } else if (appMode == AppMode::Codes) {
    if (onButton && codesButtonsEnabled(s)) {
      if (leftHalf) {
        scanRequested = true;
      } else {
        screen = Screen::ConfirmClear;
      }
    } else if (!onButton && y >= CODES_GRID_Y) {
      codesPage = (codesPage + 1) % codesPageCount(s);
    }
  } else if (appMode == AppMode::BmwTest) {
    if (onButton && s.bmw.state == BmwState::Done) {
      bmwTestRequested = true;
    }
  } else if (appMode == AppMode::WifiLink) {
    if (onButton && s.transfer.update.state == UpdateState::Ready) {
      if (!leftHalf) {
        claimUpdate({UpdateState::Ready}, UpdateState::None);
      } else if (claimUpdate({UpdateState::Ready}, UpdateState::Installing)) {
        renderIfChanged();
        installUpdate();
        firmwareHooks().onFailed("It could not be installed");
      }
    } else if (onButton) {
      selectMode(modeBeforeSending);
    }
  } else if (onButton && s.link == LinkState::Ok) {
    bool next = !loggingRequested;
    loggingRequested = next;
    Serial.printf("Touch: logging %s\n", next ? "requested" : "stop requested");
  }
}

void handleTouch() {
  int32_t x, y;
  bool touched = lcd.getTouch(&x, &y);
  if (touched && !wasTouched && millis() - lastTapMs > 250) {
    lastTapMs = millis();
    handleTap(x, y);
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
constexpr Rgb LED_BLUE = {0, 0, 255};     // code scan or BMW test, ECU answering
constexpr Rgb LED_CYAN = {0, 255, 255};   // Wi-Fi link mode

Rgb indicatorColor(const SharedState &s) {
  if (appMode == AppMode::WifiLink) {
    return LED_CYAN;
  }
  if (s.link != LinkState::Ok) {
    return LED_RED;
  }
  if (!isLogMode(appMode)) {
    return LED_BLUE;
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

uint32_t splashStart = 0;
bool splash = true;

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("=== K-Line Logger (ESP32) boot ===");
  Serial.printf("Version %s\n", runningFirmwareVersion());

  sdMutex = xSemaphoreCreateMutex();
  rowQueue = xStreamBufferCreateStatic(ROW_QUEUE_SIZE + 1, 1, rowQueueStorage, &rowQueueState);
  paramMutex = xSemaphoreCreateMutex();
  initIndicators();

  lcd.init();
  lcd.setRotation(0);
  drawSplash();
  lcd.setBrightness(SCREEN_BRIGHTNESS);
  splashStart = millis();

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
  appMode = loadLogMode();
  updateNotice = noticeAtStart();
  if (updateNotice != UpdateNotice::None) {
    screen = Screen::UpdateNotice;
  }

  // Logger runs on core 0; the Arduino loop (UI) stays on core 1.
  xTaskCreatePinnedToCore(loggerTask, "logger", 8192, nullptr, 3, nullptr, 0);
  xTaskCreatePinnedToCore(sdWriterTask, "sdwrite", 4096, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(sdMonitorTask, "sdmon", 4096, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(transferTask, "transfer", 6144, nullptr, 2, nullptr, 0);
  Serial.println("=== Ready ===");
}

// The K-line connects and an update is checked while the name is still on the screen.
void loop() {
  if (splash && millis() - splashStart >= SPLASH_MS) {
    splash = false;
    lcd.fillScreen(C_BG);
  }
  if (!splash) {
    handleTouch();
    renderIfChanged();
  }
  updateIndicators();
  uiPasses++;
  vTaskDelay(pdMS_TO_TICKS(10));
}
