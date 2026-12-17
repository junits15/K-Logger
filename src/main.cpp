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

// ---------------------------------------------------------------- config ----

constexpr uint8_t MAX_LOG_PARAMS = 20;
constexpr uint8_t MAX_SHOWN_PARAMS = 12; // what fits on screen
constexpr const char *CONFIG_FILENAME = "/KCONFIG.TXT";
constexpr const char *SD_LOG_PREFIX = "KLOG_";
constexpr const char *SD_LOG_SUFFIX = ".CSV";

constexpr uint8_t MAX_BAD_PASSES = 3;        // passes with zero good reads before link is lost
constexpr uint32_t SD_FLUSH_INTERVAL_MS = 2000; // worst-case data lost on power cut
constexpr size_t SD_BLOCK_SIZE = 4096;       // write to the card in multiples of 512
constexpr size_t LOG_LINE_MAX = 192;         // 10 digits + 20 params * 7 chars + slack

// Analog lambda input
constexpr uint8_t LAMBDA_ADC_SAMPLES = 8; // averaged per row to reduce ADC noise

const PidCatalogEntry *logPids[MAX_LOG_PARAMS];
uint8_t logPidCount = 0;

// ---------------------------------------------------------- shared state ----

enum class LinkState : uint8_t { Connecting, Ok, Failed };

struct SharedState {
  int16_t values[MAX_LOG_PARAMS];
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
      f.printf("# %-10s: GPIO35 analog, %s\\n", PID_CATALOG[i].name, unit);
      continue;
    }
    f.printf("# %-10s: 0x%02X : %u\n", PID_CATALOG[i].name, PID_CATALOG[i].pid,
             PID_CATALOG[i].len);
  }
  f.println("#");
  f.println("# List one parameter name per line under [LOG], max 20.");
  f.println("# The first 12 are shown on screen; all are logged.");
  f.println("# Fewer parameters = higher sample rate.");
  f.println("# LAMBDA_V, LAMBDA and AFR use the external sensor on GPIO35.");
  f.println("# LAMBDA/AFR use the 10-point 0-5 V to 0.50-1.50 lambda curve in pids.h.");
  f.println("# AFR assumes gasoline stoichiometry (14.70:1); adjust the curve for your controller.");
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

// Runs once at boot, before the logger task exists, so the SD card has one user.
void loadConfig() {
  bool mounted = SD.begin(PIN_SD_CS, SPI, 25000000);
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

  portENTER_CRITICAL(&sharedMux);
  shared.sdMounted = mounted;
  portEXIT_CRITICAL(&sharedMux);
}

// ------------------------------------------------------------ logger core ----

OBD9141 obd;
File logFile;
char sdBuf[SD_BLOCK_SIZE + LOG_LINE_MAX];
size_t sdLen = 0;
uint32_t lastSdFlush = 0;

template <typename F> void updateShared(F fn) {
  portENTER_CRITICAL(&sharedMux);
  fn(shared);
  portEXIT_CRITICAL(&sharedMux);
}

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
    mounted = SD.begin(PIN_SD_CS, SPI, 25000000);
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

// Returns the lambda sensor voltage in millivolts, undoing the input divider.
uint32_t readLambdaMilliVolts() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < LAMBDA_ADC_SAMPLES; i++) {
    sum += analogReadMilliVolts(PIN_LAMBDA_ADC);
  }
  return sum / LAMBDA_ADC_SAMPLES * LAMBDA_DIVIDER_RATIO;
}

// Polls every PID once. Returns the number of successful K-line reads.
uint8_t pollOnce() {
  char line[LOG_LINE_MAX];
  size_t n = snprintf(line, sizeof(line), "%lu", (unsigned long)millis());
  uint8_t good = 0;
  uint32_t lambdaVoltage = 0;
  bool lambdaVoltageRead = false;

  for (uint8_t i = 0; i < logPidCount; i++) {
    line[n++] = ',';
    if (isAnalogPid(logPids[i])) {
      // Not a K-line read, so it doesn't count toward link health.
      if (!lambdaVoltageRead) {
        lambdaVoltage = readLambdaMilliVolts();
        lambdaVoltageRead = true;
      }
      uint16_t lambdaMilli = lambdaMilliFromVoltage(lambdaVoltage);
      int16_t value = (int16_t)lambdaVoltage;
      if (logPids[i]->pid == PID_ANALOG_LAMBDA_RATIO) {
        value = (int16_t)lambdaMilli;
      } else if (logPids[i]->pid == PID_ANALOG_AFR) {
        value = (int16_t)((lambdaMilli * (uint32_t)GASOLINE_STOICH_AFR_CENTI + 500) / 1000);
      }
      n += formatPidValue(logPids[i], value, line + n, sizeof(line) - n, 3);
      portENTER_CRITICAL(&sharedMux);
      shared.values[i] = value;
      shared.valid[i] = true;
      portEXIT_CRITICAL(&sharedMux);
      continue;
    }
    if (obd.getCurrentPID(logPids[i]->pid, logPids[i]->len)) {
      uint16_t raw = (logPids[i]->len == 2) ? obd.readUint16() : obd.readUint8();
      int16_t value = scalePid(logPids[i]->pid, raw);
      n += snprintf(line + n, sizeof(line) - n, "%d", value);
      good++;
      portENTER_CRITICAL(&sharedMux);
      shared.values[i] = value;
      shared.valid[i] = true;
      portEXIT_CRITICAL(&sharedMux);
    } else {
      portENTER_CRITICAL(&sharedMux);
      shared.valid[i] = false;
      portEXIT_CRITICAL(&sharedMux);
    }
    // The UART read loop busy-waits; yield so the idle task and watchdog stay happy.
    vTaskDelay(1);
  }
  line[n++] = '\n';

  if (logFile) {
    SdLock lock;
    if (logFile) {
      appendRow(line, n);
    }
  }
  return good;
}

void loggerTask(void *) {
  obd.begin(Serial1, PIN_KLINE_RX, PIN_KLINE_TX);

  for (;;) {
    updateShared([](SharedState &s) { s.link = LinkState::Connecting; });
    Serial.println("K-line: initializing (5-baud init, takes a few seconds)...");
    if (!obd.init()) {
      Serial.println("K-line: init FAILED, retrying");
      updateShared([](SharedState &s) { s.link = LinkState::Failed; });
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    Serial.println("K-line: link ESTABLISHED");
    updateShared([](SharedState &s) { s.link = LinkState::Ok; });

    uint8_t badPasses = 0;
    uint16_t passes = 0;
    uint32_t rateStart = millis();

    for (;;) {
      {
        SdLock lock;
        serviceLoggingRequest();
      }

      if (pollOnce() == 0) {
        if (++badPasses >= MAX_BAD_PASSES) {
          break;
        }
      } else {
        badPasses = 0;
      }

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
      if (SD.begin(PIN_SD_CS, SPI, 25000000)) {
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

void drawCell(uint8_t i, int16_t value, bool valid) {
  cellSpr.fillSprite(C_CELL);
  cellSpr.setFont(&fonts::Font2);
  cellSpr.setTextColor(C_DIM);
  cellSpr.setTextDatum(lgfx::middle_left);
  cellSpr.drawString(logPids[i]->name, 6, CELL_H / 2);

  char buf[12];
  if (valid) {
    formatPidValue(logPids[i], value, buf, sizeof(buf), 2);
  } else {
    strcpy(buf, "--");
  }
  cellSpr.setFont(&fonts::Font4);
  cellSpr.setTextColor(valid ? C_TEXT : C_DIM);
  cellSpr.setTextDatum(lgfx::middle_right);
  cellSpr.drawString(buf, CELL_W - 6, CELL_H / 2);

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

  for (uint8_t i = 0; i < shownCount(); i++) {
    if (firstDraw || s.valid[i] != lastDrawn.valid[i] ||
        (s.valid[i] && s.values[i] != lastDrawn.values[i])) {
      drawCell(i, s.values[i], s.valid[i]);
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
constexpr uint8_t LED_BRIGHTNESS = 128; // out of 255
constexpr uint8_t SCREEN_BRIGHTNESS = 255;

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

  // 11 dB attenuation covers the 0-2.5 V divided lambda signal.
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
