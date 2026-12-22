#pragma once

#include <Arduino.h>
#include <SD.h>
#include <atomic>
#include <esp_http_server.h>
#include <memory>

// Web page that lists the files in the root of the SD card and sends the one that is tapped.
// It only reads the card. Every card access holds the card mutex, for one block at a time.

enum class SendState : uint8_t { None, Sending, Sent, Failed };

struct LogServerHooks {
  SemaphoreHandle_t cardMutex;
  // Whether the card can be read now. Called with cardMutex held; false also stops a download.
  bool (*cardReady)();
  void (*onSend)(const char *fileName, SendState state);
};

constexpr size_t LOG_SERVER_BLOCK = 4096;
constexpr size_t LOG_SERVER_NAME_MAX = 32; // including the terminator
constexpr const char *LOG_SERVER_FILE_PATH = "/logs/";

LogServerHooks logServerHooks;
httpd_handle_t logServer = nullptr;

// Set while a file or the directory is open. The card must not be unmounted then.
// Only changed with cardMutex held.
std::atomic<bool> logServerUsingCard{false};

constexpr const char *LOG_PAGE_START = R"(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>K-Logger files</title>
<style>
:root{color-scheme:light dark}
body{font:17px system-ui,sans-serif;max-width:560px;margin:0 auto;padding:20px 16px}
h1{font-size:24px;margin:0 0 4px}
p{margin:0 0 16px;opacity:.7}
ul{list-style:none;margin:0;padding:0}
a{display:flex;justify-content:space-between;gap:16px;padding:16px;margin-bottom:8px;
border-radius:10px;background:#8882;color:inherit;text-decoration:none;font-weight:600}
a:active{background:#8885}
span{font-weight:400;opacity:.7;white-space:nowrap}
</style></head><body><h1>K-Logger files</h1>
)";

// Newest first: the files have no dates, but their numbers only go up. CSV logs before the rest.
constexpr const char *LOG_PAGE_END = R"(</ul>
<script>
const list=document.querySelector('ul'),csv=e=>/\.csv$/i.test(e.dataset.n);
[...list.children].sort((a,b)=>csv(b)-csv(a)||
b.dataset.n.localeCompare(a.dataset.n,'en',{numeric:true})).forEach(e=>list.append(e));
if(!list.children.length)document.querySelector('p').textContent='There are no files on the card yet.';
</script></body></html>
)";

// Files that are listed and sent: .CSV and .TXT in the root, with a name that is safe to use as is
// in HTML, a URL and a header. This always holds for the logger's own files.
inline bool isServedName(const char *name) {
  size_t len = strlen(name);
  if (len < 5 || len >= LOG_SERVER_NAME_MAX || name[0] == '.') {
    return false;
  }
  for (const char *c = name; *c; c++) {
    if (!isalnum((unsigned char)*c) && !strchr("_-.", *c)) {
      return false;
    }
  }
  const char *ext = name + len - 4;
  return strcasecmp(ext, ".CSV") == 0 || strcasecmp(ext, ".TXT") == 0;
}

inline void formatFileSize(uint32_t bytes, char *out, size_t size) {
  if (bytes < 1024) {
    snprintf(out, size, "%lu B", (unsigned long)bytes);
  } else if (bytes < 1024 * 1024) {
    snprintf(out, size, "%lu KB", (unsigned long)((bytes + 512) / 1024));
  } else {
    snprintf(out, size, "%.1f MB", bytes / 1048576.0);
  }
}

struct CardMutexLock {
  CardMutexLock() { xSemaphoreTake(logServerHooks.cardMutex, portMAX_DELAY); }
  ~CardMutexLock() { xSemaphoreGive(logServerHooks.cardMutex); }
};

// Opens a path for reading. The result is empty if the card or the file is missing.
inline File openServed(const char *path) {
  CardMutexLock lock;
  if (!logServerHooks.cardReady()) {
    return File();
  }
  File f = SD.open(path, FILE_READ);
  logServerUsingCard = (bool)f;
  return f;
}

inline void closeServed(File &f) {
  CardMutexLock lock;
  f.close();
  logServerUsingCard = false;
}

inline esp_err_t handleLogList(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  String html = LOG_PAGE_START;
  File root = openServed("/");
  if (!root) {
    html += "<p>No SD card, or it cannot be read. Check the card, then reload this page.</p>"
            "</body></html>";
    return httpd_resp_send(req, html.c_str(), html.length());
  }

  html += "<p>Tap a file to download it.</p><ul>\n";
  esp_err_t err = ESP_OK;
  for (bool more = true; more && err == ESP_OK;) {
    {
      CardMutexLock lock;
      File entry = logServerHooks.cardReady() ? root.openNextFile() : File();
      more = entry;
      if (more && !entry.isDirectory() && isServedName(entry.name())) {
        char size[16];
        formatFileSize(entry.size(), size, sizeof(size));
        char row[160];
        snprintf(row, sizeof(row),
                 "<li data-n=\"%s\"><a href=\"%s%s\" download>%s<span>%s</span></a></li>\n",
                 entry.name(), LOG_SERVER_FILE_PATH, entry.name(), entry.name(), size);
        html += row;
      }
    }
    if (html.length() >= 1024) {
      err = httpd_resp_send_chunk(req, html.c_str(), html.length());
      html = "";
    }
  }
  closeServed(root);
  if (err != ESP_OK) {
    return err;
  }
  html += LOG_PAGE_END;
  err = httpd_resp_send_chunk(req, html.c_str(), html.length());
  return err == ESP_OK ? httpd_resp_send_chunk(req, nullptr, 0) : err;
}

inline bool sendAll(httpd_req_t *req, const char *data, size_t len) {
  while (len > 0) {
    int sent = httpd_send(req, data, len);
    if (sent <= 0) {
      return false;
    }
    data += sent;
    len -= sent;
  }
  return true;
}

// Sends one file. The length goes first, so the phone can show progress and can tell a download
// that was cut short from a complete one.
inline esp_err_t handleLogFile(httpd_req_t *req) {
  const char *start = req->uri + strlen(LOG_SERVER_FILE_PATH);
  char name[LOG_SERVER_NAME_MAX];
  size_t len = strcspn(start, "?");
  if (len >= sizeof(name)) {
    return httpd_resp_send_404(req);
  }
  memcpy(name, start, len);
  name[len] = '\0';
  std::unique_ptr<uint8_t[]> block(new (std::nothrow) uint8_t[LOG_SERVER_BLOCK]);
  if (!block) {
    return httpd_resp_send_500(req);
  }
  char path[LOG_SERVER_NAME_MAX + 1];
  snprintf(path, sizeof(path), "/%s", name);
  File f = isServedName(name) ? openServed(path) : File();
  if (!f || f.isDirectory()) {
    closeServed(f);
    return httpd_resp_send_404(req);
  }

  size_t left = f.size();
  logServerHooks.onSend(name, SendState::Sending);
  char header[256];
  int headerLen = snprintf(header, sizeof(header),
                           "HTTP/1.1 200 OK\r\n"
                           "Content-Type: %s\r\n"
                           "Content-Length: %u\r\n"
                           "Content-Disposition: attachment; filename=\"%s\"\r\n"
                           "Cache-Control: no-store\r\n\r\n",
                           strcasecmp(name + len - 4, ".CSV") == 0 ? "text/csv" : "text/plain",
                           (unsigned)left, name);
  bool ok = sendAll(req, header, headerLen);
  while (ok && left > 0) {
    size_t n = 0;
    {
      CardMutexLock lock;
      if (logServerHooks.cardReady()) {
        n = f.read(block.get(), min(left, LOG_SERVER_BLOCK));
      }
    }
    ok = n > 0 && sendAll(req, (const char *)block.get(), n);
    left -= n;
  }
  closeServed(f);
  logServerHooks.onSend(name, ok ? SendState::Sent : SendState::Failed);
  return ok ? ESP_OK : ESP_FAIL; // a failure closes the connection
}

inline bool startLogServer(const LogServerHooks &hooks) {
  logServerHooks = hooks;
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.stack_size = 8192;
  config.lru_purge_enable = true; // browsers leave idle connections open
  config.uri_match_fn = httpd_uri_match_wildcard;
  if (httpd_start(&logServer, &config) != ESP_OK) {
    logServer = nullptr;
    return false;
  }
  httpd_uri_t list = {};
  list.uri = "/";
  list.method = HTTP_GET;
  list.handler = handleLogList;
  httpd_uri_t file = {};
  file.uri = "/logs/*";
  file.method = HTTP_GET;
  file.handler = handleLogFile;
  return httpd_register_uri_handler(logServer, &list) == ESP_OK &&
         httpd_register_uri_handler(logServer, &file) == ESP_OK;
}

// Waits for a running download to notice that cardReady() is false.
inline void stopLogServer() {
  if (logServer) {
    httpd_stop(logServer);
    logServer = nullptr;
  }
}
