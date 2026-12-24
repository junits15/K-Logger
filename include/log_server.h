#pragma once

#include <Arduino.h>
#include <SD.h>
#include <atomic>
#include <esp_http_server.h>
#include <memory>

#include "firmware_update.h"
#include "zip_format.h"

// Web page that lists the files in the root of the SD card and sends the one that is tapped, or all
// of them in one ZIP file.
// The same page deletes logs, one request for each, and uploads new firmware, see firmware_update.h.
// Every card access holds the card mutex, for one block at a time.

enum class SendState : uint8_t { None, Sending, Sent, Failed };

struct LogServerHooks {
  SemaphoreHandle_t cardMutex;
  // Whether the card can be read now. Called with cardMutex held; false also stops a download.
  bool (*cardReady)();
  bool (*mayDelete)(const char *fileName);
  void (*onSend)(const char *fileName, SendState state);
};

constexpr size_t LOG_SERVER_BLOCK = 4096;
constexpr size_t LOG_SERVER_NAME_MAX = 32; // including the terminator
constexpr const char *LOG_SERVER_FILE_PATH = "/logs/";
constexpr const char *LOG_SERVER_ZIP_PATH = "/all";
constexpr const char *LOG_SERVER_ZIP_NAME = "K-Logger.zip";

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
button{display:block;width:100%;padding:16px;border:0;border-radius:10px;background:#8882;color:inherit;
font:inherit;font-weight:600}
button:active{background:#8885}
[hidden]{display:none!important}
button:disabled{opacity:.4}
.red{background:#b3261e;color:#fff}
.red:active{background:#8c1d18}
.picking .all,.picking #pick,.picking li:not([data-d]),#bar2{display:none}
.picking li a::before{content:'\25CB'}
.picking li a.on::before{content:'\25CF'}
.picking li a{justify-content:flex-start}
.picking li a span{margin-left:auto}
.picking li a.on{background:#b3261e55}
.picking #bar2{display:block;position:sticky;bottom:0;padding:12px 0;background:Canvas}
#ask{margin:0 0 12px;opacity:1;text-align:center}
.row{display:flex;gap:8px}
.all{justify-content:center;background:#0a6b2d;color:#fff;margin-bottom:20px}
.all:active{background:#084f22}
h2{font-size:20px;margin:32px 0 4px}
label{display:block;padding:16px;border-radius:10px;background:#8882;text-align:center;font-weight:600}
label:active{background:#8885}
label.busy{opacity:.5;pointer-events:none}
input{position:absolute;opacity:0;width:1px;height:1px}
progress{width:100%;margin-top:12px}
#msg{margin-top:12px;opacity:1}
span{font-weight:400;opacity:.7;white-space:nowrap}
</style></head><body><h1>K-Logger files</h1>
)";

// Newest first: the files have no dates, but their numbers only go up. CSV logs before the rest.
//
// Deleting: "Delete logs" leaves only the files that may be deleted, and a tap then selects instead of
// downloading. The files go only after a second question.
constexpr const char *LOG_PAGE_LIST_END = R"(</ul>
<button id="pick">Delete logs</button>
<div id="bar2"><p id="ask" role="status"></p><div class="row"><button id="no"></button>
<button id="every">Select all</button><button id="yes" class="red"></button></div></div>
<script>
const list=document.querySelector('ul'),csv=e=>/\.csv$/i.test(e.dataset.n);
[...list.children].sort((a,b)=>csv(b)-csv(a)||
b.dataset.n.localeCompare(a.dataset.n,'en',{numeric:true})).forEach(e=>list.append(e));
if(!list.children.length){document.querySelector('.all').remove();
document.querySelector('p').textContent='There are no files on the card yet.'}
const $=id=>document.getElementById(id),page=document.body.classList,hint=document.querySelector('p'),
hintText=hint.textContent,logs=()=>[...list.querySelectorAll('li[data-d]')],
chosen=()=>logs().filter(e=>e.firstChild.classList.contains('on')),
count=n=>n+(n===1?' log':' logs');
let step='';
const show=(next,text)=>{step=next;const n=chosen().length,sure=step==='sure',work=step==='work';
page.toggle('picking',!!step);$('pick').hidden=!logs().length;$('every').hidden=sure||work;
$('no').hidden=$('yes').hidden=work;$('yes').disabled=!n;
$('every').textContent=n&&n===logs().length?'Select none':'Select all';
$('no').textContent=sure?'Keep':'Cancel';$('yes').textContent=sure?'Delete':'Delete '+(n||'');
$('ask').textContent=sure?'Delete '+count(n)+' from the card? This cannot be undone.':'';
hint.textContent=text||(step?'Tap the logs to delete.':hintText)};
const clear=()=>logs().forEach(e=>e.firstChild.classList.remove('on'));
list.addEventListener('click',e=>{const a=e.target.closest('a');if(!step||!a)return;
e.preventDefault();if(step==='pick'){a.classList.toggle('on');show('pick')}});
$('pick').onclick=()=>{clear();show('pick')};
$('every').onclick=()=>{const on=chosen().length<logs().length;
logs().forEach(e=>e.firstChild.classList.toggle('on',on));show('pick')};
$('no').onclick=()=>{if(step==='sure')show('pick');else{clear();show('')}};
$('yes').onclick=async()=>{if(step!=='sure')return show('sure');
const all=chosen();let gone=0,why='';show('work');
for(const e of all){$('ask').textContent='Deleting '+(gone+1)+' of '+all.length+'...';
try{const r=await fetch('/logs/'+e.dataset.n,{method:'DELETE'});
if(!r.ok)why=e.dataset.n+' was not deleted: '+await r.text()+'.'}
catch(x){why='The connection was lost. Reload this page to see what is left.'}
if(why)break;e.remove();gone++}
clear();show('',(gone?count(gone)+' deleted. ':'')+why);scrollTo(0,0)};
show('');
</script>
)";

// Follows the version that is running. The file is sent as it is, not as a form.
constexpr const char *LOG_PAGE_UPDATE = R"(</p>
<label>Update firmware<input type="file" id="fw"></label>
<progress id="bar" max="100" value="0" hidden></progress><p id="msg" role="status"></p>
<script>
const fw=document.querySelector('#fw'),bar=document.querySelector('#bar'),
msg=document.querySelector('#msg'),busy=on=>{fw.disabled=on;fw.parentNode.classList.toggle('busy',on);bar.hidden=!on};
fw.onchange=()=>{const f=fw.files[0];if(!f)return;
if(f.size>MAX_SIZE){msg.textContent='Not updated: this file is too big to be K-Logger firmware.';fw.value='';return}
const x=new XMLHttpRequest();busy(true);bar.value=0;msg.textContent='Sending '+f.name+'. Keep this page open.';
x.upload.onprogress=e=>{bar.value=100*e.loaded/e.total};
x.onload=()=>{busy(false);fw.value='';msg.textContent=x.status===200
?'Version '+x.responseText+' is on the logger. Tap INSTALL on its screen to start using it.'
:'Not updated: '+(x.responseText||'the logger gave no reason')+'.'};
x.onerror=()=>{busy(false);fw.value='';
msg.textContent='Not updated: the connection was lost. Check the logger, then try again.'};
x.open('POST','/update');x.send(f)};
</script></body></html>
)";

// The end of the page, with or without a list of files.
inline String logPageUpdate() {
  String html = "<h2>Firmware</h2><p>Installed version: ";
  html += runningFirmwareVersion();
  html += LOG_PAGE_UPDATE;
  html.replace("MAX_SIZE", String(esp_ota_get_running_partition()->size));
  return html;
}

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
    html += "<p>No SD card, or it cannot be read. Check the card, then reload this page.</p>";
    html += logPageUpdate();
    return httpd_resp_send(req, html.c_str(), html.length());
  }

  html += "<p>Tap a file to download it.</p>\n<a class=\"all\" href=\"";
  html += LOG_SERVER_ZIP_PATH;
  html += "\" download>Download all (ZIP)</a>\n<ul>\n";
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
                 "<li data-n=\"%s\"%s><a href=\"%s%s\" download>%s<span>%s</span></a></li>\n",
                 entry.name(), logServerHooks.mayDelete(entry.name()) ? " data-d" : "",
                 LOG_SERVER_FILE_PATH, entry.name(), entry.name(), size);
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
  html += LOG_PAGE_LIST_END;
  html += logPageUpdate();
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

// Starts a download. The length goes first, so the phone can show progress and can tell a download
// that was cut short from a complete one.
inline bool sendDownloadHeader(httpd_req_t *req, const char *name, const char *type, uint32_t size) {
  char header[256];
  int len = snprintf(header, sizeof(header),
                     "HTTP/1.1 200 OK\r\n"
                     "Content-Type: %s\r\n"
                     "Content-Length: %lu\r\n"
                     "Content-Disposition: attachment; filename=\"%s\"\r\n"
                     "Cache-Control: no-store\r\n\r\n",
                     type, (unsigned long)size, name);
  return sendAll(req, header, len);
}

// Reads the next block of a file. Returns 0 if the card cannot be read.
inline size_t readServed(File &f, uint8_t *block, size_t len) {
  CardMutexLock lock;
  return logServerHooks.cardReady() ? f.read(block, min(len, LOG_SERVER_BLOCK)) : 0;
}

inline bool sendFileContents(httpd_req_t *req, File &f, uint8_t *block, size_t left) {
  while (left > 0) {
    size_t n = readServed(f, block, left);
    if (n == 0 || !sendAll(req, (const char *)block, n)) {
      return false;
    }
    left -= n;
  }
  return true;
}

inline std::unique_ptr<uint8_t[]> allocateBlock() {
  return std::unique_ptr<uint8_t[]>(new (std::nothrow) uint8_t[LOG_SERVER_BLOCK]);
}

// Takes the file name out of the address. Returns false if it is not one that is listed.
inline bool requestedName(httpd_req_t *req, char (&name)[LOG_SERVER_NAME_MAX]) {
  const char *start = req->uri + strlen(LOG_SERVER_FILE_PATH);
  const size_t len = strcspn(start, "?");
  if (len >= sizeof(name)) {
    return false;
  }
  memcpy(name, start, len);
  name[len] = '\0';
  return isServedName(name);
}

inline esp_err_t handleLogFile(httpd_req_t *req) {
  char name[LOG_SERVER_NAME_MAX];
  if (!requestedName(req, name)) {
    return httpd_resp_send_404(req);
  }
  auto block = allocateBlock();
  if (!block) {
    return httpd_resp_send_500(req);
  }
  char path[LOG_SERVER_NAME_MAX + 1];
  snprintf(path, sizeof(path), "/%s", name);
  File f = openServed(path);
  if (!f || f.isDirectory()) {
    closeServed(f);
    return httpd_resp_send_404(req);
  }

  logServerHooks.onSend(name, SendState::Sending);
  size_t size = f.size();
  const char *type = strcasecmp(name + strlen(name) - 4, ".CSV") == 0 ? "text/csv" : "text/plain";
  bool ok = sendDownloadHeader(req, name, type, size) && sendFileContents(req, f, block.get(), size);
  closeServed(f);
  logServerHooks.onSend(name, ok ? SendState::Sent : SendState::Failed);
  return ok ? ESP_OK : ESP_FAIL; // a failure closes the connection
}

// Deletes a file from the card. Returns null, or why it was not deleted.
inline const char *deleteServed(const char *name) {
  char path[LOG_SERVER_NAME_MAX + 1];
  snprintf(path, sizeof(path), "/%s", name);
  CardMutexLock lock;
  if (!logServerHooks.cardReady()) {
    return "the card cannot be used now";
  }
  if (!SD.exists(path)) {
    return "it is not on the card";
  }
  return SD.remove(path) ? nullptr : "the card did not allow it";
}

inline esp_err_t handleLogDelete(httpd_req_t *req) {
  char name[LOG_SERVER_NAME_MAX];
  const char *error = "only logs can be deleted";
  if (!requestedName(req, name) || !logServerHooks.mayDelete(name)) {
    httpd_resp_set_status(req, "403 Forbidden");
  } else {
    error = deleteServed(name);
    Serial.printf("Wi-Fi: %s %s\n", name, error ? "NOT deleted" : "deleted");
    if (error) {
      httpd_resp_set_status(req, "409 Conflict");
    }
  }
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_sendstr(req, error ? error : "deleted");
}

struct ZipEntry {
  char name[LOG_SERVER_NAME_MAX];
  uint32_t size;
  uint32_t crc;
  uint32_t offset; // of its header in the ZIP
};

// The files to put in the ZIP. Grows in small steps and reports a lack of memory.
struct ZipList {
  ZipEntry *entries = nullptr;
  uint16_t count = 0;

  ~ZipList() { free(entries); }

  bool add(const char *name, uint32_t size) {
    constexpr uint16_t STEP = 32;
    if (count % STEP == 0) {
      if (count > UINT16_MAX - STEP) {
        return false;
      }
      void *grown = realloc(entries, (count + STEP) * sizeof(ZipEntry));
      if (!grown) {
        return false;
      }
      entries = (ZipEntry *)grown;
    }
    ZipEntry &e = entries[count++];
    strlcpy(e.name, name, sizeof(e.name));
    e.size = size;
    e.crc = 0;
    e.offset = 0;
    return true;
  }
};

// Sends one file with its ZIP header. The header needs the checksum, so the file is read twice.
inline bool sendZipEntry(httpd_req_t *req, ZipEntry &e, uint8_t *block) {
  char path[LOG_SERVER_NAME_MAX + 1];
  snprintf(path, sizeof(path), "/%s", e.name);
  File f = openServed(path);
  bool ok = f && f.size() == e.size;
  for (uint32_t left = e.size; ok && left > 0;) {
    size_t n = readServed(f, block, left);
    e.crc = zipCrc(e.crc, block, n);
    left -= n;
    ok = n > 0;
  }
  if (ok) {
    CardMutexLock lock;
    ok = f.seek(0);
  }
  if (ok) {
    uint8_t header[ZIP_LOCAL_HEADER_SIZE];
    zipLocalHeader(header, strlen(e.name), e.size, e.crc);
    ok = sendAll(req, (const char *)header, sizeof(header)) &&
         sendAll(req, e.name, strlen(e.name)) && sendFileContents(req, f, block, e.size);
  }
  closeServed(f);
  return ok;
}

// Sends every listed file in one ZIP. The files are not compressed.
inline esp_err_t handleLogZip(httpd_req_t *req) {
  auto block = allocateBlock();
  File root = openServed("/");
  if (!block || !root) {
    closeServed(root);
    return httpd_resp_send_500(req);
  }
  ZipList list;
  bool listed = true;
  uint64_t offset = 0;
  uint32_t directorySize = 0;
  for (bool more = true; more && listed;) {
    CardMutexLock lock;
    File entry = logServerHooks.cardReady() ? root.openNextFile() : File();
    more = entry;
    if (more && !entry.isDirectory() && isServedName(entry.name())) {
      listed = list.add(entry.name(), entry.size());
      if (listed) {
        size_t nameLen = strlen(entry.name());
        list.entries[list.count - 1].offset = offset;
        offset += ZIP_LOCAL_HEADER_SIZE + nameLen + entry.size();
        directorySize += ZIP_DIRECTORY_ENTRY_SIZE + nameLen;
      }
    }
  }
  closeServed(root);
  const uint64_t total = offset + directorySize + ZIP_END_SIZE;
  if (!listed || total > UINT32_MAX) {
    return httpd_resp_send_500(req);
  }

  logServerHooks.onSend(LOG_SERVER_ZIP_NAME, SendState::Sending);
  bool ok = sendDownloadHeader(req, LOG_SERVER_ZIP_NAME, "application/zip", total);
  for (uint16_t i = 0; ok && i < list.count; i++) {
    ok = sendZipEntry(req, list.entries[i], block.get());
  }
  for (uint16_t i = 0; ok && i < list.count; i++) {
    const ZipEntry &e = list.entries[i];
    uint8_t header[ZIP_DIRECTORY_ENTRY_SIZE];
    zipDirectoryEntry(header, strlen(e.name), e.size, e.crc, e.offset);
    ok = sendAll(req, (const char *)header, sizeof(header)) && sendAll(req, e.name, strlen(e.name));
  }
  if (ok) {
    uint8_t end[ZIP_END_SIZE];
    zipEnd(end, list.count, directorySize, offset);
    ok = sendAll(req, (const char *)end, sizeof(end));
  }
  logServerHooks.onSend(LOG_SERVER_ZIP_NAME, ok ? SendState::Sent : SendState::Failed);
  return ok ? ESP_OK : ESP_FAIL;
}

inline bool startLogServer(const LogServerHooks &hooks, const FirmwareUpdateHooks &updateHooks) {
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
  httpd_uri_t remove = {};
  remove.uri = "/logs/*";
  remove.method = HTTP_DELETE;
  remove.handler = handleLogDelete;
  httpd_uri_t zip = {};
  zip.uri = LOG_SERVER_ZIP_PATH;
  zip.method = HTTP_GET;
  zip.handler = handleLogZip;
  return registerFirmwareUpdate(logServer, updateHooks) == ESP_OK &&
         httpd_register_uri_handler(logServer, &list) == ESP_OK &&
         httpd_register_uri_handler(logServer, &zip) == ESP_OK &&
         httpd_register_uri_handler(logServer, &file) == ESP_OK &&
         httpd_register_uri_handler(logServer, &remove) == ESP_OK;
}

// Waits for a running download or upload to notice that cardReady() or allowed() is false.
inline void stopLogServer() {
  if (logServer) {
    httpd_stop(logServer);
    logServer = nullptr;
  }
}
