#pragma once

#include <Arduino.h>
#include <atomic>
#include <esp_app_desc.h>
#include <esp_app_format.h>
#include <esp_http_server.h>
#include <esp_ota_ops.h>
#include <memory>

#include "firmware_name.h"

// Firmware updates over Wi-Fi. The flash has two firmware slots. An upload goes into the one that is
// not running, so the running firmware stays intact. The new one only starts after
// installFirmware(), which the user confirms on the screen. Until it has proven itself with
// keepFirmware(), any restart brings the old one back.

constexpr size_t FIRMWARE_BLOCK = 4096;
constexpr size_t FIRMWARE_VERSION_MAX = sizeof(esp_app_desc_t::version);
constexpr uint8_t FIRMWARE_RECEIVE_RETRIES = 3; // of 5 s each, before a silent phone is given up
constexpr const char *FIRMWARE_UPDATE_PATH = "/update";

struct FirmwareUpdateHooks {
  // Claims the update. False if one is waiting for an answer on the screen, or being installed.
  bool (*begin)();
  bool (*allowed)(); // false stops an upload
  void (*onProgress)(uint8_t percent);
  void (*onReady)(const char *version);
  void (*onFailed)(const char *reason); // a constant, short enough for one line on the screen
};

FirmwareUpdateHooks firmwareUpdateHooks;

inline const char *runningFirmwareVersion() { return esp_app_get_description()->version; }

// The start of a firmware file, up to and including its description.
constexpr size_t FIRMWARE_DESC_OFFSET =
    sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t);
constexpr size_t FIRMWARE_HEAD_SIZE = FIRMWARE_DESC_OFFSET + sizeof(esp_app_desc_t);

// Checks that a file is firmware for this logger, from its first FIRMWARE_HEAD_SIZE bytes. The rest
// is checked by esp_ota_end(). Fills in the version if so.
inline bool isLoggerFirmware(const uint8_t *head, char (&version)[FIRMWARE_VERSION_MAX]) {
  esp_image_header_t image;
  esp_app_desc_t desc;
  memcpy(&image, head, sizeof(image));
  memcpy(&desc, head + FIRMWARE_DESC_OFFSET, sizeof(desc));
  if (image.magic != ESP_IMAGE_HEADER_MAGIC || image.chip_id != ESP_CHIP_ID_ESP32 ||
      desc.magic_word != ESP_APP_DESC_MAGIC_WORD ||
      strncmp(desc.project_name, FIRMWARE_NAME, sizeof(desc.project_name)) != 0) {
    return false;
  }
  strlcpy(version, desc.version, sizeof(version));
  // Shown on the screen and the page.
  for (char *c = version; *c; c++) {
    if (!isalnum((unsigned char)*c) && !strchr("-._", *c)) {
      *c = '?';
    }
  }
  return true;
}

// Reads exactly len bytes of the upload.
inline bool receiveBlock(httpd_req_t *req, uint8_t *block, size_t len) {
  uint8_t retries = 0;
  while (len > 0) {
    if (!firmwareUpdateHooks.allowed()) {
      return false;
    }
    int n = httpd_req_recv(req, (char *)block, len);
    if (n == HTTPD_SOCK_ERR_TIMEOUT && ++retries < FIRMWARE_RECEIVE_RETRIES) {
      continue;
    }
    if (n <= 0) {
      return false;
    }
    retries = 0;
    block += n;
    len -= n;
  }
  return true;
}

// Writes an upload to the unused slot and checks it. Returns null, or why it failed.
inline const char *receiveFirmware(httpd_req_t *req, char (&version)[FIRMWARE_VERSION_MAX]) {
  const esp_partition_t *slot = esp_ota_get_next_update_partition(nullptr);
  const size_t size = req->content_len;
  auto block = std::unique_ptr<uint8_t[]>(new (std::nothrow) uint8_t[FIRMWARE_BLOCK]);
  if (!slot || !block) {
    return "Not enough memory";
  }
  if (size < FIRMWARE_HEAD_SIZE) {
    return "Not K-Logger firmware";
  }

  esp_ota_handle_t ota = 0;
  uint8_t shownPercent = 0;
  for (size_t done = 0; done < size;) {
    const size_t n = min(size - done, FIRMWARE_BLOCK);
    if (!receiveBlock(req, block.get(), n)) {
      esp_ota_abort(ota);
      return "Upload was interrupted";
    }
    if (done == 0) {
      // Before anything is erased.
      if (!isLoggerFirmware(block.get(), version)) {
        return "Not K-Logger firmware";
      }
      if (size > slot->size) {
        return "File is too big";
      }
      if (esp_ota_begin(slot, OTA_WITH_SEQUENTIAL_WRITES, &ota) != ESP_OK) {
        return "Flash could not be written";
      }
    }
    if (esp_ota_write(ota, block.get(), n) != ESP_OK) {
      esp_ota_abort(ota);
      return "Flash could not be written";
    }
    done += n;
    const uint8_t percent = (uint64_t)done * 100 / size;
    if (percent != shownPercent) {
      shownPercent = percent;
      firmwareUpdateHooks.onProgress(percent);
    }
  }
  // Reads the slot back and checks it against the checksum in the file.
  return esp_ota_end(ota) == ESP_OK ? nullptr : "File is damaged";
}

inline esp_err_t handleFirmwareUpload(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/plain");
  if (!firmwareUpdateHooks.begin()) {
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, "Answer the question on the logger's screen first");
  }
  char version[FIRMWARE_VERSION_MAX] = "";
  const char *error = receiveFirmware(req, version);
  if (error) {
    Serial.printf("Update: %s\n", error);
    firmwareUpdateHooks.onFailed(error);
    httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, error);
  }
  Serial.printf("Update: %s received\n", version);
  firmwareUpdateHooks.onReady(version);
  return httpd_resp_sendstr(req, version);
}

inline esp_err_t registerFirmwareUpdate(httpd_handle_t server, const FirmwareUpdateHooks &hooks) {
  firmwareUpdateHooks = hooks;
  httpd_uri_t update = {};
  update.uri = FIRMWARE_UPDATE_PATH;
  update.method = HTTP_POST;
  update.handler = handleFirmwareUpload;
  return httpd_register_uri_handler(server, &update);
}

// Makes the uploaded firmware the one that starts next. Checks it once more.
inline bool installFirmware() {
  const esp_partition_t *slot = esp_ota_get_next_update_partition(nullptr);
  return slot && esp_ota_set_boot_partition(slot) == ESP_OK;
}

// Whether this is the first start of new firmware, which has not proven itself yet.
inline bool isFirmwareOnTrial() {
  esp_ota_img_states_t state;
  return esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
         state == ESP_OTA_IMG_PENDING_VERIFY;
}

inline void keepFirmware() { esp_ota_mark_app_valid_cancel_rollback(); }

// Restarts into the old firmware. Only returns if there is none.
inline void revertFirmware() { esp_ota_mark_app_invalid_rollback_and_reboot(); }
