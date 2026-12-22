#pragma once

#include <stddef.h>
#include <stdint.h>

// The records of a ZIP file whose files are stored uncompressed. All numbers are little-endian.
// Each file is a local header, its name and its contents. After the last file comes a directory
// with one entry (and name) per file, then the end record.

constexpr size_t ZIP_LOCAL_HEADER_SIZE = 30;
constexpr size_t ZIP_DIRECTORY_ENTRY_SIZE = 46;
constexpr size_t ZIP_END_SIZE = 22;
constexpr uint16_t ZIP_VERSION = 10;      // 1.0, enough for stored files
constexpr uint16_t ZIP_NO_DATE = 0x0021;  // 1980-01-01, the earliest; the board has no clock

inline uint8_t *zipPut16(uint8_t *p, uint16_t v) {
  *p++ = v;
  *p++ = v >> 8;
  return p;
}

inline uint8_t *zipPut32(uint8_t *p, uint32_t v) { return zipPut16(zipPut16(p, v), v >> 16); }

// CRC-32 of a file read in blocks: start with 0 and pass in the previous result.
inline uint32_t zipCrc(uint32_t crc, const uint8_t *data, size_t len) {
  static const uint32_t TABLE[16] = {
      0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4,
      0x4DB26158, 0x5005713C, 0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C,
      0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C,
  };
  crc = ~crc;
  while (len--) {
    crc ^= *data++;
    crc = (crc >> 4) ^ TABLE[crc & 0xF];
    crc = (crc >> 4) ^ TABLE[crc & 0xF];
  }
  return ~crc;
}

// The part that the local header and the directory entry share: 26 bytes.
inline uint8_t *zipPutFileInfo(uint8_t *p, size_t nameLen, uint32_t size, uint32_t crc) {
  p = zipPut16(p, ZIP_VERSION);
  p = zipPut16(p, 0); // flags
  p = zipPut16(p, 0); // stored
  p = zipPut16(p, 0); // time
  p = zipPut16(p, ZIP_NO_DATE);
  p = zipPut32(p, crc);
  p = zipPut32(p, size); // compressed
  p = zipPut32(p, size); // uncompressed
  p = zipPut16(p, nameLen);
  return zipPut16(p, 0); // extra field length
}

inline void zipLocalHeader(uint8_t *out, size_t nameLen, uint32_t size, uint32_t crc) {
  zipPutFileInfo(zipPut32(out, 0x04034B50), nameLen, size, crc);
}

inline void zipDirectoryEntry(uint8_t *out, size_t nameLen, uint32_t size, uint32_t crc,
                              uint32_t offset) {
  uint8_t *p = zipPut32(out, 0x02014B50);
  p = zipPut16(p, ZIP_VERSION); // made by
  p = zipPutFileInfo(p, nameLen, size, crc);
  p = zipPut16(p, 0); // comment length
  p = zipPut16(p, 0); // disk number
  p = zipPut16(p, 0); // internal attributes
  p = zipPut32(p, 0); // external attributes
  zipPut32(p, offset);
}

inline void zipEnd(uint8_t *out, uint16_t count, uint32_t directorySize, uint32_t directoryOffset) {
  uint8_t *p = zipPut32(out, 0x06054B50);
  p = zipPut16(p, 0); // this disk
  p = zipPut16(p, 0); // disk with the directory
  p = zipPut16(p, count);
  p = zipPut16(p, count);
  p = zipPut32(p, directorySize);
  p = zipPut32(p, directoryOffset);
  zipPut16(p, 0); // comment length
}
