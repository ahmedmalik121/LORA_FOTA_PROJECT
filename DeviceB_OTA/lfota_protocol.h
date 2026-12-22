// =====================================================================================
// lfota_protocol.h  -  LoRa FOTA protocol v1 (Part 1, unencrypted)
//
// Byte-level definitions from "LoRa FOTA protocol specification v1" (draft, 2026-12-21,
// rev 1.1: package number in B_STATUS bits 2..7),
// based on client spec V1.19 Section 3, 4.1, 5, 6 and Appendix B.
//
// IMPORTANT: Device A and Device B must use IDENTICAL copies of this file.
// =====================================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

// -------------------------------------------------------------------------------------
// 1. HEADER (spec section 3): every packet starts with 2 bytes
//    byte 0 : version/device = protocol version (high nibble) + Device A number (low nibble)
//    byte 1 : message type   (bit 7 = 0: A -> B, bit 7 = 1: B -> A)
// -------------------------------------------------------------------------------------
const uint8_t  PROTOCOL_VERSION        = 1;     // Part 1, unencrypted
const uint8_t  DEVICE_A_NUMBER         = 1;     // the one paired Device A
const uint8_t  VERSION_DEVICE_BYTE     = (uint8_t)((PROTOCOL_VERSION << 4) | DEVICE_A_NUMBER);  // 0x11

const size_t   POS_VERSION_DEVICE      = 0;
const size_t   POS_TYPE                = 1;

// Message types
const uint8_t  TYPE_APP_REQ            = 0x01;  // A -> B: application data only
const uint8_t  TYPE_FOTA_REQ_64        = 0x02;  // A -> B: read 64 bytes at a block index
const uint8_t  TYPE_FOTA_REQ_128       = 0x03;  // A -> B: read 128 bytes at an even block index
const uint8_t  TYPE_APP_RSP            = 0x81;  // B -> A: answer to APP_REQ
const uint8_t  TYPE_FOTA_RSP_64        = 0x82;  // B -> A: 64 file bytes
const uint8_t  TYPE_FOTA_RSP_128       = 0x83;  // B -> A: 128 file bytes
const uint8_t  TYPE_FOTA_REJECT        = 0x84;  // B -> A: read refused, reason code follows
const uint8_t  TYPE_RESPONSE_BIT       = 0x80;  // response type = request type | 0x80
// 0x10 / 0x90 are reserved for SESSION_INIT / SESSION_CHALLENGE (Part 2)

// -------------------------------------------------------------------------------------
// 2. PACKET LAYOUTS (spec section 4). No length field: application length =
//    PHY length - fixed part, and must be 0..16.
// -------------------------------------------------------------------------------------
const size_t   APP_PAYLOAD_MAX_BYTES   = 16;

const size_t   APP_FIXED_BYTES         = 2;     // APP_REQ / APP_RSP: ver/dev, type
const size_t   FOTA_REQ_FIXED_BYTES    = 4;     // ver/dev, type, block index (u16 LE)
const size_t   POS_BLOCK_INDEX         = 2;     // in FOTA_REQ_64 / FOTA_REQ_128
const size_t   POS_FILE_DATA           = 2;     // in FOTA_RSP_64 / FOTA_RSP_128
const size_t   REJECT_FIXED_BYTES      = 3;     // ver/dev, type, reason
const size_t   POS_REJECT_REASON       = 2;

const size_t   BLOCK_BYTES             = 64;    // one addressing block
const size_t   UNIT_BYTES              = 128;   // one firmware unit (two blocks)
const size_t   FOTA_RSP_64_FIXED_BYTES  = POS_FILE_DATA + BLOCK_BYTES;   // 66
const size_t   FOTA_RSP_128_FIXED_BYTES = POS_FILE_DATA + UNIT_BYTES;    // 130

const size_t   REQUEST_MAX_BYTES       = FOTA_REQ_FIXED_BYTES + APP_PAYLOAD_MAX_BYTES;      // 20
const size_t   RESPONSE_MAX_BYTES      = FOTA_RSP_128_FIXED_BYTES + APP_PAYLOAD_MAX_BYTES;  // 146

// -------------------------------------------------------------------------------------
// 3. STATUS BYTE = first application payload byte (spec section 5)
// -------------------------------------------------------------------------------------
// Device A -> B (A_STATUS)
const uint8_t  A_STATUS_FOTA_IN_PROGRESS = 0x01;  // bit 0: update active or paused
const uint8_t  A_STATUS_FOTA_FAILED      = 0x02;  // bit 1: last update attempt failed
// Device B -> A (B_STATUS)
const uint8_t  B_STATUS_NEW_FW_AVAILABLE = 0x01;  // bit 0: New Firmware Available flag
const uint8_t  B_STATUS_PACKAGE_READY    = 0x02;  // bit 1: complete package stored, readable
const uint8_t  B_STATUS_PACKAGE_SEQ_SHIFT = 2;    // bits 2..7: package number (0..63), +1 for
const uint8_t  B_STATUS_PACKAGE_SEQ_MASK  = 0xFC; // every complete package stored (wraps)
const size_t   STATUS_BYTES              = 1;     // the status byte itself
const size_t   APP_DATA_MAX_BYTES        = APP_PAYLOAD_MAX_BYTES - STATUS_BYTES;  // 15 free bytes

// -------------------------------------------------------------------------------------
// 4. PACKAGE ADDRESSING (spec section 6, V1.19 Appendix B.1)
// -------------------------------------------------------------------------------------
const uint32_t PACKAGE_BYTES           = 205056;  // exactly, two regions
const uint32_t REGION_BYTES            = 102528;  // manifest 128 + firmware allocation 102,400
const uint16_t PACKAGE_BLOCKS          = (uint16_t)(PACKAGE_BYTES / BLOCK_BYTES);  // 3,204
const uint16_t REGION_BLOCKS           = (uint16_t)(REGION_BYTES / BLOCK_BYTES);   // 1,602
const uint16_t SLOT_A_MANIFEST_BLOCK   = 0;       // manifest blocks 0, 1
const uint16_t SLOT_A_FIRST_FW_BLOCK   = 2;
const uint16_t SLOT_B_MANIFEST_BLOCK   = 1602;    // manifest blocks 1602, 1603
const uint16_t SLOT_B_FIRST_FW_BLOCK   = 1604;
const uint16_t MAX_FW_BLOCKS_PER_SLOT  = 1600;    // 100 KiB = 100% for progress (WEB-008)

// Reject reason codes (byte 2 of FOTA_REJECT)
const uint8_t  REJECT_NO_PACKAGE       = 0x01;   // no complete package available
const uint8_t  REJECT_OUT_OF_FILE      = 0x02;   // read goes past the end of the file
const uint8_t  REJECT_ODD_INDEX        = 0x03;   // 128-byte read at an odd block index
const uint8_t  REJECT_CROSSES_REGION   = 0x04;   // 128-byte read crosses slot A / slot B

// True for the four manifest blocks (0, 1, 1602, 1603)
inline bool isManifestBlock(uint16_t blockIndex)
{
  return blockIndex == SLOT_A_MANIFEST_BLOCK || blockIndex == SLOT_A_MANIFEST_BLOCK + 1
      || blockIndex == SLOT_B_MANIFEST_BLOCK || blockIndex == SLOT_B_MANIFEST_BLOCK + 1;
}

// -------------------------------------------------------------------------------------
// 5. TIMING (spec section 7)
// -------------------------------------------------------------------------------------
const uint32_t A_RX_WINDOW_APP_MS      = 40;     // from end of A's request
const uint32_t A_RX_WINDOW_FOTA_MS     = 100;    // from end of A's request
const uint32_t B_REPLY_DELAY_MIN_MS    = 3;      // B starts sending no earlier ...
const uint32_t B_REPLY_DELAY_MAX_MS    = 15;     // ... and no later than this

// -------------------------------------------------------------------------------------
// 6. LITTLE-ENDIAN HELPERS
// -------------------------------------------------------------------------------------
inline uint16_t readUint16(const uint8_t bytes[], size_t position)
{
  return (uint16_t)(bytes[position] | (bytes[position + 1] << 8));
}

inline void writeUint16(uint8_t bytes[], size_t position, uint16_t value)
{
  bytes[position]     = (uint8_t)(value & 0xFF);
  bytes[position + 1] = (uint8_t)(value >> 8);
}
