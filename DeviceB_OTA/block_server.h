// =====================================================================================
// block_server.h  -  Device B protocol logic (no radio, no Serial, no Arduino)
//
// handleRequest() looks at one received packet and builds the response, following
// "LoRa FOTA protocol specification v1" sections 3 to 6 and 8:
//   APP_REQ        -> APP_RSP
//   FOTA_REQ_64    -> FOTA_RSP_64  (64 bytes at file offset 64 x block index) or FOTA_REJECT
//   FOTA_REQ_128   -> FOTA_RSP_128 (128 bytes, even index)                     or FOTA_REJECT
//   anything else  -> no response
// Device B treats the package as opaque bytes: it never parses a manifest.
//
// FotaMonitor turns Device A's two status bits and the requested block index into the
// state and estimated progress that the web UI will show later (WEB-008, WEB-009).
// =====================================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "lfota_protocol.h"

// What happened with one received packet (for the log)
struct RequestInfo
{
  bool        shouldReply;          // false = packet ignored, send nothing
  const char *ignoreReason;         // why it was ignored (when shouldReply is false)
  uint8_t     requestType;          // byte 1 of the request
  uint16_t    blockIndex;           // FOTA requests only
  size_t      requestAppLength;     // application payload bytes in the request (0..16)
  bool        hasAStatus;           // true if the request carried the A_STATUS byte
  uint8_t     aStatus;              // A_STATUS (valid when hasAStatus)
  uint8_t     responseType;         // APP_RSP, FOTA_RSP_64, FOTA_RSP_128 or FOTA_REJECT
  uint8_t     rejectReason;         // REJECT_... (when responseType is FOTA_REJECT)
  uint8_t     bStatus;              // B_STATUS sent in the response
  bool        clearedNewFwFlag;     // true if this request cleared New Firmware Available
};

// Build the response to one received packet.
//   request, requestLength : the received bytes
//   bAppData, bAppDataLength : Device B's free application bytes to send (0..15)
//   response : array of RESPONSE_MAX_BYTES bytes, filled in
//   info : filled with what happened
// Returns the number of response bytes to send (0 = send nothing).
size_t handleRequest(const uint8_t request[], size_t requestLength,
                     const uint8_t bAppData[], size_t bAppDataLength,
                     uint8_t response[], RequestInfo &info);

// -------------------------------------------------------------------------------------
// Device A FOTA state as Device B sees it (WEB-009)
// -------------------------------------------------------------------------------------
enum FotaViewState : uint8_t
{
  FOTA_VIEW_IDLE,       // both bits 0, no update seen yet
  FOTA_VIEW_ACTIVE,     // in progress = 1, failed = 0 (downloading or paused)
  FOTA_VIEW_FAILED,     // failed = 1 (both 1 is reserved and also shown as failed)
  FOTA_VIEW_SUCCESS     // both 0 after a firmware request and an in-progress state
};

struct FotaMonitor
{
  FotaViewState state;
  bool     seenFirmwareRequest;    // a firmware (non-manifest) block was requested
  bool     seenInProgress;         // A reported in progress at least once
  bool     haveBlock;              // lastFirmwareBlock is valid
  uint16_t lastFirmwareBlock;      // last requested firmware block index
  char     lastSlot;               // 'A' or 'B' (region of lastFirmwareBlock)
  uint8_t  progressPercent;        // estimate against 100 KiB, kept while paused
};

// Start a new update attempt (called when a new package becomes available)
void fotaMonitorReset(FotaMonitor &monitor);

// Update the monitor with one handled request
void fotaMonitorUpdate(FotaMonitor &monitor, const RequestInfo &info);

// "IDLE", "ACTIVE", "FAILED", "SUCCESS"
const char *fotaViewStateText(FotaViewState state);
