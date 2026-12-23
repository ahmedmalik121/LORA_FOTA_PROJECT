// =====================================================================================
// block_server.cpp  -  see block_server.h
// =====================================================================================
#include "block_server.h"
#include "package_store.h"

// Package number of the last manifest read served (B-FW-011: the flag is cleared only
// by a firmware read that FOLLOWS a manifest read of the current package)
static bool    manifestReadSeen = false;
static uint8_t manifestReadSeq  = 0;

// Make the B_STATUS byte from the package store flags.
//   bit 0      New Firmware Available
//   bit 1      Package Ready
//   bits 2..7  package number (0..63)
//   No package: the whole byte is 0.
static uint8_t currentBStatus()
{
  uint8_t status = 0;
  if (packageIsReady())
  {
    status |= B_STATUS_PACKAGE_READY;
    if (newFirmwareFlag()) status |= B_STATUS_NEW_FW_AVAILABLE;
    status |= (uint8_t)((packageSequence() << B_STATUS_PACKAGE_SEQ_SHIFT) & B_STATUS_PACKAGE_SEQ_MASK);
  }
  return status;
}

// Append B's application payload at response[position]: B_STATUS + 0..15 app bytes.
// Every answer ends with it, also firmware answers and rejects.
// Returns the new response length.
static size_t appendAppPayload(uint8_t response[], size_t position, uint8_t bStatus,
                               const uint8_t bAppData[], size_t bAppDataLength)
{
  if (bAppDataLength > APP_DATA_MAX_BYTES) bAppDataLength = APP_DATA_MAX_BYTES;
  response[position++] = bStatus;
  for (size_t i = 0; i < bAppDataLength; i++) response[position++] = bAppData[i];
  return position;
}

// May this block be read? Returns 0 if yes, otherwise the reject reason.
// Rules of the protocol spec section 6, in this order:
//   1. no complete package stored                       -> NO_PACKAGE
//   2. read goes past the end of the file (3204 blocks) -> OUT_OF_FILE
//   3. 128-byte read at an odd block                    -> ODD_INDEX
//   4. read crosses from the slot A to the slot B part  -> CROSSES_REGION
static uint8_t checkRead(uint8_t requestType, uint16_t blockIndex)
{
  bool isRead128 = (requestType == TYPE_FOTA_REQ_128);
  uint32_t lastBlock = (uint32_t)blockIndex + (isRead128 ? 1u : 0u);

  if (!packageIsReady())                                     return REJECT_NO_PACKAGE;
  if (lastBlock >= PACKAGE_BLOCKS)                           return REJECT_OUT_OF_FILE;
  if (isRead128 && (blockIndex % 2u) != 0u)                  return REJECT_ODD_INDEX;
  if ((blockIndex / REGION_BLOCKS) != (lastBlock / REGION_BLOCKS)) return REJECT_CROSSES_REGION;
  return 0;
}

// Build the answer to one received packet. Returns its length (0 = send nothing).
//
//   1. Header: at least 2 bytes, first byte 0x11, known type, 0..16 app bytes.
//      Anything else is ignored without an answer (info.ignoreReason says why).
//   2. Read A_STATUS (first app byte) for the monitor.
//   3. APP_REQ: answer APP_RSP with our app payload.
//   4. FOTA read: checkRead(). Not allowed -> FOTA_REJECT with the reason.
//   5. Allowed: copy 64 or 128 bytes from file offset block x 64 into the answer.
//
// New Firmware flag (B-FW-011): it stays set while the manifest is read. The first FIRMWARE
// read after a manifest read of the CURRENT package clears it, and this same answer already
// carries the cleared flag.
//
// Device B never looks inside the file. It only knows the fixed block numbers.
size_t handleRequest(const uint8_t request[], size_t requestLength,
                     const uint8_t bAppData[], size_t bAppDataLength,
                     uint8_t response[], RequestInfo &info)
{
  info = RequestInfo();
  info.shouldReply = false;
  info.ignoreReason = "";

  // ---- header ----
  if (requestLength < APP_FIXED_BYTES)
  {
    info.ignoreReason = "too short (under 2 bytes)";
    return 0;
  }
  info.requestType = request[POS_TYPE];
  if (request[POS_VERSION_DEVICE] != VERSION_DEVICE_BYTE)
  {
    info.ignoreReason = "unknown version/device byte (expected 0x11)";
    return 0;
  }

  // ---- fixed part length by type ----
  size_t fixedBytes = 0;
  if (info.requestType == TYPE_APP_REQ)              fixedBytes = APP_FIXED_BYTES;
  else if (info.requestType == TYPE_FOTA_REQ_64 ||
           info.requestType == TYPE_FOTA_REQ_128)    fixedBytes = FOTA_REQ_FIXED_BYTES;
  else
  {
    info.ignoreReason = "unknown message type";
    return 0;
  }
  if (requestLength < fixedBytes || requestLength - fixedBytes > APP_PAYLOAD_MAX_BYTES)
  {
    info.ignoreReason = "malformed length (application part not 0..16 bytes)";
    return 0;
  }

  // ---- Device A application payload: first byte is A_STATUS ----
  info.requestAppLength = requestLength - fixedBytes;
  if (info.requestAppLength >= STATUS_BYTES)
  {
    info.hasAStatus = true;
    info.aStatus = request[fixedBytes];
  }
  info.shouldReply = true;
  response[POS_VERSION_DEVICE] = request[POS_VERSION_DEVICE];   // copied (spec section 3)

  // ---- APP_REQ -> APP_RSP ----
  if (info.requestType == TYPE_APP_REQ)
  {
    info.responseType = TYPE_APP_RSP;
    info.bStatus = currentBStatus();
    response[POS_TYPE] = TYPE_APP_RSP;
    return appendAppPayload(response, APP_FIXED_BYTES, info.bStatus, bAppData, bAppDataLength);
  }

  // ---- FOTA read ----
  info.blockIndex = readUint16(request, POS_BLOCK_INDEX);
  info.rejectReason = checkRead(info.requestType, info.blockIndex);
  if (info.rejectReason != 0)
  {
    info.responseType = TYPE_FOTA_REJECT;
    info.bStatus = currentBStatus();
    response[POS_TYPE] = TYPE_FOTA_REJECT;
    response[POS_REJECT_REASON] = info.rejectReason;
    return appendAppPayload(response, REJECT_FIXED_BYTES, info.bStatus, bAppData, bAppDataLength);
  }

  // B-FW-011: New Firmware Available stays set through manifest reads and is cleared by
  // the first firmware read after a manifest read of the CURRENT package. The response to
  // that read already carries the cleared flag.
  if (isManifestBlock(info.blockIndex))
  {
    manifestReadSeen = true;
    manifestReadSeq = packageSequence();
  }
  else if (newFirmwareFlag() && manifestReadSeen && manifestReadSeq == packageSequence())
  {
    clearNewFirmwareFlag();
    info.clearedNewFwFlag = true;
  }

  size_t dataBytes = (info.requestType == TYPE_FOTA_REQ_128) ? UNIT_BYTES : BLOCK_BYTES;
  info.responseType = (uint8_t)(info.requestType | TYPE_RESPONSE_BIT);
  info.bStatus = currentBStatus();
  response[POS_TYPE] = info.responseType;
  packageCopy((uint32_t)info.blockIndex * BLOCK_BYTES, &response[POS_FILE_DATA], dataBytes);
  return appendAppPayload(response, POS_FILE_DATA + dataBytes, info.bStatus,
                          bAppData, bAppDataLength);
}

// -------------------------------------------------------------------------------------
// FotaMonitor
// -------------------------------------------------------------------------------------
void fotaMonitorReset(FotaMonitor &monitor)
{
  monitor = FotaMonitor();
  monitor.state = FOTA_VIEW_IDLE;
  monitor.lastSlot = '-';
}

// Follow Device A's update from its requests and status bits (WEB-008, WEB-009).
//
//   Progress = requested firmware block / 1600 blocks. Kept while the update is paused.
//
//   A_STATUS                                                  state
//   failed = 1                                                FAILED
//   in progress = 1                                           ACTIVE
//   both 0, after a firmware read and "in progress" was seen  SUCCESS
//   both 0, otherwise                                         IDLE (SUCCESS stays SUCCESS)
//
// Note for M2: SUCCESS means "installed and activated", which only comes with M3. If the
// checkpoints of Device A are erased by hand, its status also goes from 1 to 0, and SUCCESS
// is shown although nothing was installed.
void fotaMonitorUpdate(FotaMonitor &monitor, const RequestInfo &info)
{
  if (!info.shouldReply) return;

  // Progress estimate from the requested firmware block (WEB-008)
  bool isFotaRead = (info.requestType == TYPE_FOTA_REQ_64 || info.requestType == TYPE_FOTA_REQ_128);
  if (isFotaRead && info.responseType != TYPE_FOTA_REJECT && !isManifestBlock(info.blockIndex))
  {
    bool inSlotB = info.blockIndex >= SLOT_B_FIRST_FW_BLOCK;
    uint16_t firstBlock = inSlotB ? SLOT_B_FIRST_FW_BLOCK : SLOT_A_FIRST_FW_BLOCK;
    uint32_t done = (uint32_t)(info.blockIndex - firstBlock) + 1u;
    if (info.requestType == TYPE_FOTA_REQ_128) done += 1u;      // a 128-byte read covers 2 blocks
    if (done > MAX_FW_BLOCKS_PER_SLOT) done = MAX_FW_BLOCKS_PER_SLOT;
    monitor.progressPercent = (uint8_t)((done * 100u) / MAX_FW_BLOCKS_PER_SLOT);
    monitor.lastFirmwareBlock = info.blockIndex;
    monitor.lastSlot = inSlotB ? 'B' : 'A';
    monitor.haveBlock = true;
    monitor.seenFirmwareRequest = true;
  }

  // Device A status bits (WEB-009). A packet without A_STATUS changes nothing.
  if (!info.hasAStatus) return;
  bool inProgress = (info.aStatus & A_STATUS_FOTA_IN_PROGRESS) != 0;
  bool failed     = (info.aStatus & A_STATUS_FOTA_FAILED) != 0;
  if (failed)                 monitor.state = FOTA_VIEW_FAILED;   // includes reserved "both 1"
  else if (inProgress)
  {
    monitor.state = FOTA_VIEW_ACTIVE;
    monitor.seenInProgress = true;
  }
  else if (monitor.seenFirmwareRequest && monitor.seenInProgress) monitor.state = FOTA_VIEW_SUCCESS;
  else if (monitor.state != FOTA_VIEW_SUCCESS) monitor.state = FOTA_VIEW_IDLE;
}

const char *fotaViewStateText(FotaViewState state)
{
  switch (state)
  {
    case FOTA_VIEW_IDLE:    return "IDLE";
    case FOTA_VIEW_ACTIVE:  return "ACTIVE (downloading or paused)";
    case FOTA_VIEW_FAILED:  return "FAILED";
    case FOTA_VIEW_SUCCESS: return "SUCCESS (installed and activated)";
  }
  return "?";
}