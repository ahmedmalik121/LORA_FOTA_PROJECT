// =====================================================================================
// block_server.cpp  -  see block_server.h
// =====================================================================================
#include "block_server.h"
#include "package_store.h"

// Package number of the last manifest read served (B-FW-011: the flag is cleared only
// by a firmware read that FOLLOWS a manifest read of the current package)
static bool    manifestReadSeen = false;
static uint8_t manifestReadSeq  = 0;

// Current B_STATUS byte from the package store flags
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

// Append B's application payload (status byte + free bytes) at response[position].
// Returns the new response length.
static size_t appendAppPayload(uint8_t response[], size_t position, uint8_t bStatus,
                               const uint8_t bAppData[], size_t bAppDataLength)
{
  if (bAppDataLength > APP_DATA_MAX_BYTES) bAppDataLength = APP_DATA_MAX_BYTES;
  response[position++] = bStatus;
  for (size_t i = 0; i < bAppDataLength; i++) response[position++] = bAppData[i];
  return position;
}

// Read rules of spec section 6, in order. Returns 0 if the read is allowed,
// otherwise the reject reason.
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
