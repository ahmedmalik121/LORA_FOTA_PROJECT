// =====================================================================================
// Device B  -  ESP32 + Semtech SX1262MB2xAS shield  -  LoRa FOTA block server (M2, v4)
//
// Protocol: "LoRa FOTA protocol specification v1" (Part 1, unencrypted), client spec V1.19.
// Device B listens all the time and answers each valid Device A request once:
//   APP_REQ      (0x01) -> APP_RSP      (0x81)
//   FOTA_REQ_64  (0x02) -> FOTA_RSP_64  (0x82): 64 bytes at file offset 64 x block index
//   FOTA_REQ_128 (0x03) -> FOTA_RSP_128 (0x83): 128 bytes, even block index
//   bad FOTA read       -> FOTA_REJECT  (0x84) with a reason code
// Every response ends with B's application payload: B_STATUS byte (New Firmware Available,
// Package Ready) + B_APP_DATA_BYTES test bytes. Device B never parses the package.
//
// Files in this sketch:
//   lfota_protocol.h          protocol constants (IDENTICAL copy in Device A)
//   block_server.h / .cpp     builds responses, follows Device A's FOTA status (no radio)
//   package_store.h / .cpp    the 205,056-byte package + flags kept in NVS
//   radio_link.h / .cpp       radio functions (the only part using RadioLib), unchanged
//   fw_package.h              made by "lfota.py sign": copy it from the release folder
//
// Serial commands (type a letter + Enter in the Serial Monitor) for bench tests:
//   n  simulate "new package stored"     -> Package Ready + New Firmware Available set
//   u  simulate "replacement uploading"  -> package unavailable, FOTA reads get NO_PACKAGE
//   s  print status        r  reset counters        h  help
//
// RadioLib 8.x, esp32 core 3.3.x
// v4 (2026-12-21): rewritten for protocol v1 / manifest 0x02 / combined 205,056-byte package.
// v4.1 (2026-12-21): package number in B_STATUS bits 2..7; New Firmware Available cleared
//       only by a firmware read after a manifest read of the current package (B-FW-011).
// v4.2 (2026-12-23): clearer log text (B_STATUS, A_STATUS, timing limit, Device A state). No change
//       to the protocol, the timing or the package handling.
// =====================================================================================

#include "lfota_protocol.h"
#include "block_server.h"
#include "package_store.h"
#include "radio_link.h"

// ---- Settings ----
const uint32_t BAUD_RATE             = 115200;  // Serial monitor speed
const uint32_t SERIAL_START_DELAY_MS = 1000;    // time for the Serial monitor to connect
const uint32_t REPLY_DELAY_MS        = 5;       // from request received to start of reply (3..15)
const size_t   B_APP_DATA_BYTES      = 15;      // free app bytes after B_STATUS (0..15);
                                                // 15 = full-size packets (worst-case airtime)
const uint32_t RESPONSE_DEADLINE_MS  = A_RX_WINDOW_FOTA_MS;  // reply must end within 100 ms
const size_t   FILE_BYTES_TO_PRINT   = 16;      // file bytes shown in the log
const size_t   RX_BUFFER_BYTES       = 256;     // larger than any valid request, to see bad lengths
const uint32_t HALT_DELAY_MS         = 1000;

static_assert(REPLY_DELAY_MS >= B_REPLY_DELAY_MIN_MS && REPLY_DELAY_MS <= B_REPLY_DELAY_MAX_MS,
              "REPLY_DELAY_MS must be 3..15 ms (protocol spec section 7)");
static_assert(B_APP_DATA_BYTES <= APP_DATA_MAX_BYTES, "at most 15 free application bytes");

// ---- Log layout ----
const char *const LINE_DOUBLE = "================================================================";
const char *const LINE_SINGLE = "----------------------------------------------------------------";

// ---- Buffers (fixed size, no dynamic memory) ----
uint8_t receivedPacket[RX_BUFFER_BYTES];
uint8_t responsePacket[RESPONSE_MAX_BYTES];
uint8_t bAppData[APP_DATA_MAX_BYTES];

// ---- Counters (since start-up or the last 'r' command) ----
struct ServerCounters
{
  uint32_t receiveErrors;      // radio errors (CRC) and ignored packets
  uint32_t appRequests;        // APP_REQ answered
  uint32_t manifestReads;      // FOTA reads at blocks 0, 1, 1602, 1603
  uint32_t firmwareReads;      // FOTA reads at other blocks (served)
  uint32_t rejects;            // FOTA_REJECT sent
  uint32_t responsesSent;      // responses the radio sent
  uint32_t sendErrors;         // responses the radio failed to send
  uint32_t lateResponses;      // responses that ended after the 100 ms deadline
};
ServerCounters counters = {};
FotaMonitor    fotaMonitor;
uint32_t       radioEvents        = 0;   // numbers the log blocks
uint32_t       lastRequestTimeMs  = 0;
bool           hadRequestBefore   = false;
bool           lastRequestWasRead = false;   // last request was a FOTA read (log text only)

// ================================================================ declarations
void stopWithError(const char *what, int16_t code);
void listenAgain();
void printHexBytes(const uint8_t bytes[], size_t count);
const char *typeName(uint8_t type);
const char *rejectName(uint8_t reason);
void printHexByte(uint8_t value);
void printAStatus(uint8_t status);
void printBStatus(uint8_t status);
void printBlockMeaning(uint16_t blockIndex);
void printStatus(bool withBStatus);
void printHelp();
void handleSerialCommand();
void printIgnored(const char *problem, int16_t code, size_t length, float rssi, float snr);
void printExchange(const RequestInfo &info, size_t requestLength, size_t responseLength,
                   float rssi, float snr, uint32_t msSincePrevious, uint32_t turnaroundMs,
                   uint32_t sendTimeMs, int16_t sendResult);

// ================================================================ setup and loop

// Start-up:
//   1. packageStoreBegin(): is fw_package.h a new package or the same as before the restart?
//      New -> New Firmware flag set. Same -> flag restored as it was.
//   2. Start the radio (stop with an error text if it fails).
//   3. Listen for the first request. Device B never sends anything on its own (SYS-002).
void setup()
{
  Serial.begin(BAUD_RATE);
  delay(SERIAL_START_DELAY_MS);
  Serial.println(LINE_DOUBLE);
  Serial.println("Device B (ESP32 + SX1262) LoRa FOTA block server, M2 v4.2, protocol v1 rev 1.1");
  Serial.println(LINE_DOUBLE);

  for (size_t i = 0; i < APP_DATA_MAX_BYTES; i++) bAppData[i] = (uint8_t)i;  // test pattern 00 01 02 ...

  packageStoreBegin();
  fotaMonitorReset(fotaMonitor);
  Serial.print("Package : "); Serial.print(PACKAGE_BYTES); Serial.print(" bytes, fingerprint ");
  printHexBytes(packageFingerprint(), 8); Serial.println("(first 8 bytes of SHA-256)");
  Serial.println(packageIsNewSinceLastStart()
                 ? "          NEW package (not seen before this start): New Firmware Available set"
                 : "          same package as before the last reset: flags restored from NVS");
  printStatus(true);

  int16_t result = startRadio();
  if (result != RADIO_OK) stopWithError("radio.begin", result);
  Serial.println("radio.begin OK");
  printHelp();

  listenAgain();
  Serial.println("B listening for the first request...");
}

// Wait for one request from Device A and answer it once:
//   0. Nothing received: save a pending flag to NVS, look for a serial command.
//   1. Read the packet. Radio error (e.g. CRC): no answer, listen again.
//   2. handleRequest() builds the answer. Unknown or malformed packet: no answer.
//   3. Start the answer REPLY_DELAY_MS (5 ms) after the request, then listen again at once.
//   4. Only now the slow work: NVS, counters, log.
//
// The complete answer must end within 40 ms (app) or 100 ms (FOTA) after the request, because
// Device A stops listening then. So nothing slow may be done before step 3 is finished.
void loop()
{
  if (!isRadioEventWaiting())
  {
    packageStoreService();          // pending NVS writes, only while nothing is to be answered
    handleSerialCommand();
    return;
  }
  uint32_t eventTimeMs = millis();
  radioEvents++;

  // ---- 1. Read the packet ----
  size_t receivedLength = 0;
  float  rssi = 0;
  float  snr  = 0;
  int16_t result = readReceivedPacket(receivedPacket, sizeof(receivedPacket), receivedLength, rssi, snr);
  if (result != RADIO_OK)
  {
    counters.receiveErrors++;
    listenAgain();
    printIgnored("receive error (e.g. CRC)", result, receivedLength, rssi, snr);
    return;
  }
  if (receivedLength > sizeof(receivedPacket)) receivedLength = sizeof(receivedPacket);

  // ---- 2. Build the response (no NVS write, no printing here: timing matters) ----
  RequestInfo info;
  size_t responseLength = handleRequest(receivedPacket, receivedLength,
                                        bAppData, B_APP_DATA_BYTES, responsePacket, info);
  if (!info.shouldReply)
  {
    counters.receiveErrors++;
    listenAgain();
    printIgnored(info.ignoreReason, RADIO_OK, receivedLength, rssi, snr);
    return;
  }

  // ---- 3. Start the reply REPLY_DELAY_MS after the request arrived ----
  while (millis() - eventTimeMs < REPLY_DELAY_MS) { }
  uint32_t sendStartMs = millis();
  int16_t sendResult = sendPacket(responsePacket, responseLength);
  uint32_t sendTimeMs = millis() - sendStartMs;
  listenAgain();                                   // back to receive at once (RF-004)

  // ---- 4. After the reply: NVS, counters, log ----
  packageStoreService();
  fotaMonitorUpdate(fotaMonitor, info);
  uint32_t turnaroundMs = sendStartMs - eventTimeMs;
  if (sendResult == RADIO_OK) counters.responsesSent++; else counters.sendErrors++;
  if (turnaroundMs + sendTimeMs > RESPONSE_DEADLINE_MS) counters.lateResponses++;
  if (info.requestType == TYPE_APP_REQ)                  counters.appRequests++;
  else if (info.responseType == TYPE_FOTA_REJECT)        counters.rejects++;
  else if (isManifestBlock(info.blockIndex))             counters.manifestReads++;
  else                                                   counters.firmwareReads++;

  uint32_t msSincePrevious = hadRequestBefore ? (eventTimeMs - lastRequestTimeMs) : 0;
  lastRequestTimeMs = eventTimeMs;
  hadRequestBefore = true;
  printExchange(info, receivedLength, responseLength, rssi, snr, msSincePrevious,
                turnaroundMs, sendTimeMs, sendResult);
}

// ================================================================ helpers

void stopWithError(const char *what, int16_t code)
{
  Serial.print(what); Serial.print(" failed, code "); Serial.println(code);
  while (true) delay(HALT_DELAY_MS);
}

void listenAgain()
{
  int16_t result = startListening();
  if (result != RADIO_OK)
  {
    Serial.print("startReceive failed, code "); Serial.println(result);
  }
}

void printHexBytes(const uint8_t bytes[], size_t count)
{
  for (size_t i = 0; i < count; i++)
  {
    if (bytes[i] < 0x10) Serial.print('0');
    Serial.print(bytes[i], HEX);
    Serial.print(' ');
  }
}

const char *typeName(uint8_t type)
{
  switch (type)
  {
    case TYPE_APP_REQ:      return "APP_REQ";
    case TYPE_FOTA_REQ_64:  return "FOTA_REQ_64";
    case TYPE_FOTA_REQ_128: return "FOTA_REQ_128";
    case TYPE_APP_RSP:      return "APP_RSP";
    case TYPE_FOTA_RSP_64:  return "FOTA_RSP_64";
    case TYPE_FOTA_RSP_128: return "FOTA_RSP_128";
    case TYPE_FOTA_REJECT:  return "FOTA_REJECT";
  }
  return "UNKNOWN";
}

const char *rejectName(uint8_t reason)
{
  switch (reason)
  {
    case REJECT_NO_PACKAGE:     return "NO_PACKAGE";
    case REJECT_OUT_OF_FILE:    return "OUT_OF_FILE";
    case REJECT_ODD_INDEX:      return "ODD_INDEX";
    case REJECT_CROSSES_REGION: return "CROSSES_REGION";
  }
  return "?";
}

void printHexByte(uint8_t value)
{
  Serial.print("0x"); if (value < 0x10) Serial.print('0'); Serial.print(value, HEX);
}

// Device A's status byte in words
//   0x00 idle   0x01 update in progress   0x02 last update failed   0x03 reserved
void printAStatus(uint8_t status)
{
  bool inProgress = (status & A_STATUS_FOTA_IN_PROGRESS) != 0;
  bool failed     = (status & A_STATUS_FOTA_FAILED) != 0;
  printHexByte(status);
  if (inProgress && failed) Serial.print(" = reserved value (both bits set)");
  else if (inProgress)      Serial.print(" = UPDATE IN PROGRESS");
  else if (failed)          Serial.print(" = LAST UPDATE FAILED");
  else                      Serial.print(" = idle, no update");
}

// Device B's status byte in words: package number (bits 2..7) | ready (bit 1) | new (bit 0)
//   0x97 = 100101 1 1 -> package #37, ready, new
//   0x96 = 100101 1 0 -> package #37, ready, firmware read already started
//   0x00              -> no package
void printBStatus(uint8_t status)
{
  printHexByte(status);
  if ((status & B_STATUS_PACKAGE_READY) == 0)
  {
    Serial.print(" = NO PACKAGE (Device A must wait)");
    return;
  }
  Serial.print(" = package #"); Serial.print((status & B_STATUS_PACKAGE_SEQ_MASK) >> B_STATUS_PACKAGE_SEQ_SHIFT);
  Serial.print(" | READY | ");
  Serial.print((status & B_STATUS_NEW_FW_AVAILABLE) ? "NEW (firmware not read yet)"
                                                    : "not new (firmware read started)");
}

// Explain a block index for the log (fixed numbering only, no manifest parsing)
void printBlockMeaning(uint16_t blockIndex)
{
  if (isManifestBlock(blockIndex))
  {
    Serial.print(blockIndex < SLOT_B_MANIFEST_BLOCK ? "slot A manifest" : "slot B manifest");
    return;
  }
  if (blockIndex >= PACKAGE_BLOCKS) { Serial.print("past end of file"); return; }
  bool inSlotB = blockIndex >= SLOT_B_MANIFEST_BLOCK;
  uint16_t first = inSlotB ? SLOT_B_FIRST_FW_BLOCK : SLOT_A_FIRST_FW_BLOCK;
  Serial.print(inSlotB ? "slot B firmware, block " : "slot A firmware, block ");
  Serial.print(blockIndex - first + 1); Serial.print(" of max "); Serial.print(MAX_FW_BLOCKS_PER_SLOT);
}

// Print Device A's update state as Device B sees it, the estimated progress and the counters.
// withBStatus = true also prints Device B's own status byte (start-up and serial commands).
// The percentage is only an estimate: requested block / 1600 blocks (100 KiB). A 510-unit image
// therefore ends at about 63 %, not 100 % (WEB-008).
void printStatus(bool withBStatus)
{
  uint8_t b = 0;
  if (packageIsReady())
  {
    b |= B_STATUS_PACKAGE_READY;
    if (newFirmwareFlag()) b |= B_STATUS_NEW_FW_AVAILABLE;
    b |= (uint8_t)((packageSequence() << B_STATUS_PACKAGE_SEQ_SHIFT) & B_STATUS_PACKAGE_SEQ_MASK);
  }
  if (withBStatus)
  {
    Serial.print("Device B: B_STATUS "); printBStatus(b); Serial.println();
  }
  Serial.print("Device A: ");
  if (fotaMonitor.state != FOTA_VIEW_ACTIVE) Serial.print(fotaViewStateText(fotaMonitor.state));
  else if (!packageIsReady())                Serial.print("PAUSED (no package on Device B)");
  else if (lastRequestWasRead)               Serial.print("DOWNLOADING");
  else                                       Serial.print("IN PROGRESS, not reading now (paused, or complete and not installed yet)");
  if (fotaMonitor.haveBlock)
  {
    Serial.print(", last firmware block "); Serial.print(fotaMonitor.lastFirmwareBlock);
    Serial.print(" (slot "); Serial.print(fotaMonitor.lastSlot); Serial.print("), estimated ");
    Serial.print(fotaMonitor.progressPercent); Serial.print("% of 100 KiB");
  }
  Serial.println();
  Serial.print("Counters: app "); Serial.print(counters.appRequests);
  Serial.print(" | manifest "); Serial.print(counters.manifestReads);
  Serial.print(" | firmware "); Serial.print(counters.firmwareReads);
  Serial.print(" | reject "); Serial.print(counters.rejects);
  Serial.print(" | rx err/ignored "); Serial.print(counters.receiveErrors);
  Serial.print(" | sent "); Serial.print(counters.responsesSent);
  Serial.print(" | send err "); Serial.print(counters.sendErrors);
  Serial.print(" | late (>100 ms) "); Serial.println(counters.lateResponses);
}

void printHelp()
{
  Serial.println("Commands: n = new package stored, u = replacement uploading (no package),");
  Serial.println("          s = status, r = reset counters, h = help");
}

// Serial commands for bench tests. Only called while no radio packet is waiting.
//   n  acts as if a new package was stored: flag set, package number + 1, same file.
//      Device A downloads it only if this release is not already complete there.
//   u  acts as if a new file is being uploaded: no package, Device A pauses. End it with n.
//   s  print the status      r  reset the counters      other keys: help
void handleSerialCommand()
{
  if (!Serial.available()) return;
  char command = (char)Serial.read();
  if (command == '\r' || command == '\n' || command == ' ') return;
  Serial.println(LINE_DOUBLE);
  switch (command)
  {
    case 'n':
      simulateReplacementDone();
      fotaMonitorReset(fotaMonitor);
      Serial.println("COMMAND n: package stored -> Package Ready + New Firmware Available set");
      break;
    case 'u':
      simulateReplacementStart();
      Serial.println("COMMAND u: replacement uploading -> no package, FOTA reads get NO_PACKAGE");
      Serial.println("           (type n to finish the simulated upload)");
      break;
    case 'r':
      counters = {};
      Serial.println("COMMAND r: counters reset");
      break;
    case 's':
      Serial.println("COMMAND s:");
      break;
    default:
      printHelp();
      Serial.println(LINE_DOUBLE);
      return;
  }
  printStatus(true);
  Serial.println(LINE_DOUBLE);
}

// Log block for a packet that got no response
void printIgnored(const char *problem, int16_t code, size_t length, float rssi, float snr)
{
  Serial.println(LINE_DOUBLE);
  Serial.print("#"); Serial.print(radioEvents); Serial.print("  uptime ");
  Serial.print(millis() / 1000); Serial.println(" s  |  PACKET IGNORED, no response");
  Serial.println(LINE_SINGLE);
  Serial.print("  signal : RSSI "); Serial.print(rssi); Serial.print(" dBm  SNR ");
  Serial.print(snr); Serial.println(" dB");
  Serial.print("  length : "); Serial.print(length); Serial.println(" bytes");
  if (length > 0)
  {
    Serial.print("  bytes  : "); printHexBytes(receivedPacket, length < 24 ? length : 24);
    if (length > 24) Serial.print("...");
    Serial.println();
  }
  Serial.print("  reason : "); Serial.print(problem);
  if (code != RADIO_OK) { Serial.print(", RadioLib code "); Serial.print(code); }
  Serial.println();
  Serial.println(LINE_DOUBLE);
  Serial.println();
}

// Log block for one request/response exchange (printed after the response was sent)
void printExchange(const RequestInfo &info, size_t requestLength, size_t responseLength,
                   float rssi, float snr, uint32_t msSincePrevious, uint32_t turnaroundMs,
                   uint32_t sendTimeMs, int16_t sendResult)
{
  Serial.println(LINE_DOUBLE);
  Serial.print("#"); Serial.print(radioEvents); Serial.print("  uptime ");
  Serial.print(millis() / 1000); Serial.print(" s");
  if (msSincePrevious > 0)
  {
    Serial.print("  |  "); Serial.print(msSincePrevious); Serial.print(" ms after previous request");
  }
  Serial.println();
  Serial.println(LINE_SINGLE);

  // Request
  Serial.print("A -> B  "); Serial.print(typeName(info.requestType));
  if (info.requestType != TYPE_APP_REQ)
  {
    Serial.print("  block "); Serial.print(info.blockIndex); Serial.print(" (");
    printBlockMeaning(info.blockIndex); Serial.print(")");
  }
  Serial.println();
  Serial.print("        "); Serial.print(requestLength); Serial.print(" bytes: ");
  printHexBytes(receivedPacket, requestLength); Serial.println();
  Serial.print("        A_STATUS ");
  if (info.hasAStatus) printAStatus(info.aStatus); else Serial.print("(none, 0-byte app payload)");
  Serial.print("   app payload "); Serial.print(info.requestAppLength); Serial.println(" bytes");
  Serial.print("        RSSI "); Serial.print(rssi); Serial.print(" dBm  SNR ");
  Serial.print(snr); Serial.println(" dB");

  // Response
  Serial.print("B -> A  "); Serial.print(typeName(info.responseType));
  if (info.responseType == TYPE_FOTA_REJECT)
  {
    Serial.print("  reason "); Serial.print(rejectName(info.rejectReason));
  }
  Serial.print("  "); Serial.print(responseLength); Serial.println(" bytes");
  if (info.responseType == TYPE_FOTA_RSP_64 || info.responseType == TYPE_FOTA_RSP_128)
  {
    Serial.print("        file offset "); Serial.print((uint32_t)info.blockIndex * BLOCK_BYTES);
    Serial.print(": "); printHexBytes(&responsePacket[POS_FILE_DATA], FILE_BYTES_TO_PRINT);
    Serial.println("...");
  }
  Serial.print("        B_STATUS "); printBStatus(info.bStatus);
  if (info.clearedNewFwFlag) Serial.print("  <- NEW flag cleared now");
  Serial.println();
  Serial.print("        timing: reply started "); Serial.print(turnaroundMs);
  Serial.print(" ms after request, took "); Serial.print(sendTimeMs);
  Serial.print(" ms, ended ~"); Serial.print(turnaroundMs + sendTimeMs);
  Serial.print(" ms after request");
  uint32_t limitMs = (info.requestType == TYPE_APP_REQ) ? A_RX_WINDOW_APP_MS : A_RX_WINDOW_FOTA_MS;
  Serial.print(", limit "); Serial.print(limitMs);
  Serial.print(turnaroundMs + sendTimeMs > limitMs ? " ms: TOO LATE" : " ms: OK");
  Serial.println();
  if (sendResult != RADIO_OK)
  {
    Serial.print("        SEND FAILED, RadioLib code "); Serial.println(sendResult);
  }
  Serial.println(LINE_SINGLE);
  lastRequestWasRead = (info.requestType != TYPE_APP_REQ);
  printStatus(false);              // B_STATUS is already printed above
  Serial.println(LINE_DOUBLE);
  Serial.println();
}