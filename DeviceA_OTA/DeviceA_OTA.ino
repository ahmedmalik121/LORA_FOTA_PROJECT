// =====================================================================================
// Device A  -  LoRa FOTA application (Wio-E5 module, STM32WLE5JC)
//
// Device A starts every exchange. In each cycle (CYCLE_PERIOD_MS) it sends one request,
// waits for one answer from Device B and sleeps until the next cycle.
//
//   - Request: application data only, or application data + a firmware read.
//   - The first application byte tells the other side the update status (A_STATUS / B_STATUS).
//   - When Device B announces a new package, Device A reads the manifest for its inactive slot
//     and then the firmware, one 128-byte unit after the other (1 x 128 or 2 x 64 bytes).
//   - Every unit goes to the FOTA engine. The engine checks the signature, writes the flash,
//     saves checkpoints and says which block is needed next.
//   - After a reset the download continues after the last saved flash page.
//   - When all units are stored and the SHA-256 is correct, the image is ready for installation.
//
// Files:
//   lfota_protocol.h           packet layout, IDENTICAL copy in Device B
//   radio_link.*               radio functions (the only part that uses RadioLib)
//   low_power.*                Low-power Sleep and RTC time
//   fota_engine.*              manifest check, page writes, checkpoints
//   fota_config.h              flash map, package and manifest layout
//   fota_sha256.*              SHA-256
//   fota_platform*             connects the engine to the flash driver
//   flash_driver*              erase, write and checked read of the flash
//   ota_public_key.h           public key, made by "lfota.py keygen"
//
// Arduino IDE: board LoRa boards -> LoRa-E5 mini, App flash slot -> Slot A
// Libraries:   RadioLib, STM32duino RTC, micro-ecc-lfota
// =====================================================================================

#include <string.h>
#include "lfota_protocol.h"
#include "radio_link.h"
#include "low_power.h"
#include "flash_driver.h"
#include "fota_engine.h"
#include "fota_platform.h"
#include "fota_sha256.h"

// ---- Main settings ----
const uint32_t CYCLE_PERIOD_MS     = 200;   // time between two requests (10000 = normal; 1000 = fast test download)
const bool     LOG_ENABLED         = true;    // false when measuring current
const bool     START_FRESH_AT_BOOT = true;   // true = erase the FOTA checkpoints at start-up (test only)

enum ReadSize : uint8_t
{
  READ_ALWAYS_128,     // one 128-byte read per unit (normal)
  READ_ALWAYS_64,      // two 64-byte reads per unit (low-energy mode)
  READ_MIXED,          // even units 128, odd units 2 x 64 (mixed reads)
};
const ReadSize FIRMWARE_READ_SIZE  = READ_ALWAYS_128;
const bool     MANIFEST_AS_TWO_64  = false;   // true = manifest as 2 x 64 bytes
const size_t   A_APP_DATA_BYTES    = 15;      // free app bytes after A_STATUS (0..15); 15 = full size

// ---- Idle mode ----
enum IdleMode : uint8_t
{
  IDLE_BUSY_WAIT,          // no sleep, CPU at 8 MHz all the time (debug only)
  IDLE_LP_SLEEP_1MHZ,      // Low-power Sleep @ 1 MHz between requests and during radio work
};
const IdleMode IDLE_MODE           = IDLE_LP_SLEEP_1MHZ;

// ---- Current measurement of a SHA-256 over a whole image ----
// true = after every exchange, hash this many bytes of the running slot in one go. The update
// itself never does this: it hashes every unit when it arrives. Only to measure time and current.
const bool     MEASURE_WHOLE_IMAGE_HASH = false;
const uint32_t MEASURE_HASH_BYTES       = 65280;    // size of the test image (102400 = full slot)

// ---- Other settings ----
const uint32_t BAUD_RATE              = 115200;
const uint32_t SERIAL_START_DELAY_MS  = 1000;
const uint32_t MISSES_BEFORE_BACKOFF  = 30;     // lost FOTA responses in a row
const uint32_t BACKOFF_EVERY_CYCLES   = 6;      // then one FOTA request every 6th cycle
const uint32_t PROGRESS_EVERY_UNITS   = 50;     // progress line every N units
const uint32_t APP_LOG_EVERY_CYCLES   = 1;      // when no update runs, print every Nth cycle (1 = all)
const uint32_t MIN_SLEEP_MS           = 10;
const uint32_t EARLY_WAKE_MAX_WAIT_MS = 1000;
const uint32_t SLEEP_CHECK_MS         = 100;
const uint32_t HZ_PER_MHZ             = 1000000;
const uint32_t PERCENT_FULL           = 100;

// ---- Serial log pins (only PA2 is wired to the serial converter) ----
const uint32_t LOG_TX_PIN             = PA2;
const uint32_t LOG_RX_PIN             = PA3;

// ---- LED on PA15 (lit after reset) ----
const bool     OUR_TEST_PCB_HAS_LED_ON_PA15 = true;
const uint32_t OUR_TEST_PCB_LED_PIN   = PA15;

// ---- Log output (LOG_ENABLED = false: everything printed goes nowhere) ----
class NoLogOutput : public Print
{
public:
  size_t write(uint8_t) override { return 1; }
  size_t write(const uint8_t *, size_t size) override { return size; }
};
NoLogOutput noLogOutput;
Print &Log = LOG_ENABLED ? static_cast<Print &>(Serial) : static_cast<Print &>(noLogOutput);

// ---- FOTA engine (all its state lives here, about 2.6 KB) ----
FotaWorkArea fotaWork;

// ---- Application FOTA state ----
bool     slotsKnown        = false;
bool     fotaActive        = false;   // sending FOTA reads
bool     statusInProgress  = false;   // A_STATUS bit 0
bool     statusFailed      = false;   // A_STATUS bit 1
bool     haveBStatus       = false;   // at least one B_STATUS received since start
bool     lastNewFw         = false;   // previous New Firmware Available (edge detection)
bool     packageReady      = false;   // Device B has a complete package
bool     haveSeq           = false;   // lastSeq is valid
uint8_t  lastSeq           = 0;       // Device B package number (B_STATUS bits 2..7)
bool     manifestRefresh   = false;   // read the manifest before more firmware
bool     halfValid         = false;   // first 64-byte half of a unit kept in RAM
uint16_t halfBlock         = 0;       // its (even) block index
uint8_t  halfData[BLOCK_BYTES];
uint8_t  unitData[UNIT_BYTES];

// ---- Packets ----
uint8_t requestPacket[REQUEST_MAX_BYTES];
uint8_t responsePacket[RESPONSE_MAX_BYTES + 16];   // +16: room to see an oversized response
size_t  responseLength = 0;

// ---- What the current cycle asked for ----
struct RequestPlan
{
  uint8_t  type;        // TYPE_APP_REQ / TYPE_FOTA_REQ_64 / TYPE_FOTA_REQ_128
  uint16_t block;       // FOTA reads only
};

// ---- Cycle timing and counters ----
uint32_t cycleNumber       = 0;
uint64_t nextCycleTimeMs   = 0;
uint32_t overrunCount      = 0;
uint32_t missesInARow      = 0;
uint32_t totalMisses       = 0;
uint32_t badResponses      = 0;
uint32_t fotaRequests      = 0;
uint32_t rejectsFromB      = 0;
uint32_t manifestVerifyMs  = 0;
uint32_t slowestSubmitMs   = 0;   // usually a page commit
uint64_t fotaStartRtcMs    = 0;
uint32_t unitsAtStart      = 0;

// ================================================================ declarations
void ourTestPcbOnly_turnOffLedOnPA15();
void startLog();
bool findSlots();
void measureWholeImageHash();
void printReceiverStartTimeOnce();
void printExtractedUnit(uint16_t block, const uint8_t unit[], const FotaStatus &s, bool isManifest);
void printRunningImageHash(const FotaStatus &s);
void printFlashAndCheckpoint(const FotaStatus &s, const FotaResult &res, bool pageWritten, uint32_t tookMs);
void printHex(const uint8_t bytes[], size_t count);
void printSleepDiagnostics();
void putRadioToSleep();
void waitForNextCycle();
void eraseCheckpointsForTest();
void statusFromEngine(const char *when);
RequestPlan planRequest();
size_t buildRequest(const RequestPlan &plan);
bool checkResponse(const RequestPlan &plan, size_t &fixedBytes);
void handleFileData(const RequestPlan &plan);
void submitUnit(uint16_t block, const uint8_t unit[]);
void handleReject(uint8_t reason);
bool handleBStatus(size_t fixedBytes);
void printExchange(const RequestPlan &plan, ExchangeResult r, float rssi, float snr, int16_t code);
void printProgress(const FotaStatus &s);
void printSummary(const char *verdict);
void printResetCause();
const char *typeName(uint8_t type);
uint16_t firstFirmwareBlockOf(const FotaStatus &s);
void printBlockMeaning(uint16_t block, bool half);

// ================================================================ setup and loop

// Start-up: runs once after every reset. Starts the log, finds the running slot, starts the RTC
// and sleep mode, the radio and the FOTA engine, and continues an unfinished update.
void setup()
{
  bool awakeClockSet = setClockTo8MHz();              // first: everything below uses this clock
  ourTestPcbOnly_turnOffLedOnPA15();
  startLog();
  Log.println();
  Log.println("================================================================");
  Log.println("Device A LoRa FOTA");
  Log.println("================================================================");
  printResetCause();

  slotsKnown = findSlots();
  bool lowPowerReady = startLowPower();
  bool sleepMode = (IDLE_MODE == IDLE_LP_SLEEP_1MHZ);
  Log.print("System clock "); Log.print(SystemCoreClock / HZ_PER_MHZ); Log.print(" MHz, idle: ");
  if (!sleepMode)         Log.println("busy wait (no sleep)");
  else if (lowPowerReady) Log.println("Low-power Sleep @ 1 MHz, RTC alarm wake-up");
  else                    Log.println("WARNING: clock is not MSI, sleeping at full clock");
  if (!awakeClockSet) Log.println("WARNING: the 8 MHz clock could not be set");
  Log.print("Cycle "); Log.print(CYCLE_PERIOD_MS); Log.print(" ms, firmware reads ");
  Log.print(FIRMWARE_READ_SIZE == READ_ALWAYS_128 ? "128" : FIRMWARE_READ_SIZE == READ_ALWAYS_64 ? "2 x 64" : "mixed 128 / 2 x 64");
  Log.print(", manifest "); Log.println(MANIFEST_AS_TWO_64 ? "2 x 64" : "1 x 128");

  if (!slotsKnown)
  {
    Log.println("STOP: not running from slot A or slot B (build with App flash slot = Slot A)");
    return;
  }

  int16_t result = startRadio(sleepMode);
  if (result != RADIO_OK)
  {
    Log.print("STOP: radio.begin failed, code "); Log.println(result);
    slotsKnown = false;
    return;
  }
  Log.println("radio.begin OK");
  if (sleepMode)
  {
    putRadioToSleep();
    lowPowerSleepUntil(rtcNowMs() + SLEEP_CHECK_MS, nullptr);
    printSleepDiagnostics();
  }

  flashDriverBegin();
  if (START_FRESH_AT_BOOT) eraseCheckpointsForTest();
  Fota_Init(&fotaWork);
  statusFromEngine("start-up");

  nextCycleTimeMs = rtcNowMs();
}

// One cycle = one request and one answer (CYCLE_PERIOD_MS):
//   1. waitForNextCycle()     sleep until the next cycle starts
//   2. planRequest()          choose: app data only, manifest or firmware block
//   3. buildRequest()         make the packet
//   4. sendAndWaitForReply()  send it, listen 40 ms (app) or 100 ms (FOTA), radio to sleep
//   5. checkResponse()        is it the right answer? If not: count it, try again next cycle
//   6. handleBStatus()        did Device B announce a new package? (before using file bytes)
//   7. handleFileData()       use the file bytes
void loop()
{
  if (!slotsKnown)
  {
    if (IDLE_MODE == IDLE_LP_SLEEP_1MHZ) lowPowerSleepUntil(rtcNowMs() + 60000, nullptr);
    return;
  }
  waitForNextCycle();
  cycleNumber++;

  RequestPlan plan = planRequest();
  size_t requestLength = buildRequest(plan);
  uint32_t window = (plan.type == TYPE_APP_REQ) ? A_RX_WINDOW_APP_MS : A_RX_WINDOW_FOTA_MS;
  float rssi = 0, snr = 0;
  int16_t code = RADIO_OK;
  ExchangeResult r = sendAndWaitForReply(requestPacket, requestLength, responsePacket,
                                         sizeof(responsePacket), responseLength, window,
                                         rssi, snr, code);
  putRadioToSleep();
  if (plan.type != TYPE_APP_REQ) fotaRequests++;
  if (MEASURE_WHOLE_IMAGE_HASH) measureWholeImageHash();

  size_t fixedBytes = 0;
  bool good = (r == EXCHANGE_OK) && checkResponse(plan, fixedBytes);
  if (!good)
  {
    if (r == EXCHANGE_OK) badResponses++;
    if (plan.type != TYPE_APP_REQ) { missesInARow++; totalMisses++; }
    printExchange(plan, r, rssi, snr, code);
    return;
  }
  // Only a good FOTA response ends the backoff. A good APP_RSP does not: on a weak link the
  // short app packets can arrive while the long FOTA responses are still lost.
  if (plan.type != TYPE_APP_REQ) missesInARow = 0;
  printExchange(plan, r, rssi, snr, code);
  printReceiverStartTimeOnce();
  // B_STATUS first: if Device B announces a new package, the file bytes in this response
  // may already come from it, so they are not used (the manifest is read again).
  bool newPackage = handleBStatus(fixedBytes);
  if (newPackage && plan.type != TYPE_APP_REQ && responsePacket[POS_TYPE] != TYPE_FOTA_REJECT)
  {
    Log.println("      file bytes of this response not used (package changed)");
    return;
  }
  handleFileData(plan);            // submit units / keep halves / handle rejects
}

// ================================================================ FOTA logic

// Decide what to send this cycle.
//
//   APP_REQ (app data only) when: no update is running, B_STATUS is not known yet, Device B has
//     no package, the engine is paused / ready / failed, or backoff is active (after 30 lost
//     FOTA answers in a row only every 6th cycle tries a FOTA read).
//   FOTA read otherwise. The block comes from the engine, not from a counter here:
//     - manifest block, if the engine needs it or a new package was announced (manifestRefresh)
//     - next firmware block of the engine. A lost answer is asked again automatically, because
//       the engine still wants the same block.
//
//   Size: 128 bytes, or 64 + 64 bytes (settings). If the first 64-byte half is already in RAM,
//   only the second half (block + 1) is asked.
RequestPlan planRequest()
{
  RequestPlan plan = {TYPE_APP_REQ, 0};
  if (!fotaActive || !haveBStatus || !packageReady) return plan;
  if (missesInARow >= MISSES_BEFORE_BACKOFF && (cycleNumber % BACKOFF_EVERY_CYCLES) != 0) return plan;

  FotaStatus s = Fota_GetStatus(&fotaWork);
  uint16_t unitBlock;
  if (manifestRefresh || s.nextKind == FOTA_NEXT_MANIFEST) unitBlock = s.manifestBlock;
  else if (s.nextKind == FOTA_NEXT_FIRMWARE && s.mayRequest) unitBlock = s.nextBlock;
  else return plan;                                     // paused, ready or failed

  if (halfValid && halfBlock == unitBlock)
  {
    plan.type = TYPE_FOTA_REQ_64;                        // second half of a started unit
    plan.block = (uint16_t)(unitBlock + 1);
    return plan;
  }
  halfValid = false;                                     // a kept half for another unit is useless
  bool isManifest = (unitBlock == s.manifestBlock);
  bool use64 = isManifest ? MANIFEST_AS_TWO_64
             : (FIRMWARE_READ_SIZE == READ_ALWAYS_64)
               || (FIRMWARE_READ_SIZE == READ_MIXED && ((unitBlock / 2) % 2) == 1);
  plan.type = use64 ? TYPE_FOTA_REQ_64 : TYPE_FOTA_REQ_128;
  plan.block = unitBlock;
  return plan;
}

// Make the request packet in requestPacket[]. Returns its length.
//
//   byte 0      0x11 = protocol version 1, Device A number 1
//   byte 1      type: 0x01 APP_REQ, 0x02 FOTA_REQ_64, 0x03 FOTA_REQ_128
//   bytes 2..3  block index, low byte first (only in FOTA requests)
//   next byte   A_STATUS: bit 0 = update in progress, bit 1 = last update failed
//   then        A_APP_DATA_BYTES app bytes (test pattern A0 A1 ..., real app data later)
//
//   Full size: 18 bytes (APP_REQ) or 20 bytes (FOTA request).
size_t buildRequest(const RequestPlan &plan)
{
  size_t pos = 0;
  requestPacket[pos++] = VERSION_DEVICE_BYTE;
  requestPacket[pos++] = plan.type;
  if (plan.type != TYPE_APP_REQ)
  {
    writeUint16(requestPacket, pos, plan.block);
    pos += 2;
  }
  uint8_t aStatus = (statusInProgress ? A_STATUS_FOTA_IN_PROGRESS : 0)
                  | (statusFailed ? A_STATUS_FOTA_FAILED : 0);
  requestPacket[pos++] = aStatus;
  for (size_t i = 0; i < A_APP_DATA_BYTES && i < APP_DATA_MAX_BYTES; i++)
  {
    requestPacket[pos++] = (uint8_t)(0xA0 + i);          // test pattern A0 A1 ...
  }
  return pos;
}

// Is this the right answer to our request?
// Checks: first byte 0x11, answer type fits the request, 0..16 app bytes at the end.
//
// Result: fixedBytes = length before Device B's app payload, so responsePacket[fixedBytes]
// is the B_STATUS byte:
//   APP_RSP 2, FOTA_RSP_64 66, FOTA_RSP_128 130, FOTA_REJECT 3
bool checkResponse(const RequestPlan &plan, size_t &fixedBytes)
{
  if (responseLength < APP_FIXED_BYTES || responsePacket[POS_VERSION_DEVICE] != VERSION_DEVICE_BYTE) return false;
  uint8_t type = responsePacket[POS_TYPE];
  if (plan.type == TYPE_APP_REQ && type == TYPE_APP_RSP)                fixedBytes = APP_FIXED_BYTES;
  else if (plan.type == TYPE_FOTA_REQ_64 && type == TYPE_FOTA_RSP_64)   fixedBytes = FOTA_RSP_64_FIXED_BYTES;
  else if (plan.type == TYPE_FOTA_REQ_128 && type == TYPE_FOTA_RSP_128) fixedBytes = FOTA_RSP_128_FIXED_BYTES;
  else if (plan.type != TYPE_APP_REQ && type == TYPE_FOTA_REJECT)       fixedBytes = REJECT_FIXED_BYTES;
  else return false;
  return responseLength >= fixedBytes && responseLength - fixedBytes <= APP_PAYLOAD_MAX_BYTES;
}

// Use the file bytes of a good answer. The engine only takes complete 128-byte units.
//
//   APP_RSP               no file bytes, nothing to do
//   FOTA_REJECT           handleReject()
//   128 bytes             one complete unit: submitUnit()
//   64 bytes, even block  first half: keep it in RAM (halfData)
//   64 bytes, odd block   second half: join both halves, then submitUnit()
void handleFileData(const RequestPlan &plan)
{
  uint8_t type = responsePacket[POS_TYPE];
  if (type == TYPE_FOTA_REJECT)
  {
    handleReject(responsePacket[POS_REJECT_REASON]);
    return;
  }
  if (type == TYPE_FOTA_RSP_128)
  {
    submitUnit(plan.block, &responsePacket[POS_FILE_DATA]);
    return;
  }
  if (type != TYPE_FOTA_RSP_64) return;
  if ((plan.block % 2) == 0)
  {
    memcpy(halfData, &responsePacket[POS_FILE_DATA], BLOCK_BYTES);
    halfBlock = plan.block;
    halfValid = true;
    Log.print("      app: 1st half kept in RAM, 2nd half next (block "); Log.print(plan.block + 1); Log.println(")");
    return;
  }
  if (halfValid && halfBlock + 1 == plan.block)
  {
    memcpy(unitData, halfData, BLOCK_BYTES);
    memcpy(&unitData[BLOCK_BYTES], &responsePacket[POS_FILE_DATA], BLOCK_BYTES);
    halfValid = false;
    Log.println("      app: both halves joined into one 128-byte unit");
    submitUnit(halfBlock, unitData);
  }
}

// Give one 128-byte unit (manifest or firmware) to the engine, print the result and react to it.
// The real work is the one call Fota_SubmitUnit(); most other lines are log output.
// The log lines follow the order of the work: received (printExchange), extracted, SHA-256,
// flash, checkpoint, and last the result of the engine with the progress.
//
//   ACCEPTED                      nothing to do, planRequest() asks the engine for the next block
//   DUPLICATE, REJECTED, PAUSED   unit not stored, the engine decides what comes next
//   READY_FOR_TRIAL               stop reading. A_STATUS stays "in progress" until the image is
//                                 installed
//   FAILED                        stop reading, A_STATUS = failed, wait for a new package
void submitUnit(uint16_t block, const uint8_t unit[])
{
  FotaStatus before = Fota_GetStatus(&fotaWork);
  bool isManifest = (block == before.manifestBlock);
  uint32_t startMs = millis();
  FotaResult res = Fota_SubmitUnit(&fotaWork, block, unit, UNIT_BYTES);
  uint32_t tookMs = millis() - startMs;
  FotaStatus s = Fota_GetStatus(&fotaWork);
  bool pageWritten = !isManifest && s.committedPages > before.committedPages;

  if (isManifest) manifestRefresh = false;
  if (isManifest) manifestVerifyMs = tookMs;
  else if (tookMs > slowestSubmitMs) slowestSubmitMs = tookMs;

  printExtractedUnit(block, unit, s, isManifest);
  bool unitStored = !isManifest && (res.code == FOTA_RESULT_ACCEPTED || res.code == FOTA_RESULT_READY_FOR_TRIAL
                                    || (res.code == FOTA_RESULT_FAILED && res.reason == FOTA_REASON_IMAGE_HASH));
  if (unitStored) printRunningImageHash(s);
  if (unitStored || (!isManifest && res.reason == FOTA_REASON_FLASH_ERROR)) printFlashAndCheckpoint(s, res, pageWritten, tookMs);

  Log.print("      engine: "); Log.print(Fota_ResultText(res.code));
  if (res.reason != FOTA_REASON_NONE) { Log.print(" "); Log.print(Fota_ReasonText(res.reason)); }
  if (unitStored)
  {
    uint16_t unitNumber = (uint16_t)((block - firstFirmwareBlockOf(s)) / 2u + 1u);   // counted from 1
    uint16_t inRam = (uint16_t)(s.unitsStored - s.committedPages * FOTA_UNITS_PER_PAGE);
    if (pageWritten)
    {
      Log.print(", unit "); Log.print(unitNumber); Log.print(" completed page "); Log.print(s.committedPages);
      Log.print(" -> WRITTEN TO FLASH ("); Log.print(tookMs); Log.print(" ms)");
    }
    else
    {
      Log.print(", unit "); Log.print(unitNumber); Log.print(" in RAM page buffer (");
      Log.print(inRam); Log.print("/"); Log.print(FOTA_UNITS_PER_PAGE); Log.print(")");
    }
    Log.print(" | flash "); Log.print(s.committedPages); Log.print("/"); Log.print(s.totalPages);
    Log.print(" pages | ");
    Log.print(s.unitCount ? (uint32_t)s.unitsStored * PERCENT_FULL / s.unitCount : 0); Log.print("%, ");
    Log.print(s.unitCount - s.unitsStored); Log.print(" units left");
  }
  else if (!isManifest)
  {
    Log.print(" ("); Log.print(tookMs); Log.print(" ms), state "); Log.print(Fota_StateText(s.state));
  }
  if (res.mayRequest)
  {
    Log.print(" | next "); Log.print(res.nextKind == FOTA_NEXT_MANIFEST ? "manifest block " : "block ");
    Log.print(res.nextBlock);
  }
  Log.println();

  if (isManifest && res.code == FOTA_RESULT_ACCEPTED)
  {
    Log.print("      manifest OK: revision "); Log.print(s.firmwareRevision);
    Log.print(", security "); Log.print(s.securityVersion);
    Log.print(", "); Log.print(s.unitCount); Log.print(" units = "); Log.print(s.totalPages);
    Log.print(" pages, check incl. ECDSA "); Log.print(tookMs); Log.println(" ms");
    if (s.unitsStored == 0)
    {
      Log.print("      fresh start: nothing of this image in flash yet -> first is unit 1 (block ");
      Log.print(res.nextBlock); Log.println(")");
    }
    else
    {
      Log.print("      continue: "); Log.print(s.unitsStored); Log.print(" units (");
      Log.print(s.committedPages); Log.print(" pages) already in flash -> next is unit ");
      Log.print(s.unitsStored + 1); Log.print(" (block "); Log.print(res.nextBlock); Log.println(")");
    }
    if (fotaStartRtcMs == 0) fotaStartRtcMs = rtcNowMs();   // resume after reset: start here
    unitsAtStart = s.unitsStored;
  }
  else if (isManifest && res.code == FOTA_RESULT_READY_FOR_TRIAL)
  {
    Log.println("      same signed release is already complete and verified in flash: nothing to download");
  }
  if (!isManifest && res.code == FOTA_RESULT_ACCEPTED
      && (s.unitsStored % PROGRESS_EVERY_UNITS) == 0) printProgress(s);

  if (res.code == FOTA_RESULT_READY_FOR_TRIAL)
  {
    fotaActive = false;              // in-progress stays set until the image is installed
    printProgress(s);
    printSummary("IMAGE COMPLETE AND VERIFIED: READY FOR TRIAL BOOT");
  }
  else if (res.code == FOTA_RESULT_FAILED)
  {
    fotaActive = false;
    statusInProgress = false;
    statusFailed = true;
    halfValid = false;
    printSummary("UPDATE FAILED");
  }
}

// Device B refused the read.
//   NO_PACKAGE     normal: Device B is receiving a new file. Pause until Package Ready is set.
//   other reasons  Device A asked for a wrong block (a bug here), so the update fails. This is
//                  only in RAM: after a reset the engine continues from its checkpoint.
void handleReject(uint8_t reason)
{
  rejectsFromB++;
  halfValid = false;
  if (reason == REJECT_NO_PACKAGE)
  {
    Log.println("      Device B has no package: FOTA paused until Package Ready");
    packageReady = false;
    return;
  }
  // OUT_OF_FILE / ODD_INDEX / CROSSES_REGION: Device A asked for a wrong block
  Log.print("      Device B rejected the read, reason "); Log.print(reason); Log.println(": update failed");
  fotaActive = false;
  statusInProgress = false;
  statusFailed = true;
}

// Read Device B's status byte. Returns true if a new package was announced.
//
//   bit 0      New Firmware Available
//   bit 1      Package Ready (0 = no package: FOTA reads pause)
//   bits 2..7  package number 0..63, +1 for every package stored
//   Example: 0x97 = number 37, ready, new
//
// New package = the flag goes 0 -> 1, or the package number changes (this
// catches a replacement while the flag is still set). Only a CHANGE counts, so a flag that
// stays 1 does not start the update again in every cycle.
//
// Then: read the manifest next (manifestRefresh), drop a kept half, start an update if none is
// running. loop() does not use the file bytes of this answer, because they may already belong
// to the new package.
bool handleBStatus(size_t fixedBytes)
{
  if (responseLength <= fixedBytes) return false;      // 0-byte app payload: keep last status
  uint8_t b = responsePacket[fixedBytes];
  bool newFw = (b & B_STATUS_NEW_FW_AVAILABLE) != 0;
  bool wasReady = packageReady;
  bool hadStatus = haveBStatus;                        // false for the first response after a reset
  packageReady = (b & B_STATUS_PACKAGE_READY) != 0;
  uint8_t seq = (uint8_t)((b & B_STATUS_PACKAGE_SEQ_MASK) >> B_STATUS_PACKAGE_SEQ_SHIFT);
  bool rising = newFw && !lastNewFw;
  bool seqChanged = packageReady && haveSeq && seq != lastSeq;
  lastNewFw = newFw;
  if (packageReady) { lastSeq = seq; haveSeq = true; }
  haveBStatus = true;
  if (packageReady && !wasReady && fotaActive && hadStatus) Log.println("      Package Ready again: FOTA continues");
  if (!rising && !seqChanged) return false;

  FotaStatus s = Fota_GetStatus(&fotaWork);
  Log.print("      NEW FIRMWARE AVAILABLE (");
  Log.print(rising ? "flag set" : "package number changed"); Log.print(", package #"); Log.print(seq);
  Log.print("): reading the slot "); Log.print(s.targetSlot ? "B" : "A");
  Log.print(" manifest (block "); Log.print(s.manifestBlock); Log.println(")");
  manifestRefresh = true;
  halfValid = false;
  if (!fotaActive)
  {
    fotaActive = true;
    statusInProgress = true;
    statusFailed = false;
    totalMisses = 0;
    fotaRequests = 0;
    rejectsFromB = 0;
    slowestSubmitMs = 0;
    badResponses = 0;
    manifestVerifyMs = 0;
    fotaStartRtcMs = rtcNowMs();
    unitsAtStart = Fota_GetStatus(&fotaWork).unitsStored;
  }
  return true;
}

// Called once in setup(): a reset clears our RAM variables, so set them again from the engine,
// which has read its checkpoint from flash.
//
//   engine state      A_STATUS      FOTA reads
//   IDLE              0 idle        no, wait for new firmware
//   MANIFEST_NEEDED   1 progress    yes: manifest first, then continue the download
//   READY_FOR_TRIAL   1 progress    no, the image is complete
//   FAILED            2 failed      no, wait for a new package
void statusFromEngine(const char *when)
{
  FotaStatus s = Fota_GetStatus(&fotaWork);
  Log.print("FOTA engine at "); Log.print(when); Log.print(": "); Log.print(Fota_StateText(s.state));
  Log.print(", running slot "); Log.print(s.runningSlot ? "B" : "A");
  Log.print(", target slot "); Log.print(s.targetSlot ? "B" : "A");
  if (s.state != FOTA_STATE_IDLE)
  {
    Log.print(", committed pages "); Log.print(s.committedPages); Log.print("/"); Log.print(s.totalPages);
    Log.print(", revision "); Log.print(s.firmwareRevision);
  }
  if (s.reason != FOTA_REASON_NONE) { Log.print(", reason "); Log.print(Fota_ReasonText(s.reason)); }
  Log.println();

  statusInProgress = (s.state == FOTA_STATE_MANIFEST_NEEDED || s.state == FOTA_STATE_FIRMWARE_NEEDED
                      || s.state == FOTA_STATE_PAUSED || s.state == FOTA_STATE_READY_FOR_TRIAL);
  statusFailed = (s.state == FOTA_STATE_FAILED);
  fotaActive = (s.state == FOTA_STATE_MANIFEST_NEEDED || s.state == FOTA_STATE_FIRMWARE_NEEDED
                || s.state == FOTA_STATE_PAUSED);
  if (s.state == FOTA_STATE_MANIFEST_NEEDED)
  {
    uint32_t safeUnits = (uint32_t)s.committedPages * FOTA_UNITS_PER_PAGE;
    Log.print("RESUME AFTER RESET: "); Log.print(s.committedPages); Log.print(" of "); Log.print(s.totalPages);
    Log.print(" pages ("); Log.print(safeUnits); Log.print(" of "); Log.print(s.unitCount);
    Log.println(" units) are safe in flash.");
    Log.print("   Units received after the last page write were only in RAM and are lost (at most ");
    Log.print(FOTA_UNITS_PER_PAGE); Log.println(" units = 1 page).");
    Log.print("   Next: read the manifest again, then continue with unit "); Log.print(safeUnits + 1);
    Log.print(" (block "); Log.print(s.manifestBlock + 2 + 2 * safeUnits); Log.println(").");
  }
  else if (fotaActive) Log.println("    update in progress: resuming (manifest first)");
}

// Test only: erase both checkpoint journal pages (the engine then starts from IDLE)
void eraseCheckpointsForTest()
{
  for (uint32_t page = 0; page < FOTA_JOURNAL_PAGES; page++)
  {
    flashDriverErasePage(FOTA_JOURNAL_ADDR + page * FOTA_FLASH_PAGE_BYTES);
  }
  Log.println("START_FRESH_AT_BOOT: FOTA checkpoints erased");
}

// ================================================================ log

// Message type as text
const char *typeName(uint8_t type)
{
  switch (type)
  {
    case TYPE_APP_REQ:      return "APP_REQ";
    case TYPE_FOTA_REQ_64:  return "REQ_64";
    case TYPE_FOTA_REQ_128: return "REQ_128";
    case TYPE_APP_RSP:      return "APP_RSP";
    case TYPE_FOTA_RSP_64:  return "RSP_64";
    case TYPE_FOTA_RSP_128: return "RSP_128";
    case TYPE_FOTA_REJECT:  return "REJECT";
  }
  return "?";
}

// Log lines for one exchange: the request, and the answer or the error
void printExchange(const RequestPlan &plan, ExchangeResult r, float rssi, float snr, int16_t code)
{
  bool fota = plan.type != TYPE_APP_REQ;
  bool ok = (r == EXCHANGE_OK) && responseLength >= APP_FIXED_BYTES;
  // App-only cycles are printed every APP_LOG_EVERY_CYCLES, but all cycles while an update runs
  if (!fota && ok && !fotaActive && ((cycleNumber - 1) % APP_LOG_EVERY_CYCLES) != 0 && cycleNumber > 3) return;

  Log.println();                                   // blank line before every exchange
  Log.print("#"); Log.print(cycleNumber); Log.print("  A->B  "); Log.print(typeName(plan.type));
  if (fota)
  {
    Log.print("  block "); Log.print(plan.block); Log.print(" (");
    printBlockMeaning(plan.block, plan.type == TYPE_FOTA_REQ_64);
    Log.print(")");
  }
  Log.print("   A_STATUS ");
  Log.println(statusInProgress ? "IN_PROGRESS" : statusFailed ? "FAILED" : "idle");

  Log.print("      B->A  ");
  if (r == EXCHANGE_NO_REPLY)            { Log.print("no response (same request again next cycle)"); }
  else if (r == EXCHANGE_SEND_FAILED)    { Log.print("REQUEST NOT SENT, radio code "); Log.print(code); }
  else if (r == EXCHANGE_RECEIVE_FAILED) { Log.print("damaged response, radio code "); Log.print(code); Log.print(" (same request again next cycle)"); }
  else
  {
    uint8_t type = responsePacket[POS_TYPE];
    Log.print(typeName(type)); Log.print("  "); Log.print(responseLength); Log.print(" B");
    if (type == TYPE_FOTA_RSP_64)  Log.print(" (64 file bytes)");
    if (type == TYPE_FOTA_RSP_128) Log.print(" (128 file bytes)");
    if (type == TYPE_FOTA_REJECT)  { Log.print(" (reason "); Log.print(responsePacket[POS_REJECT_REASON]); Log.print(")"); }
    Log.print(" | RSSI "); Log.print(rssi, 0); Log.print(" SNR "); Log.print(snr, 1);
  }
  Log.println();
  RadioDiagnostics d = lastRadioDiagnostics();
  if (r != EXCHANGE_OK && d.valid)
  {
    Log.print("      radio: IRQ "); Log.print(d.irqFired ? "fired" : "NOT fired (RTC guard wake)");
    Log.print(", IRQ flags 0x"); Log.print(d.irqFlags, HEX);
    Log.print(", standby after timeout "); Log.print(d.standbyResult);
    Log.print(", waited "); Log.print(d.waitMs); Log.println(" ms");
  }
  if (fota && missesInARow == MISSES_BEFORE_BACKOFF)
  {
    Log.println("      30 lost FOTA responses in a row: one FOTA request every 6th cycle from now");
  }
}

// First firmware block of the target slot (manifest block + 2)
uint16_t firstFirmwareBlockOf(const FotaStatus &s)
{
  return (uint16_t)(s.manifestBlock + 2u);
}

// "manifest", "manifest, 1st half", "unit 401/510", "unit 401/510, 2nd half" (units from 1)
void printBlockMeaning(uint16_t block, bool half)
{
  FotaStatus s = Fota_GetStatus(&fotaWork);
  uint16_t first = firstFirmwareBlockOf(s);
  if (block == s.manifestBlock || block == s.manifestBlock + 1)
  {
    Log.print("manifest");
  }
  else if (block >= first)
  {
    Log.print("unit "); Log.print((block - first) / 2 + 1);
    if (s.unitCount) { Log.print("/"); Log.print(s.unitCount); }
  }
  else
  {
    Log.print("not this slot");
  }
  if (half) Log.print((block % 2) == 0 ? ", 1st half" : ", 2nd half");
}

// One line with the download progress
void printProgress(const FotaStatus &s)
{
  uint32_t seconds = (uint32_t)((rtcNowMs() - fotaStartRtcMs) / 1000);
  Log.print("      progress "); Log.print(s.unitsStored); Log.print("/"); Log.print(s.unitCount);
  Log.print(" units ("); Log.print(s.unitCount ? (uint32_t)s.unitsStored * PERCENT_FULL / s.unitCount : 0);
  Log.print("%), pages "); Log.print(s.committedPages); Log.print("/"); Log.print(s.totalPages);
  Log.print(", "); Log.print(seconds); Log.print(" s, lost responses "); Log.print(totalMisses);
  Log.print(", late cycles "); Log.println(overrunCount);
}

// Summary at the end of an update
void printSummary(const char *verdict)
{
  FotaStatus s = Fota_GetStatus(&fotaWork);
  Log.println("================================================================");
  Log.println(verdict);
  if (s.reason != FOTA_REASON_NONE) { Log.print("reason: "); Log.println(Fota_ReasonText(s.reason)); }
  // Engine checkpoint: after a rejected manifest this is the KEPT earlier image, not the rejected one
  Log.print("engine checkpoint: target slot "); Log.print(s.targetSlot ? "B" : "A");
  Log.print(", revision "); Log.print(s.firmwareRevision);
  Log.print(", units "); Log.print(s.unitsStored); Log.print("/"); Log.print(s.unitCount);
  Log.print(", pages "); Log.print(s.committedPages); Log.print("/"); Log.println(s.totalPages);
  Log.print("this attempt: ");
  if (fotaStartRtcMs != 0)
  {
    Log.print(s.unitsStored >= unitsAtStart ? s.unitsStored - unitsAtStart : 0);
    Log.print(" units in "); Log.print((uint32_t)((rtcNowMs() - fotaStartRtcMs) / 1000)); Log.print(" s, ");
  }
  Log.print("FOTA requests "); Log.print(fotaRequests);
  Log.print(", lost responses "); Log.print(totalMisses);
  Log.print(", bad responses "); Log.print(badResponses);
  Log.print(", B rejects "); Log.println(rejectsFromB);
  Log.print("manifest check (incl. ECDSA) "); Log.print(manifestVerifyMs);
  Log.print(" ms, slowest unit submit (page commit) "); Log.print(slowestSubmitMs);
  Log.print(" ms, late cycles "); Log.println(overrunCount);
  Log.println("================================================================");
}

// Why did the chip restart? (RCC->CSR flags; NRST-PIN is set with almost every reset,
// the flag next to it tells the cause). Flags are cleared after reading.
void printResetCause()
{
  uint32_t csr = RCC->CSR;
  Log.print("Reset cause:");
  if (csr & RCC_CSR_BORRSTF)  Log.print(" POWER-ON/BROWN-OUT");
  if (csr & RCC_CSR_SFTRSTF)  Log.print(" SOFTWARE");
  if (csr & RCC_CSR_IWDGRSTF) Log.print(" IWDG");
  if (csr & RCC_CSR_WWDGRSTF) Log.print(" WWDG");
  if (csr & RCC_CSR_LPWRRSTF) Log.print(" LOW-POWER");
  if (csr & RCC_CSR_OBLRSTF)  Log.print(" OPTION-BYTES");
  if (csr & RCC_CSR_PINRSTF)  Log.print(" NRST-PIN");
  Log.print(" (RCC_CSR 0x"); Log.print(csr, HEX); Log.println(")");
  RCC->CSR |= RCC_CSR_RMVF;
}

// ================================================================ helpers

// Turn off the LED on PA15
void ourTestPcbOnly_turnOffLedOnPA15()
{
  if (!OUR_TEST_PCB_HAS_LED_ON_PA15) return;
  pinMode(OUR_TEST_PCB_LED_PIN, OUTPUT);
  digitalWrite(OUR_TEST_PCB_LED_PIN, LOW);
}

// Start the serial log (nothing is started when LOG_ENABLED = false)
void startLog()
{
  if (!LOG_ENABLED) return;
  Serial.setRx(LOG_RX_PIN);
  Serial.setTx(LOG_TX_PIN);
  Serial.begin(BAUD_RATE);
  delay(SERIAL_START_DELAY_MS);
}

// Running slot from the vector table address set by the jump stub
bool findSlots()
{
  uint32_t vtor = SCB->VTOR;
  Log.print("Running from slot: ");
  if (vtor == FOTA_SLOT_A_ADDR)      Log.print("A, new image goes to slot B");
  else if (vtor == FOTA_SLOT_B_ADDR) Log.print("B, new image goes to slot A");
  else                               Log.print("UNKNOWN");
  Log.print(" (VTOR 0x"); Log.print(vtor, HEX); Log.println(")");
  return (vtor == FOTA_SLOT_A_ADDR) || (vtor == FOTA_SLOT_B_ADDR);
}

// Log: which part of the package this unit is, and its first bytes
void printExtractedUnit(uint16_t block, const uint8_t unit[], const FotaStatus &s, bool isManifest)
{
  if (!LOG_ENABLED) return;
  Log.print("      extracted:  ");
  if (isManifest) { Log.print("manifest of slot "); Log.print(s.targetSlot ? "B" : "A"); }
  else            { Log.print("unit "); Log.print((block - firstFirmwareBlockOf(s)) / 2 + 1); }
  Log.print(" = blocks "); Log.print(block); Log.print(" + "); Log.print(block + 1);
  Log.print(", 128 bytes: "); printHex(unit, 8); Log.println("...");
}

// Log: SHA-256 of all units received so far. It is finished on a copy, so the running hash of
// the engine is not changed. After the last unit the engine has already finished it.
void printRunningImageHash(const FotaStatus &s)
{
  if (!LOG_ENABLED) return;
  uint8_t hash[32];
  FotaSha256 copy = fotaWork.imageHash;
  if (s.committedPages < s.totalPages)
  {
    fotaSha256Finish(&copy, hash);
  }
  else
  {
    for (size_t i = 0; i < sizeof(hash); i++) hash[i] = (uint8_t)(copy.state[i / 4] >> (24 - 8 * (i % 4)));
  }
  Log.print("      SHA-256:    units 1.."); Log.print(s.unitsStored); Log.print(" = ");
  printHex(hash, sizeof(hash)); Log.println();
}

// Log: page write, compare with the manifest (only after the last page) and checkpoint
void printFlashAndCheckpoint(const FotaStatus &s, const FotaResult &res, bool pageWritten, uint32_t tookMs)
{
  if (!LOG_ENABLED) return;
  if (res.reason == FOTA_REASON_FLASH_ERROR)
  {
    Log.println("      flash:      page or checkpoint could NOT be written");
    return;
  }
  if (!pageWritten)
  {
    Log.println("      flash:      no write, the page in RAM is not full");
    Log.println("      checkpoint: not saved, only after a page write");
    return;
  }
  uint32_t pageAddress = (s.targetSlot ? FOTA_SLOT_B_ADDR : FOTA_SLOT_A_ADDR)
                       + (uint32_t)(s.committedPages - 1) * FOTA_FLASH_PAGE_BYTES;
  Log.print("      flash:      page "); Log.print(s.committedPages); Log.print(" at 0x0"); Log.print(pageAddress, HEX);
  Log.println(" erased, written, read back: OK");
  if (s.committedPages == s.totalPages)
  {
    Log.print("      manifest:   SHA-256     = ");
    printHex(&fotaWork.manifest[FOTA_MANIFEST_POS_SHA256], 32);
    Log.println(res.reason == FOTA_REASON_IMAGE_HASH ? "-> DIFFERENT" : "-> SAME");
  }
  Log.print("      checkpoint: saved, pages done "); Log.print(s.committedPages); Log.print(" + SHA-256 state");
  if (res.code == FOTA_RESULT_READY_FOR_TRIAL) Log.print(", image COMPLETE");
  if (res.code == FOTA_RESULT_FAILED)          Log.print(", image FAILED");
  Log.print(", record number ");
  Log.print(fotaWork.journalSeq); Log.print(", flash and checkpoint together "); Log.print(tookMs); Log.println(" ms");
}

// Current measurement only: SHA-256 over MEASURE_HASH_BYTES of the running slot in one go
void measureWholeImageHash()
{
  uint32_t slotAddress = Fota_GetStatus(&fotaWork).runningSlot ? FOTA_SLOT_B_ADDR : FOTA_SLOT_A_ADDR;
  uint8_t chunk[BLOCK_BYTES];
  uint8_t hash[32];
  FotaSha256 sha;
  uint32_t startMs = millis();
  fotaSha256Start(&sha);
  for (uint32_t done = 0; done < MEASURE_HASH_BYTES; done += BLOCK_BYTES)
  {
    fotaPlatformRead(slotAddress + done, chunk, BLOCK_BYTES);
    fotaSha256Add(&sha, chunk, BLOCK_BYTES);
  }
  fotaSha256Finish(&sha, hash);
  uint32_t tookMs = millis() - startMs;
  Log.print("MEASURE: SHA-256 over "); Log.print(MEASURE_HASH_BYTES); Log.print(" bytes in one go: ");
  Log.print(tookMs); Log.print(" ms (first bytes "); printHex(hash, 4); Log.println(")");
}

// After the first good answer: how long the CPU needs from "request sent" to "receiver on".
// This must be shorter than the time Device B waits before it answers.
void printReceiverStartTimeOnce()
{
  static bool printed = false;
  RadioDiagnostics d = lastRadioDiagnostics();
  if (printed || !d.valid) return;
  printed = true;
  Log.print("      radio: receiver on "); Log.print(d.receiverStartUs); Log.println(" us after the request was sent");
}

// Bytes as hex text: 0A 1B 2C ...
void printHex(const uint8_t bytes[], size_t count)
{
  for (size_t i = 0; i < count; i++)
  {
    if (bytes[i] < 0x10) Log.print('0');
    Log.print(bytes[i], HEX);
    Log.print(' ');
  }
}

// Chip state during the last sleep: clock and low-power settings
void printSleepDiagnostics()
{
  SleepDiagnostics d = lastSleepDiagnostics();
  if (!d.valid) return;
  Log.print("Sleep diag: clk "); Log.print(d.sysClkHz);
  Log.print(" Hz | LP regulator "); Log.print(d.lpRegulator ? "ON" : "OFF");
  Log.print(" | HSI "); Log.print(d.hsiOn ? "ON" : "off");
  Log.print(" | HSE "); Log.print(d.hseOn ? "ON" : "off");
  Log.print(" | PLL "); Log.print(d.pllOn ? "ON" : "off");
  Log.print(" | flash PD "); Log.print(d.flashPowerDown ? "on" : "OFF");
  Log.print(" | DBGMCU_CR 0x"); Log.println(d.dbgmcuCr, HEX);
}

// Put the radio to sleep after each exchange
void putRadioToSleep()
{
  int16_t result = sleepRadio();
  if (result != RADIO_OK)
  {
    Log.print("radio.sleep failed, code "); Log.println(result);
  }
}

// Wait until the next cycle starts, on a fixed RTC schedule (sleeps in low-power mode).
//   - The RTC is used because millis() stops during sleep.
//   - Next time = old time + period (not "now" + period), so the cycle time does not drift.
//   - If the work took longer than one period: count a late cycle, start a new schedule from now.
void waitForNextCycle()
{
  uint64_t nowMs = rtcNowMs();
  if ((IDLE_MODE == IDLE_LP_SLEEP_1MHZ) && (nowMs + MIN_SLEEP_MS < nextCycleTimeMs))
  {
    lowPowerSleepUntil(nextCycleTimeMs, nullptr);
  }
  uint32_t maxWaitMs   = (IDLE_MODE == IDLE_BUSY_WAIT) ? CYCLE_PERIOD_MS : EARLY_WAKE_MAX_WAIT_MS;
  uint32_t waitStartMs = millis();
  while ((rtcNowMs() < nextCycleTimeMs) && (millis() - waitStartMs < maxWaitMs))
  {
  }
  nowMs = rtcNowMs();
  nextCycleTimeMs += CYCLE_PERIOD_MS;
  if (nextCycleTimeMs <= nowMs)
  {
    overrunCount++;
    nextCycleTimeMs = nowMs + CYCLE_PERIOD_MS;
  }
}