// =====================================================================================
// DeviceA_ProtocolTest  -  bench tester for Device B v4 (protocol v1), runs on Device A
// (Wio-E5 / STM32WLE5 custom PCB "LoraCare V1.0", Arduino IDE, STM32duino + RadioLib 8.x)
//
// NOT the Device A application. It plays Device A to test Device B before the real
// Device A code (step 5) exists. No flash writes, no FOTA engine, no low-power cycle.
//
// Part 1 - protocol checks (spec section 9 examples, read rules, ignored packets):
//          each line prints PASS or FAIL.
// Part 2 - download test: reads the slot B manifest as 2 x 64 bytes, then every slot B
//          firmware unit (count from the manifest), alternating one 128-byte read and two
//          64-byte reads, hashes the image with SHA-256 and compares it with the manifest.
//          Checks that every response ends within 100 ms of the end of the request.
//          On a lost response it retries; on NO_PACKAGE it pauses (APP_REQ only) until
//          Device B reports Package Ready again (try command 'u', then 'n', on Device B).
//
// Before starting: type 'n' in the Device B Serial Monitor so the package is "new".
// Build: normal sketch (no bootloader). Log: LPUART1 TX on PA2 at 115200 baud.
// Files: lfota_protocol.h (same copy as Device B), radio_link.*, low_power.*, sha256.*
//        (radio_link, low_power and sha256 copied unchanged from DeviceA_OTA).
// =====================================================================================
#include <string.h>
#include "lfota_protocol.h"
#include "radio_link.h"
#include "sha256.h"

// ---- Settings ----
const uint32_t BAUD_RATE             = 115200;
const uint32_t SERIAL_START_DELAY_MS = 1000;
const uint32_t LOG_TX_PIN            = PA2;    // LPUART1 TX -> TTL converter
const uint32_t LOG_RX_PIN            = PA3;    // not wired, selects LPUART1
const uint32_t LED_PIN               = PA15;   // our test PCB: LED lit after reset
const uint32_t EXCHANGE_INTERVAL_MS  = 200;    // time between requests (bench)
const uint32_t RX_WAIT_EXTRA_MS      = 150;    // RadioLib receive timeout = window + extra,
                                               // so a late response is caught and reported
const uint32_t MAX_RETRIES           = 10;     // lost responses in a row before giving up
const uint32_t PROGRESS_EVERY_UNITS  = 50;     // progress line every N units
const uint8_t  A_STATUS_TEST         = A_STATUS_FOTA_IN_PROGRESS;   // sent during the tests

// ---- Manifest fields needed here (V1.19 Section 4.1) ----
const size_t   MANIFEST_POS_FORMAT     = 0;
const size_t   MANIFEST_POS_COUNT      = 7;
const size_t   MANIFEST_POS_EXEC_ADDR  = 9;
const size_t   MANIFEST_POS_SHA256     = 13;
const uint8_t  MANIFEST_FORMAT         = 0x02;
const uint32_t SLOT_A_EXEC_ADDR        = 0x0800D000;
const uint32_t SLOT_B_EXEC_ADDR        = 0x08026000;
const uint16_t MAX_UNITS               = 800;

// ---- Buffers ----
uint8_t requestPacket[REQUEST_MAX_BYTES + 4];      // +4: room for deliberately bad packets
uint8_t responsePacket[RESPONSE_MAX_BYTES + 16];   // +16: shows an oversized response
size_t  responseLength = 0;

// ---- Results ----
uint32_t testsPassed = 0;
uint32_t testsFailed = 0;
uint32_t worstResponseEndMs = 0;    // slowest response, end of request -> response received
uint32_t lateResponses = 0;         // over 100 ms

// ================================================================ helpers

void printHex(const uint8_t bytes[], size_t count)
{
  for (size_t i = 0; i < count; i++)
  {
    if (bytes[i] < 0x10) Serial.print('0');
    Serial.print(bytes[i], HEX);
    Serial.print(' ');
  }
}

uint32_t readUint32(const uint8_t bytes[], size_t position)
{
  return (uint32_t)bytes[position] | ((uint32_t)bytes[position + 1] << 8)
       | ((uint32_t)bytes[position + 2] << 16) | ((uint32_t)bytes[position + 3] << 24);
}

void result(bool ok, const char *name)
{
  if (ok) testsPassed++; else testsFailed++;
  Serial.print(ok ? "PASS  " : "FAIL  ");
  Serial.println(name);
}

// Send requestPacket[0..length-1] and wait for one response.
// Returns true if a response arrived (in responsePacket / responseLength).
bool exchange(size_t length, uint32_t windowMs)
{
  float rssi = 0, snr = 0;
  int16_t code = RADIO_OK;
  delay(EXCHANGE_INTERVAL_MS);
  uint32_t startMs = millis();
  ExchangeResult r = sendAndWaitForReply(requestPacket, length, responsePacket,
                                         sizeof(responsePacket), responseLength,
                                         windowMs + RX_WAIT_EXTRA_MS, rssi, snr, code);
  uint32_t totalMs = millis() - startMs;
  if (r != EXCHANGE_OK)
  {
    responseLength = 0;
    if (r == EXCHANGE_SEND_FAILED || r == EXCHANGE_RECEIVE_FAILED)
    {
      Serial.print("      (radio: "); Serial.print(r == EXCHANGE_SEND_FAILED ? "send" : "receive");
      Serial.print(" failed, code "); Serial.print(code); Serial.println(")");
    }
    return false;
  }
  // Rough "end of request -> response received" time: total minus request airtime
  // (request airtime at SF5/BW125: ~16.7 ms for 18 B, ~18 ms for 20 B; we use 18 ms)
  const uint32_t REQUEST_AIRTIME_MS = 18;
  uint32_t responseEndMs = (totalMs > REQUEST_AIRTIME_MS) ? totalMs - REQUEST_AIRTIME_MS : 0;
  if (responseEndMs > worstResponseEndMs) worstResponseEndMs = responseEndMs;
  if (responseEndMs > windowMs)
  {
    lateResponses++;
    Serial.print("      WARNING: response ended ~"); Serial.print(responseEndMs);
    Serial.print(" ms after the request (limit "); Serial.print(windowMs); Serial.println(" ms)");
  }
  return true;
}

// Build a request. appBytes = application payload length (first byte = A_STATUS).
size_t buildAppRequest(uint8_t aStatus, size_t appBytes)
{
  requestPacket[0] = VERSION_DEVICE_BYTE;
  requestPacket[1] = TYPE_APP_REQ;
  for (size_t i = 0; i < appBytes; i++) requestPacket[APP_FIXED_BYTES + i] = (i == 0) ? aStatus : (uint8_t)(0xA0 + i);
  return APP_FIXED_BYTES + appBytes;
}

size_t buildFotaRequest(uint8_t type, uint16_t block, uint8_t aStatus, size_t appBytes)
{
  requestPacket[0] = VERSION_DEVICE_BYTE;
  requestPacket[1] = type;
  writeUint16(requestPacket, POS_BLOCK_INDEX, block);
  for (size_t i = 0; i < appBytes; i++) requestPacket[FOTA_REQ_FIXED_BYTES + i] = (i == 0) ? aStatus : (uint8_t)(0xA0 + i);
  return FOTA_REQ_FIXED_BYTES + appBytes;
}

// B_STATUS of the last response (first app byte after the fixed part), or -1 if absent
int bStatusOf(size_t fixedBytes)
{
  if (responseLength <= fixedBytes) return -1;
  return responsePacket[fixedBytes];
}

// Response check: header 0x11, the expected type, a valid application length
bool responseIs(uint8_t type, size_t fixedBytes)
{
  if (responseLength < fixedBytes || responseLength - fixedBytes > APP_PAYLOAD_MAX_BYTES) return false;
  return responsePacket[0] == VERSION_DEVICE_BYTE && responsePacket[1] == type;
}

// One FOTA read with retries. Returns true and leaves the data at responsePacket[2..].
// rejectReason is set to the reason if Device B rejected the read (returns false then).
bool fotaRead(uint8_t type, uint16_t block, uint8_t &rejectReason)
{
  size_t fixed = (type == TYPE_FOTA_REQ_128) ? FOTA_RSP_128_FIXED_BYTES : FOTA_RSP_64_FIXED_BYTES;
  rejectReason = 0;
  for (uint32_t attempt = 0; attempt <= MAX_RETRIES; attempt++)
  {
    size_t len = buildFotaRequest(type, block, A_STATUS_TEST, 1);
    if (!exchange(len, A_RX_WINDOW_FOTA_MS))
    {
      Serial.print("      no response to block "); Serial.print(block);
      Serial.print(", retry "); Serial.println(attempt + 1);
      continue;
    }
    if (responseIs(TYPE_FOTA_REJECT, REJECT_FIXED_BYTES))
    {
      rejectReason = responsePacket[POS_REJECT_REASON];
      return false;
    }
    if (responseIs((uint8_t)(type | TYPE_RESPONSE_BIT), fixed)) return true;
    Serial.print("      unexpected response ("); Serial.print(responseLength);
    Serial.print(" bytes: "); printHex(responsePacket, responseLength < 8 ? responseLength : 8);
    Serial.println("...), retry");
  }
  return false;
}

// Wait (APP_REQ only) until Device B reports Package Ready again
void waitForPackageReady()
{
  Serial.println("      Device B has no package (NO_PACKAGE): pausing, APP_REQ only...");
  while (true)
  {
    size_t len = buildAppRequest(A_STATUS_TEST, 1);
    if (exchange(len, A_RX_WINDOW_APP_MS) && responseIs(TYPE_APP_RSP, APP_FIXED_BYTES))
    {
      int b = bStatusOf(APP_FIXED_BYTES);
      if (b >= 0 && (b & B_STATUS_PACKAGE_READY))
      {
        Serial.print("      Package Ready again (B_STATUS 0x"); Serial.print(b, HEX);
        Serial.println("), resuming");
        return;
      }
    }
  }
}

// ================================================================ part 1

void protocolChecks()
{
  Serial.println("---- PART 1: protocol checks ----");
  uint8_t reason = 0;
  size_t len;
  bool ok;

  // 1. APP_REQ (spec example 1)
  len = buildAppRequest(0x00, 3);
  ok = exchange(len, A_RX_WINDOW_APP_MS) && responseIs(TYPE_APP_RSP, APP_FIXED_BYTES);
  int b = bStatusOf(APP_FIXED_BYTES);
  result(ok && b >= 0 && (b & B_STATUS_PACKAGE_READY), "APP_REQ -> APP_RSP with Package Ready");
  bool newFwAtStart = ok && b >= 0 && (b & B_STATUS_NEW_FW_AVAILABLE);
  Serial.print("      B_STATUS 0x"); Serial.print(b, HEX);
  Serial.print(", response "); Serial.print(responseLength); Serial.println(" bytes");
  if (!newFwAtStart) Serial.println("      note: New Firmware Available is 0 - type 'n' on Device B first");

  // 2. 0-byte and 16-byte application payloads
  len = buildAppRequest(0x00, 0);
  result(exchange(len, A_RX_WINDOW_APP_MS) && responseIs(TYPE_APP_RSP, APP_FIXED_BYTES),
         "APP_REQ with 0-byte app payload answered");
  len = buildFotaRequest(TYPE_FOTA_REQ_128, SLOT_A_MANIFEST_BLOCK, A_STATUS_TEST, 16);
  result(exchange(len, A_RX_WINDOW_FOTA_MS) && responseIs(TYPE_FOTA_RSP_128, FOTA_RSP_128_FIXED_BYTES),
         "20-byte FOTA_REQ_128 (16-byte app payload) answered");

  // 3. Block 0: slot A manifest
  ok = fotaRead(TYPE_FOTA_REQ_128, SLOT_A_MANIFEST_BLOCK, reason);
  result(ok && responsePacket[POS_FILE_DATA + MANIFEST_POS_FORMAT] == MANIFEST_FORMAT
            && readUint32(responsePacket, POS_FILE_DATA + MANIFEST_POS_EXEC_ADDR) == SLOT_A_EXEC_ADDR,
         "block 0 = slot A manifest (format 0x02, exec 0x0800D000)");

  // 4. Block 1602 = slot B manifest, as 128 and as 2 x 64 (split manifest)
  uint8_t full[UNIT_BYTES];
  uint8_t split[UNIT_BYTES];
  bool okFull = fotaRead(TYPE_FOTA_REQ_128, SLOT_B_MANIFEST_BLOCK, reason);
  if (okFull) memcpy(full, &responsePacket[POS_FILE_DATA], UNIT_BYTES);
  bool okHalf1 = fotaRead(TYPE_FOTA_REQ_64, SLOT_B_MANIFEST_BLOCK, reason);
  if (okHalf1) memcpy(split, &responsePacket[POS_FILE_DATA], BLOCK_BYTES);
  bool okHalf2 = fotaRead(TYPE_FOTA_REQ_64, SLOT_B_MANIFEST_BLOCK + 1, reason);
  if (okHalf2) memcpy(&split[BLOCK_BYTES], &responsePacket[POS_FILE_DATA], BLOCK_BYTES);
  result(okFull && full[MANIFEST_POS_FORMAT] == MANIFEST_FORMAT
              && readUint32(full, MANIFEST_POS_EXEC_ADDR) == SLOT_B_EXEC_ADDR,
         "block 1602 = slot B manifest (exec 0x08026000)");
  result(okFull && okHalf1 && okHalf2 && memcmp(full, split, UNIT_BYTES) == 0,
         "slot B manifest: 2 x 64 bytes == 1 x 128 bytes");
  if (newFwAtStart)
  {
    int bs = bStatusOf(FOTA_RSP_64_FIXED_BYTES);
    result(bs >= 0 && (bs & B_STATUS_NEW_FW_AVAILABLE), "New Firmware Available still set after manifest reads");
  }

  // 5. Read rules
  ok = fotaRead(TYPE_FOTA_REQ_128, SLOT_B_FIRST_FW_BLOCK + 1, reason);
  result(!ok && reason == REJECT_ODD_INDEX, "128 at odd block 1605 -> FOTA_REJECT ODD_INDEX");
  ok = fotaRead(TYPE_FOTA_REQ_64, PACKAGE_BLOCKS, reason);
  result(!ok && reason == REJECT_OUT_OF_FILE, "64 at block 3204 -> FOTA_REJECT OUT_OF_FILE");
  ok = fotaRead(TYPE_FOTA_REQ_128, PACKAGE_BLOCKS, reason);
  result(!ok && reason == REJECT_OUT_OF_FILE, "128 at block 3204 -> FOTA_REJECT OUT_OF_FILE");
  ok = fotaRead(TYPE_FOTA_REQ_64, PACKAGE_BLOCKS - 1, reason);
  result(ok, "64 at block 3203 (last block of the file) served");
  // Block 3203 is the first non-manifest block read in this test, so Device B treats it
  // as the first firmware read (it does not know where the image ends) and clears the flag.
  if (newFwAtStart)
  {
    int bs = bStatusOf(FOTA_RSP_64_FIXED_BYTES);
    result(ok && bs >= 0 && !(bs & B_STATUS_NEW_FW_AVAILABLE),
           "New Firmware Available cleared in the response to the first non-manifest read");
  }

  // 6. Packets Device B must ignore (no response at all)
  len = buildAppRequest(0x00, 1); requestPacket[0] = 0x21;
  result(!exchange(len, A_RX_WINDOW_APP_MS), "wrong version byte 0x21 -> no response");
  len = buildAppRequest(0x00, 1); requestPacket[1] = 0x05;
  result(!exchange(len, A_RX_WINDOW_APP_MS), "unknown type 0x05 -> no response");
  len = buildAppRequest(0x00, 17);
  result(!exchange(len, A_RX_WINDOW_APP_MS), "17-byte app payload -> no response");
}

// ================================================================ part 2

void downloadTest()
{
  Serial.println("---- PART 2: slot B download (mixed 64/128, split manifest) ----");
  uint8_t reason = 0;
  uint8_t manifest[UNIT_BYTES];

  // Manifest as 2 x 64 bytes
  for (uint16_t half = 0; half < 2; half++)
  {
    while (!fotaRead(TYPE_FOTA_REQ_64, SLOT_B_MANIFEST_BLOCK + half, reason))
    {
      if (reason == REJECT_NO_PACKAGE) { waitForPackageReady(); continue; }
      result(false, "slot B manifest read");
      return;
    }
    memcpy(&manifest[half * BLOCK_BYTES], &responsePacket[POS_FILE_DATA], BLOCK_BYTES);
  }
  uint16_t count = readUint16(manifest, MANIFEST_POS_COUNT);
  Serial.print("      manifest: "); Serial.print(count); Serial.print(" units = ");
  Serial.print((uint32_t)count * UNIT_BYTES); Serial.print(" bytes, firmware blocks ");
  Serial.print(SLOT_B_FIRST_FW_BLOCK); Serial.print(".."); Serial.println(SLOT_B_FIRST_FW_BLOCK + 2 * count - 1);
  if (count < 1 || count > MAX_UNITS) { result(false, "manifest count 1..800"); return; }

  Sha256Calculation calc;
  sha256Start(calc);
  uint32_t startMs = millis();
  for (uint16_t unit = 0; unit < count; unit++)
  {
    uint16_t block = (uint16_t)(SLOT_B_FIRST_FW_BLOCK + 2 * unit);
    uint8_t data[UNIT_BYTES];
    bool useHalves = (unit % 2) == 1;                // odd units: two 64-byte reads
    uint16_t reads = useHalves ? 2 : 1;
    for (uint16_t part = 0; part < reads; part++)
    {
      uint8_t type = useHalves ? TYPE_FOTA_REQ_64 : TYPE_FOTA_REQ_128;
      size_t bytes = useHalves ? BLOCK_BYTES : UNIT_BYTES;
      while (!fotaRead(type, (uint16_t)(block + part), reason))
      {
        if (reason == REJECT_NO_PACKAGE) { waitForPackageReady(); continue; }
        Serial.print("      FAILED at block "); Serial.print(block + part);
        Serial.print(", reject reason "); Serial.println(reason);
        result(false, "slot B download");
        return;
      }
      memcpy(&data[part * BLOCK_BYTES], &responsePacket[POS_FILE_DATA], bytes);
    }
    sha256AddBytes(calc, data, UNIT_BYTES);
    if ((unit + 1) % PROGRESS_EVERY_UNITS == 0 || unit + 1 == count)
    {
      Serial.print("      "); Serial.print(unit + 1); Serial.print("/"); Serial.print(count);
      Serial.print(" units, "); Serial.print((millis() - startMs) / 1000); Serial.println(" s");
    }
  }
  uint8_t hash[SHA256_HASH_SIZE_BYTES];
  sha256Finish(calc, hash);
  Serial.print("      SHA-256 received: "); printHex(hash, 8); Serial.println("...");
  Serial.print("      SHA-256 manifest: "); printHex(&manifest[MANIFEST_POS_SHA256], 8); Serial.println("...");
  result(memcmp(hash, &manifest[MANIFEST_POS_SHA256], SHA256_HASH_SIZE_BYTES) == 0,
         "downloaded slot B image SHA-256 matches the manifest");

  // Tell Device B the "update" is over: both status bits 0 -> its monitor shows SUCCESS
  size_t len = buildAppRequest(0x00, 1);
  exchange(len, A_RX_WINDOW_APP_MS);
}

// ================================================================ setup / loop

void setup()
{
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.setRx(LOG_RX_PIN);
  Serial.setTx(LOG_TX_PIN);
  Serial.begin(BAUD_RATE);
  delay(SERIAL_START_DELAY_MS);
  Serial.println("================================================================");
  Serial.println("DeviceA_ProtocolTest - tests Device B v4 (protocol v1)");
  Serial.println("================================================================");

  int16_t code = startRadio(false);      // blocking radio calls, no CPU sleep
  if (code != RADIO_OK)
  {
    Serial.print("startRadio failed, code "); Serial.println(code);
    while (true) delay(1000);
  }
  protocolChecks();
  downloadTest();

  Serial.println("================================================================");
  Serial.print("RESULT: "); Serial.print(testsPassed); Serial.print(" passed, ");
  Serial.print(testsFailed); Serial.println(" failed");
  Serial.print("Slowest response: ~"); Serial.print(worstResponseEndMs);
  Serial.print(" ms after end of request; over the limit: "); Serial.println(lateResponses);
  Serial.println(testsFailed == 0 ? "ALL PASSED" : "SOME FAILED");
  Serial.println("================================================================");
}

void loop()
{
  delay(1000);
}
