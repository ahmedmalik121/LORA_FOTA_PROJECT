/* =====================================================================================
 * fota_engine.c  -  see fota_engine.h
 *
 * CHECKPOINT JOURNAL (0x0800C000, two 2 KiB pages)
 *   Each page holds 10 records of 200 bytes, written one after the other. A record is a
 *   complete snapshot, so the latest valid record alone describes the state:
 *     0   magic 0x4B434646 ("FFCK")   4  sequence number (u32, +1 per record)
 *     8   record version (2)          9  target slot (0 = A, 1 = B)
 *     10  staging state (NONE / STAGING / COMPLETE / FAILED)   11  reason
 *     12  committed pages (u16)       14 reserved
 *     16  16 bytes reserved for the boot state of the bootloader
 *     32  the 128-byte manifest of the staged image
 *     160 SHA-256 state (32 bytes) after the committed pages
 *     192 CRC-32 of bytes 0..191      196 4 zero bytes (pad to 25 double words)
 *   Power safety:
 *   - A record is valid only with the right magic, version and CRC, read without ECC
 *     error. A write cut by a power failure leaves an invalid record; the previous
 *     record is still there and still valid.
 *   - Records are only written into erased slots. When a page is full, the OTHER page
 *     is erased and used. The page that holds the latest valid record is never erased.
 *   - At start-up the valid record with the highest sequence number wins.
 *
 * PAGE COMMIT
 *   Units are kept in the RAM page buffer. When it holds 16 units (or the last unit of
 *   the image arrives) the flash page is erased, programmed, read back and compared;
 *   only then a record "committed pages + 1" is written. A power cut before that record
 *   is complete loses only this page: after reset the download resumes at
 *   first firmware block + 32 x committed pages.
 *
 * IMAGE HASH
 *   Every accepted unit is added to a running SHA-256, so no cycle has to hash the whole
 *   image. The read-back check proves that the flash page equals the hashed data. The state
 *   of the hash is saved in every record; after a reset the hash continues from there.
 * ===================================================================================== */
#include <string.h>
#include "fota_engine.h"
#include "fota_platform.h"
#include "fota_sha256.h"
#include <uECC.h>              /* micro-ecc library (micro-ecc-lfota) */
#include "ota_public_key.h"    /* OTA_PUBLIC_KEY[64], made by lfota.py keygen */

#define FOTA_WORK_MAGIC        0x464F5441u   /* "FOTA" */
#define RECORD_MAGIC           0x4B434646u   /* "FFCK" */
#define RECORD_VERSION         2u
#define RECORD_POS_MAGIC       0u
#define RECORD_POS_SEQ         4u
#define RECORD_POS_VERSION     8u
#define RECORD_POS_TARGET      9u
#define RECORD_POS_STATE       10u
#define RECORD_POS_REASON      11u
#define RECORD_POS_COMMITTED   12u
#define RECORD_POS_MANIFEST    32u
#define RECORD_POS_HASH        160u
#define RECORD_HASH_WORDS      8u
#define RECORD_POS_CRC         192u
#define RECORD_CRC_BYTES       192u

#define NO_JOURNAL             (-2)          /* no valid record anywhere */
#define PAGE_FULL              (-1)

#define READ_CHUNK_BYTES       64u           /* stack buffer for read-back checks */

/* Staging state stored in the journal */
enum { CK_NONE = 0, CK_STAGING = 1, CK_COMPLETE = 2, CK_FAILED = 3 };

/* ================================================================ small helpers */

static uint16_t readNumber16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
/* Read a 32-bit number, low byte first */
static uint32_t readNumber32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void storeNumber16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
/* Write a 32-bit number, low byte first */
static void storeNumber32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

/* CRC-32 of a journal record, to find damaged records */
static uint32_t calculateCrc32(const uint8_t *data, uint32_t length)
{
  uint32_t crc = 0xFFFFFFFFu;
  uint32_t i;
  int bit;
  for (i = 0; i < length; i++)
  {
    crc ^= data[i];
    for (bit = 0; bit < 8; bit++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

static uint32_t slotAddress(uint8_t slot)        { return slot ? FOTA_SLOT_B_ADDR : FOTA_SLOT_A_ADDR; }
static uint16_t manifestBlock(uint8_t slot)      { return slot ? FOTA_SLOT_B_MANIFEST_BLOCK : FOTA_SLOT_A_MANIFEST_BLOCK; }
static uint16_t firstFirmwareBlock(uint8_t slot) { return slot ? FOTA_SLOT_B_FIRST_FW_BLOCK : FOTA_SLOT_A_FIRST_FW_BLOCK; }
/* Flash address of one journal record */
static uint32_t checkpointFlashAddress(uint8_t page, int slot)
{
  return FOTA_JOURNAL_ADDR + (uint32_t)page * FOTA_FLASH_PAGE_BYTES + (uint32_t)slot * FOTA_RECORD_BYTES;
}
/* Number of flash pages needed for this many 128-byte units */
static uint16_t pagesForUnits(uint16_t units)
{
  return (uint16_t)((units + FOTA_UNITS_PER_PAGE - 1u) / FOTA_UNITS_PER_PAGE);
}

/* ================================================================ guarded flash access
 * The engine may only change the two journal pages and the target (inactive) slot. */

/* Is the whole address range inside the given area? */
static int isInsideFlashArea(uint32_t address, uint32_t length, uint32_t start, uint32_t size)
{
  return address >= start && length <= size && address - start <= size - length;
}

/* Only the journal and the inactive slot may be changed */
static int isFlashChangeAllowed(const FotaWorkArea *w, uint32_t address, uint32_t length)
{
  return isInsideFlashArea(address, length, FOTA_JOURNAL_ADDR, FOTA_JOURNAL_PAGES * FOTA_FLASH_PAGE_BYTES)
      || isInsideFlashArea(address, length, slotAddress(w->targetSlot), FOTA_SLOT_BYTES);
}

/* Erase one page, if the address is allowed */
static int eraseFlashPage(const FotaWorkArea *w, uint32_t address)
{
  if ((address % FOTA_FLASH_PAGE_BYTES) != 0u || !isFlashChangeAllowed(w, address, FOTA_FLASH_PAGE_BYTES)) return 0;
  return fotaPlatformErasePage(address);
}

/* Program flash, if the address is allowed */
static int writeFlash(const FotaWorkArea *w, uint32_t address, const uint8_t *data, uint32_t length)
{
  if ((address % FOTA_FLASH_WRITE_BYTES) != 0u || (length % FOTA_FLASH_WRITE_BYTES) != 0u) return 0;
  if (!isFlashChangeAllowed(w, address, length)) return 0;
  return fotaPlatformProgram(address, data, length);
}

/* 1 if flash at address equals data (and reads without ECC error) */
static int isFlashSameAsData(uint32_t address, const uint8_t *data, uint32_t length)
{
  uint8_t chunk[READ_CHUNK_BYTES];
  uint32_t done = 0;
  while (done < length)
  {
    uint32_t n = length - done;
    if (n > READ_CHUNK_BYTES) n = READ_CHUNK_BYTES;
    if (!fotaPlatformRead(address + done, chunk, n)) return 0;
    if (memcmp(chunk, data + done, n) != 0) return 0;
    done += n;
  }
  return 1;
}

/* 1 if flash at address is erased (all 0xFF, no ECC error) */
static int isFlashErased(uint32_t address, uint32_t length)
{
  uint8_t chunk[READ_CHUNK_BYTES];
  uint32_t done = 0;
  uint32_t i;
  while (done < length)
  {
    uint32_t n = length - done;
    if (n > READ_CHUNK_BYTES) n = READ_CHUNK_BYTES;
    if (!fotaPlatformRead(address + done, chunk, n)) return 0;
    for (i = 0; i < n; i++) if (chunk[i] != 0xFFu) return 0;
    done += n;
  }
  return 1;
}

/* ================================================================ journal */

/* Read the record at (page, slot) into buffer; 1 if it is a valid record */
static int readCheckpointRecord(uint8_t page, int slot, uint8_t *buffer)
{
  if (!fotaPlatformRead(checkpointFlashAddress(page, slot), buffer, FOTA_RECORD_BYTES)) return 0;
  if (readNumber32(&buffer[RECORD_POS_MAGIC]) != RECORD_MAGIC) return 0;
  if (buffer[RECORD_POS_VERSION] != RECORD_VERSION) return 0;
  return calculateCrc32(buffer, RECORD_CRC_BYTES) == readNumber32(&buffer[RECORD_POS_CRC]);
}

/* First erased record position at or after fromSlot, or PAGE_FULL */
static int findFreeCheckpointPosition(uint8_t page, int fromSlot)
{
  int slot;
  for (slot = fromSlot; slot < (int)FOTA_RECORDS_PER_PAGE; slot++)
  {
    if (isFlashErased(checkpointFlashAddress(page, slot), FOTA_RECORD_BYTES)) return slot;
  }
  return PAGE_FULL;
}

/* Find the newest checkpoint after a reset. Only reads flash, never writes.
 *
 * Called: once, by Fota_Init().
 *
 * Steps:
 *   1. Read all 20 positions (2 journal pages x 10). Damaged or empty ones are skipped.
 *   2. The valid checkpoint with the highest sequence number is the newest.
 *   3. Remember where the next checkpoint will be written.
 *   4. Use it only if it belongs to the current target slot. A checkpoint for slot B means
 *      nothing when the target is slot A.
 *
 * Result in w: checkpointState (CK_NONE if nothing usable), committedPages, reason, manifest,
 *              savedHash, journalSeq, journalPage, journalNextSlot.
 */
static void loadNewestCheckpoint(FotaWorkArea *w)
{
  int found = 0;
  uint8_t bestPage = 0;
  int bestSlot = 0;
  uint32_t bestSeq = 0;
  uint8_t page;
  int slot;
  uint32_t i;

  for (page = 0; page < FOTA_JOURNAL_PAGES; page++)
  {
    for (slot = 0; slot < (int)FOTA_RECORDS_PER_PAGE; slot++)
    {
      if (!readCheckpointRecord(page, slot, w->record)) continue;
      uint32_t seq = readNumber32(&w->record[RECORD_POS_SEQ]);
      if (!found || seq > bestSeq)
      {
        found = 1;
        bestSeq = seq;
        bestPage = page;
        bestSlot = slot;
      }
    }
  }

  w->checkpointState = CK_NONE;
  w->committedPages = 0;
  if (!found)
  {
    w->journalSeq = 0;
    w->journalPage = 0;
    w->journalNextSlot = NO_JOURNAL;
    return;
  }
  readCheckpointRecord(bestPage, bestSlot, w->record);
  w->journalSeq = bestSeq;
  w->journalPage = bestPage;
  w->journalNextSlot = (int16_t)findFreeCheckpointPosition(bestPage, bestSlot + 1);

  /* A checkpoint is only usable for the current target slot */
  if (w->record[RECORD_POS_TARGET] == w->targetSlot)
  {
    w->checkpointState = w->record[RECORD_POS_STATE];
    w->reason = w->record[RECORD_POS_REASON];
    w->committedPages = readNumber16(&w->record[RECORD_POS_COMMITTED]);
    memcpy(w->manifest, &w->record[RECORD_POS_MANIFEST], FOTA_MANIFEST_BYTES);
    for (i = 0; i < RECORD_HASH_WORDS; i++) w->savedHash[i] = readNumber32(&w->record[RECORD_POS_HASH + 4u * i]);
  }
}

/* Save one checkpoint (record) in the journal. Returns 1 on success, 0 on a flash error.
 *
 * Called: when a new manifest is accepted (0 pages), after every firmware page written to
 *         the slot (16 units), at the end (COMPLETE), and when an update fails (FAILED).
 *
 * One checkpoint = 200 bytes:
 *   bytes 0..3      4   magic number "FFCK" = this is a checkpoint
 *   bytes 4..7      4   sequence number, +1 each time (the highest one is the newest)
 *   byte  8         1   record version
 *   byte  9         1   target slot (0 = A, 1 = B)
 *   byte  10        1   state (1 = staging, 2 = complete, 3 = failed)
 *   byte  11        1   reason of a failure (0 = none)
 *   bytes 12..13    2   committed pages = 2 KiB firmware pages safely in the slot
 *   bytes 14..15    2   reserved (zero)
 *   bytes 16..31   16   reserved for the boot state of the bootloader (zero)
 *   bytes 32..159 128   full copy of the manifest (to recognise the same release)
 *   bytes 160..191 32   SHA-256 state after the committed pages (to continue after a reset)
 *   bytes 192..195  4   CRC-32 of bytes 0..191 (finds a damaged checkpoint)
 *   bytes 196..199  4   padding (zero), because flash is written in steps of 8 bytes
 *
 * Where: 2 journal pages (0x0800C000 and 0x0800C800) with 10 checkpoints each. The new one
 *        goes to the next empty position. If the page is full, the OTHER page is erased and
 *        used, so the last good checkpoint is never erased (safe against a power cut).
 */
static int saveCheckpoint(FotaWorkArea *w, uint8_t stagingState, uint8_t reason)
{
  uint8_t page = w->journalPage;
  int slot = w->journalNextSlot;
  int switched = 0;
  uint32_t seq = w->journalSeq + 1u;
  uint32_t i;

  memset(w->record, 0, FOTA_RECORD_BYTES);
  storeNumber32(&w->record[RECORD_POS_MAGIC], RECORD_MAGIC);
  storeNumber32(&w->record[RECORD_POS_SEQ], seq);
  w->record[RECORD_POS_VERSION] = RECORD_VERSION;
  w->record[RECORD_POS_TARGET] = w->targetSlot;
  w->record[RECORD_POS_STATE] = stagingState;
  w->record[RECORD_POS_REASON] = reason;
  storeNumber16(&w->record[RECORD_POS_COMMITTED], w->committedPages);
  memcpy(&w->record[RECORD_POS_MANIFEST], w->manifest, FOTA_MANIFEST_BYTES);
  for (i = 0; i < RECORD_HASH_WORDS; i++) storeNumber32(&w->record[RECORD_POS_HASH + 4u * i], w->savedHash[i]);
  storeNumber32(&w->record[RECORD_POS_CRC], calculateCrc32(w->record, RECORD_CRC_BYTES));

  if (slot == NO_JOURNAL)
  {
    /* No valid record anywhere: page 0 holds nothing worth keeping */
    page = 0;
    if (!eraseFlashPage(w, checkpointFlashAddress(0, 0))) return 0;
    slot = 0;
    switched = 1;
  }

  while (1)
  {
    if (slot == PAGE_FULL || slot >= (int)FOTA_RECORDS_PER_PAGE)
    {
      /* Only one page switch per write: the page we leave holds the latest valid
         record and must never be erased. */
      if (switched) return 0;
      page = (uint8_t)(1u - page);
      if (!eraseFlashPage(w, checkpointFlashAddress(page, 0))) return 0;
      slot = 0;
      switched = 1;
    }
    if (!isFlashErased(checkpointFlashAddress(page, slot), FOTA_RECORD_BYTES))
    {
      slot++;                                   /* damaged position: skip it */
      continue;
    }
    if (writeFlash(w, checkpointFlashAddress(page, slot), w->record, FOTA_RECORD_BYTES)
        && isFlashSameAsData(checkpointFlashAddress(page, slot), w->record, FOTA_RECORD_BYTES))
    {
      break;
    }
    slot++;                                     /* program failed: try the next position */
  }

  w->journalSeq = seq;
  w->journalPage = page;
  w->journalNextSlot = (int16_t)((slot + 1 < (int)FOTA_RECORDS_PER_PAGE) ? slot + 1 : PAGE_FULL);
  w->checkpointState = stagingState;
  return 1;
}

/* ================================================================ update steps */

/* Enter FAILED and record it (best effort: the journal may itself be failing) */
static void markUpdateFailed(FotaWorkArea *w, uint8_t reason, int persist)
{
  w->state = FOTA_STATE_FAILED;
  w->reason = reason;
  w->unitsInBuffer = 0;
  if (persist) (void)saveCheckpoint(w, CK_FAILED, reason);
}

/* Check the 128-byte manifest before any firmware is accepted.
 * Returns FOTA_REASON_NONE if it is good, otherwise the reason of the rejection.
 *
 * Order of the checks (fast ones first, the slow signature check last):
 *   1. byte  0         format must be 0x02                      -> MANIFEST_FORMAT
 *   2. bytes 1..2      hardware ID must be this board           -> HARDWARE_ID
 *   3. bytes 9..12     run address must be the inactive slot    -> EXEC_ADDRESS
 *   4. bytes 7..8      unit count must be 1..800                -> UNIT_COUNT
 *   5. bytes 5..6      security version must not be too low     -> SECURITY_VERSION
 *   6. bytes 109..127  padding must be all zero                 -> PADDING
 *   7. bytes 45..108   ECDSA P-256 signature over bytes 0..44   -> SIGNATURE
 *
 * The signed bytes contain the SHA-256 of the image, so one signature protects the whole
 * firmware: isImageHashSameAsManifest() compares the running hash with it at the end.
 */
static uint8_t checkManifest(const FotaWorkArea *w, const uint8_t *m)
{
  FotaSha256 sha;
  uint8_t hash[32];
  uint16_t count = readNumber16(&m[FOTA_MANIFEST_POS_COUNT]);
  uint32_t i;

  if (m[FOTA_MANIFEST_POS_FORMAT] != FOTA_MANIFEST_FORMAT)              return FOTA_REASON_MANIFEST_FORMAT;
  if (readNumber16(&m[FOTA_MANIFEST_POS_HW_ID]) != FOTA_HARDWARE_ID)           return FOTA_REASON_HARDWARE_ID;
  if (readNumber32(&m[FOTA_MANIFEST_POS_EXEC_ADDR]) != slotAddress(w->targetSlot)) return FOTA_REASON_EXEC_ADDRESS;
  if (count < 1u || count > FOTA_MAX_UNITS)                             return FOTA_REASON_UNIT_COUNT;
  if (readNumber16(&m[FOTA_MANIFEST_POS_SECURITY]) < FOTA_MIN_SECURITY_VERSION) return FOTA_REASON_SECURITY_VERSION;
  for (i = 0; i < FOTA_MANIFEST_PADDING_BYTES; i++)
  {
    if (m[FOTA_MANIFEST_POS_PADDING + i] != 0u)                         return FOTA_REASON_PADDING;
  }
  fotaSha256Start(&sha);
  fotaSha256Add(&sha, m, FOTA_MANIFEST_SIGNED_BYTES);
  fotaSha256Finish(&sha, hash);
  if (!uECC_verify(OTA_PUBLIC_KEY, hash, sizeof(hash), &m[FOTA_MANIFEST_POS_SIGNATURE], uECC_secp256r1()))
  {
    return FOTA_REASON_SIGNATURE;
  }
  return FOTA_REASON_NONE;
}

/* Finish the running SHA-256 (count x 128 bytes) and compare it with the manifest */
static int isImageHashSameAsManifest(FotaWorkArea *w)
{
  uint8_t hash[32];
  fotaSha256Finish(&w->imageHash, hash);
  return memcmp(hash, &w->manifest[FOTA_MANIFEST_POS_SHA256], sizeof(hash)) == 0;
}

/* Continue after the last committed page: empty the page buffer and set the running
 * SHA-256 back to the state that belongs to the committed pages */
static void continueAfterLastSavedPage(FotaWorkArea *w)
{
  w->unitsInBuffer = 0;
  fotaSha256ContinueFromState(&w->imageHash, w->savedHash, (uint32_t)w->committedPages * FOTA_FLASH_PAGE_BYTES);
}

/* Write the RAM page buffer (up to 16 units = 2 KiB) to the inactive slot.
 *
 * Called: by submitFirmware() when the buffer has 16 units, or with the last unit of the image.
 *
 * Steps (the order is important for power cuts):
 *   1. Erase the flash page, program it, read it back and compare. Up to 2 tries.
 *   2. Only then save the checkpoint "committed pages + 1" with the SHA-256 state.
 *   3. After the last page: compare the finished SHA-256 with the manifest, then save COMPLETE.
 *
 * Power cut before the checkpoint is complete: this page is downloaded again.
 * Power cut after it: the download continues with the next page.
 *
 * Result in w->state: FIRMWARE_NEEDED (more to do), READY_FOR_TRIAL, or FAILED with the
 *                     reason FLASH_ERROR or IMAGE_HASH.
 */
static void writePageAndSaveCheckpoint(FotaWorkArea *w)
{
  uint32_t address = slotAddress(w->targetSlot) + (uint32_t)w->committedPages * FOTA_FLASH_PAGE_BYTES;
  uint32_t length = (uint32_t)w->unitsInBuffer * FOTA_UNIT_BYTES;
  uint32_t attempt;
  int ok = 0;

  for (attempt = 0; attempt < FOTA_COMMIT_ATTEMPTS && !ok; attempt++)
  {
    ok = eraseFlashPage(w, address)
      && writeFlash(w, address, w->pageBuffer, length)
      && isFlashSameAsData(address, w->pageBuffer, length);
  }
  if (!ok)
  {
    markUpdateFailed(w, FOTA_REASON_FLASH_ERROR, 1);
    return;
  }
  w->committedPages++;
  w->unitsInBuffer = 0;
  fotaSha256SaveState(&w->imageHash, w->savedHash);

  if (w->committedPages < w->totalPages)
  {
    if (!saveCheckpoint(w, CK_STAGING, FOTA_REASON_NONE)) markUpdateFailed(w, FOTA_REASON_FLASH_ERROR, 0);
    return;
  }
  /* Last page: the hash now covers the whole image. Check it before marking it ready */
  if (!isImageHashSameAsManifest(w))
  {
    markUpdateFailed(w, FOTA_REASON_IMAGE_HASH, 1);
    return;
  }
  if (!saveCheckpoint(w, CK_COMPLETE, FOTA_REASON_NONE))
  {
    markUpdateFailed(w, FOTA_REASON_FLASH_ERROR, 0);
    return;
  }
  w->state = FOTA_STATE_READY_FOR_TRIAL;
  w->reason = FOTA_REASON_NONE;
}

/* Take the unit/page numbers from a verified manifest */
static void readImageSizeFromManifest(FotaWorkArea *w)
{
  w->unitCount = readNumber16(&w->manifest[FOTA_MANIFEST_POS_COUNT]);
  w->totalPages = pagesForUnits(w->unitCount);
}

/* Fill next-request fields from the state */
static void fillNextRequest(const FotaWorkArea *w, uint8_t *kind, uint8_t *mayRequest, uint16_t *block)
{
  uint16_t nextUnit = (uint16_t)(w->committedPages * FOTA_UNITS_PER_PAGE + w->unitsInBuffer);
  *kind = FOTA_NEXT_NONE;
  *mayRequest = 0;
  *block = 0;
  switch (w->state)
  {
    case FOTA_STATE_IDLE:
    case FOTA_STATE_MANIFEST_NEEDED:
      *kind = FOTA_NEXT_MANIFEST;
      *mayRequest = 1;
      *block = manifestBlock(w->targetSlot);
      break;
    case FOTA_STATE_FIRMWARE_NEEDED:
      *kind = FOTA_NEXT_FIRMWARE;
      *mayRequest = 1;
      *block = (uint16_t)(firstFirmwareBlock(w->targetSlot) + 2u * nextUnit);
      break;
    case FOTA_STATE_PAUSED:                       /* block kept, but no request now */
      *kind = FOTA_NEXT_FIRMWARE;
      *block = (uint16_t)(firstFirmwareBlock(w->targetSlot) + 2u * nextUnit);
      break;
    default:
      break;
  }
}

/* Fill the result that is returned to the application */
static FotaResult buildResult(const FotaWorkArea *w, uint8_t code, uint8_t reason)
{
  FotaResult r;
  r.code = code;
  r.reason = reason;
  fillNextRequest(w, &r.nextKind, &r.mayRequest, &r.nextBlock);
  r.committedPages = w->committedPages;
  return r;
}

/* ================================================================ submissions */

/* Handle a received manifest: is it valid, and is it the same release as the checkpoint?
 *
 *   not valid                              -> FAILED (RAM only, the old checkpoint is kept)
 *   same as checkpoint, image complete     -> READY_FOR_TRIAL at once, nothing to download
 *   same as checkpoint, image not complete -> ACCEPTED, continue after the saved pages
 *   different, or the last try had failed  -> ACCEPTED, start again from unit 1
 *
 * "Same" = all 128 bytes are equal, including the signature.
 */
static FotaResult submitManifest(FotaWorkArea *w, const uint8_t *unit)
{
  uint8_t reason = checkManifest(w, unit);
  int sameAsCheckpoint;

  if (reason != FOTA_REASON_NONE)
  {
    /* Rejected before any image request; the existing checkpoint is kept */
    markUpdateFailed(w, reason, 0);
    return buildResult(w, FOTA_RESULT_FAILED, reason);
  }

  sameAsCheckpoint = (w->checkpointState == CK_STAGING || w->checkpointState == CK_COMPLETE)
                  && memcmp(w->manifest, unit, FOTA_MANIFEST_BYTES) == 0;

  if (sameAsCheckpoint && w->checkpointState == CK_COMPLETE)
  {
    readImageSizeFromManifest(w);
    w->state = FOTA_STATE_READY_FOR_TRIAL;
    w->reason = FOTA_REASON_NONE;
    return buildResult(w, FOTA_RESULT_READY_FOR_TRIAL, FOTA_REASON_NONE);
  }
  if (sameAsCheckpoint)
  {
    /* Same verified manifest: continue from the checkpoint. Buffered units
       are still valid only if this session already had the manifest. */
    if (w->state != FOTA_STATE_FIRMWARE_NEEDED && w->state != FOTA_STATE_PAUSED) continueAfterLastSavedPage(w);
    readImageSizeFromManifest(w);
    w->state = FOTA_STATE_FIRMWARE_NEEDED;
    w->reason = FOTA_REASON_NONE;
    return buildResult(w, FOTA_RESULT_ACCEPTED, FOTA_REASON_NONE);
  }

  /* Different (or first) verified manifest: fresh staging attempt */
  memcpy(w->manifest, unit, FOTA_MANIFEST_BYTES);
  readImageSizeFromManifest(w);
  w->committedPages = 0;
  fotaSha256Start(&w->imageHash);
  fotaSha256SaveState(&w->imageHash, w->savedHash);
  continueAfterLastSavedPage(w);
  if (!saveCheckpoint(w, CK_STAGING, FOTA_REASON_NONE))
  {
    markUpdateFailed(w, FOTA_REASON_FLASH_ERROR, 0);
    return buildResult(w, FOTA_RESULT_FAILED, FOTA_REASON_FLASH_ERROR);
  }
  w->state = FOTA_STATE_FIRMWARE_NEEDED;
  w->reason = FOTA_REASON_NONE;
  return buildResult(w, FOTA_RESULT_ACCEPTED, FOTA_REASON_NONE);
}

/* Handle one 128-byte firmware unit. blockIndex = package block of its first half (even).
 *
 *   no verified manifest yet            -> REJECTED, WRONG_STATE
 *   odd block or outside the image      -> REJECTED, BAD_BLOCK
 *   unit already stored                 -> DUPLICATE, nothing changes
 *   later than the next expected unit   -> REJECTED, OUT_OF_ORDER (no holes in the image)
 *   page would be full, energy too low  -> PAUSED, the unit is NOT stored (asked again later)
 *   next expected unit                  -> copied to the RAM page buffer and added to the
 *                                          running SHA-256; if the page is now
 *                                          full, or it is the last unit: writePageAndSaveCheckpoint()
 *
 * Units in the RAM buffer are lost at a reset (at most 16 units = 1 page).
 */
static FotaResult submitFirmware(FotaWorkArea *w, uint16_t blockIndex, const uint8_t *unit)
{
  uint16_t first = firstFirmwareBlock(w->targetSlot);
  uint16_t unitIndex;
  uint16_t expected;
  int completesPage;

  if (w->state != FOTA_STATE_FIRMWARE_NEEDED && w->state != FOTA_STATE_PAUSED)
  {
    return buildResult(w, FOTA_RESULT_REJECTED, FOTA_REASON_WRONG_STATE);
  }
  if (blockIndex < first || ((blockIndex - first) % 2u) != 0u
      || (uint16_t)((blockIndex - first) / 2u) >= w->unitCount)
  {
    return buildResult(w, FOTA_RESULT_REJECTED, FOTA_REASON_BAD_BLOCK);
  }
  unitIndex = (uint16_t)((blockIndex - first) / 2u);
  expected = (uint16_t)(w->committedPages * FOTA_UNITS_PER_PAGE + w->unitsInBuffer);
  if (unitIndex < expected) return buildResult(w, FOTA_RESULT_DUPLICATE, FOTA_REASON_NONE);
  if (unitIndex > expected) return buildResult(w, FOTA_RESULT_REJECTED, FOTA_REASON_OUT_OF_ORDER);

  completesPage = (w->unitsInBuffer + 1u == FOTA_UNITS_PER_PAGE) || (unitIndex + 1u == w->unitCount);
  if (completesPage && !fotaPlatformEnergyOkForFlash())
  {
    /* Not stored: the app asks for the same unit again when the pause is over */
    w->state = FOTA_STATE_PAUSED;
    w->reason = FOTA_REASON_ENERGY;
    return buildResult(w, FOTA_RESULT_PAUSED, FOTA_REASON_ENERGY);
  }

  memcpy(&w->pageBuffer[(uint32_t)w->unitsInBuffer * FOTA_UNIT_BYTES], unit, FOTA_UNIT_BYTES);
  fotaSha256Add(&w->imageHash, unit, FOTA_UNIT_BYTES);
  w->unitsInBuffer++;
  w->state = FOTA_STATE_FIRMWARE_NEEDED;
  w->reason = FOTA_REASON_NONE;
  if (completesPage) writePageAndSaveCheckpoint(w);

  if (w->state == FOTA_STATE_READY_FOR_TRIAL) return buildResult(w, FOTA_RESULT_READY_FOR_TRIAL, FOTA_REASON_NONE);
  if (w->state == FOTA_STATE_FAILED)          return buildResult(w, FOTA_RESULT_FAILED, w->reason);
  return buildResult(w, FOTA_RESULT_ACCEPTED, FOTA_REASON_NONE);
}

/* ================================================================ public API */

/* Start the engine. Call once after every reset, before the other functions.
 * Only reads flash. Target slot = the slot that is NOT running.
 *
 *   checkpoint in the journal      state after the reset
 *   none                           IDLE              (wait for new firmware)
 *   STAGING  (not complete)        MANIFEST_NEEDED   (read the manifest again, then continue)
 *   COMPLETE (verified)            READY_FOR_TRIAL   (nothing to download)
 *   FAILED                         FAILED            (a new manifest starts again)
 *
 * The slot itself is not checked here: the engine trusts the journal.
 */
uint32_t Fota_Init(FotaWorkArea *work)
{
  memset(work, 0, sizeof(*work));
  work->magic = FOTA_WORK_MAGIC;
  work->runningSlot = fotaPlatformRunningSlot() ? 1u : 0u;
  work->targetSlot = (uint8_t)(1u - work->runningSlot);
  loadNewestCheckpoint(work);

  switch (work->checkpointState)
  {
    case CK_STAGING:                  /* incomplete image: manifest must be re-read */
      readImageSizeFromManifest(work);
      work->state = FOTA_STATE_MANIFEST_NEEDED;
      break;
    case CK_COMPLETE:
      readImageSizeFromManifest(work);
      work->state = FOTA_STATE_READY_FOR_TRIAL;
      break;
    case CK_FAILED:
      readImageSizeFromManifest(work);              /* totals for the status display only */
      work->state = FOTA_STATE_FAILED;
      break;
    default:
      work->checkpointState = CK_NONE;
      work->committedPages = 0;
      work->state = FOTA_STATE_IDLE;
      break;
  }
  if (work->state != FOTA_STATE_FAILED) work->reason = FOTA_REASON_NONE;
  return FOTA_API_VERSION;
}

/* Give one received block or unit to the engine */
FotaResult Fota_SubmitUnit(FotaWorkArea *work, uint16_t blockIndex, const uint8_t *unit, uint16_t length)
{
  if (work->magic != FOTA_WORK_MAGIC)
  {
    FotaResult r = {FOTA_RESULT_REJECTED, FOTA_REASON_WRONG_STATE, FOTA_NEXT_NONE, 0, 0, 0};
    return r;
  }
  if (unit == 0 || length != FOTA_UNIT_BYTES)
  {
    return buildResult(work, FOTA_RESULT_REJECTED, FOTA_REASON_BAD_LENGTH);
  }
  if (blockIndex == manifestBlock(work->targetSlot)) return submitManifest(work, unit);
  return submitFirmware(work, blockIndex, unit);
}

/* Current state, progress and the next block that is needed */
FotaStatus Fota_GetStatus(FotaWorkArea *work)
{
  FotaStatus s;
  memset(&s, 0, sizeof(s));
  s.apiVersion = FOTA_API_VERSION;
  if (work->magic != FOTA_WORK_MAGIC) return s;

  /* A pause ends as soon as there is energy again (RAM only, no flash change) */
  if (work->state == FOTA_STATE_PAUSED && fotaPlatformEnergyOkForFlash())
  {
    work->state = FOTA_STATE_FIRMWARE_NEEDED;
    work->reason = FOTA_REASON_NONE;
  }
  s.runningSlot = work->runningSlot;
  s.targetSlot = work->targetSlot;
  s.state = work->state;
  s.reason = work->reason;
  fillNextRequest(work, &s.nextKind, &s.mayRequest, &s.nextBlock);
  s.manifestBlock = manifestBlock(work->targetSlot);
  s.committedPages = work->committedPages;
  if (work->state != FOTA_STATE_IDLE && work->checkpointState != CK_NONE)
  {
    s.unitCount = work->unitCount;
    s.totalPages = work->totalPages;
    s.firmwareRevision = readNumber16(&work->manifest[FOTA_MANIFEST_POS_REVISION]);
    s.securityVersion = readNumber16(&work->manifest[FOTA_MANIFEST_POS_SECURITY]);
  }
  s.unitsStored = (uint16_t)(work->committedPages * FOTA_UNITS_PER_PAGE + work->unitsInBuffer);
  if (s.unitsStored > s.unitCount) s.unitsStored = s.unitCount;
  return s;
}

/* State as text */
const char *Fota_StateText(uint8_t state)
{
  static const char *const text[] = {
    "IDLE", "MANIFEST_NEEDED", "FIRMWARE_NEEDED", "PAUSED",
    "READY_FOR_TRIAL", "FAILED", "ROLLED_BACK", "CONFIRMED"
  };
  return state < sizeof(text) / sizeof(text[0]) ? text[state] : "?";
}

/* Result code as text */
const char *Fota_ResultText(uint8_t code)
{
  static const char *const text[] = {
    "ACCEPTED", "DUPLICATE", "REJECTED", "PAUSED", "READY_FOR_TRIAL", "FAILED"
  };
  return code < sizeof(text) / sizeof(text[0]) ? text[code] : "?";
}

/* Failure reason as text */
const char *Fota_ReasonText(uint8_t reason)
{
  static const char *const text[] = {
    "NONE", "BAD_LENGTH", "BAD_BLOCK", "WRONG_STATE", "OUT_OF_ORDER", "MANIFEST_FORMAT",
    "HARDWARE_ID", "EXEC_ADDRESS", "UNIT_COUNT", "SECURITY_VERSION", "PADDING",
    "SIGNATURE", "IMAGE_HASH", "FLASH_ERROR", "ENERGY"
  };
  return reason < sizeof(text) / sizeof(text[0]) ? text[reason] : "?";
}
