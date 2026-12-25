/* =====================================================================================
 * fota_engine.h  -  FOTA engine: Fota_SubmitUnit / Fota_GetStatus
 *
 * The application owns the LoRa transport. It reads the manifest and firmware from
 * Device B (64- or 128-byte responses), joins 64-byte halves into 128-byte units and
 * hands every complete unit to Fota_SubmitUnit(). The engine:
 *   - verifies the manifest (format, hardware ID, execution address = inactive slot,
 *     unit count 1..800, security version, zero padding, ECDSA P-256 signature),
 *   - adds every accepted unit to the running SHA-256 of the image,
 *   - collects units in a 2 KiB RAM page buffer (16 units), then erases, programs,
 *     reads back and verifies the flash page, then writes a checkpoint
 *     "N pages committed" with the SHA-256 state to a power-safe journal at 0x0800C000,
 *   - after the last page compares the finished SHA-256 (count x 128 bytes) with the
 *     manifest and marks the image ready for trial boot.
 * Every result tells the application what to request next (manifest or firmware block).
 *
 * Portable C (C99), no dynamic memory, no global state: all state lives in the
 * FotaWorkArea the caller provides.
 * ===================================================================================== */
#ifndef FOTA_ENGINE_H
#define FOTA_ENGINE_H

#include <stdint.h>
#include "fota_config.h"
#include "fota_sha256.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FOTA_API_VERSION   1u

/* ---- What to request next ---- */
typedef enum
{
  FOTA_NEXT_NONE     = 0,   /* no request may be issued (paused, ready, failed) */
  FOTA_NEXT_MANIFEST = 1,   /* request the 128-byte manifest of the target slot */
  FOTA_NEXT_FIRMWARE = 2    /* request the firmware unit at nextBlock */
} FotaNextKind;

/* ---- Engine state (Fota_GetStatus) ---- */
typedef enum
{
  FOTA_STATE_IDLE            = 0,  /* no update in progress; manifest may be requested */
  FOTA_STATE_MANIFEST_NEEDED = 1,  /* checkpoint found after reset: re-read the manifest */
  FOTA_STATE_FIRMWARE_NEEDED = 2,  /* downloading: request nextBlock */
  FOTA_STATE_PAUSED          = 3,  /* waiting for energy before a page commit */
  FOTA_STATE_READY_FOR_TRIAL = 4,  /* image complete and verified: the app may reset */
  FOTA_STATE_FAILED          = 5,  /* update failed (see reason); a new manifest restarts */
  FOTA_STATE_ROLLED_BACK     = 6,  /* reserved for the bootloader: old image restored */
  FOTA_STATE_CONFIRMED       = 7   /* reserved for the bootloader: new image confirmed */
} FotaState;

/* ---- Outcome of one Fota_SubmitUnit() call ---- */
typedef enum
{
  FOTA_RESULT_ACCEPTED        = 0,  /* unit stored (and page committed if it was full) */
  FOTA_RESULT_DUPLICATE       = 1,  /* unit already stored earlier: nothing changed */
  FOTA_RESULT_REJECTED        = 2,  /* unit not used (wrong length/block/order/state) */
  FOTA_RESULT_PAUSED          = 3,  /* not stored: not enough energy for the page commit */
  FOTA_RESULT_READY_FOR_TRIAL = 4,  /* last page committed, image hash OK */
  FOTA_RESULT_FAILED          = 5   /* update failed: see reason */
} FotaResultCode;

/* ---- Why something was rejected or failed ---- */
typedef enum
{
  FOTA_REASON_NONE             = 0,
  FOTA_REASON_BAD_LENGTH       = 1,   /* unit is not exactly 128 bytes */
  FOTA_REASON_BAD_BLOCK        = 2,   /* odd index, outside the image, or the wrong slot */
  FOTA_REASON_WRONG_STATE      = 3,   /* firmware before a verified manifest, etc. */
  FOTA_REASON_OUT_OF_ORDER     = 4,   /* a later unit than the next expected one */
  FOTA_REASON_MANIFEST_FORMAT  = 5,
  FOTA_REASON_HARDWARE_ID      = 6,
  FOTA_REASON_EXEC_ADDRESS     = 7,   /* manifest is not for the inactive slot */
  FOTA_REASON_UNIT_COUNT       = 8,
  FOTA_REASON_SECURITY_VERSION = 9,   /* rollback-prohibited image */
  FOTA_REASON_PADDING          = 10,
  FOTA_REASON_SIGNATURE        = 11,
  FOTA_REASON_IMAGE_HASH       = 12,  /* staged image does not match the manifest */
  FOTA_REASON_FLASH_ERROR      = 13,
  FOTA_REASON_ENERGY           = 14   /* pause reason */
} FotaReason;

typedef struct
{
  uint8_t  code;            /* FotaResultCode */
  uint8_t  reason;          /* FotaReason */
  uint8_t  nextKind;        /* FotaNextKind */
  uint8_t  mayRequest;      /* 1 = the app may send the next FOTA request now */
  uint16_t nextBlock;       /* absolute 64-byte block index of the next request */
  uint16_t committedPages;  /* 2 KiB pages safely in flash */
} FotaResult;

typedef struct
{
  uint8_t  apiVersion;      /* FOTA_API_VERSION */
  uint8_t  runningSlot;     /* 0 = A, 1 = B */
  uint8_t  targetSlot;      /* the inactive slot that receives the update */
  uint8_t  state;           /* FotaState */
  uint8_t  reason;          /* FotaReason of the last failure / pause */
  uint8_t  nextKind;        /* FotaNextKind */
  uint8_t  mayRequest;
  uint8_t  reserved;
  uint16_t nextBlock;
  uint16_t manifestBlock;   /* manifest block of the target slot (0 or 1602) */
  uint16_t unitCount;       /* from the manifest (0 if none) */
  uint16_t unitsStored;     /* committed + buffered units */
  uint16_t committedPages;
  uint16_t totalPages;
  uint16_t firmwareRevision;  /* from the manifest (0 if none) */
  uint16_t securityVersion;
} FotaStatus;

/* ---- Checkpoint journal record (see fota_engine.c) ---- */
#define FOTA_RECORD_BYTES         200u
#define FOTA_RECORDS_PER_PAGE     (FOTA_FLASH_PAGE_BYTES / FOTA_RECORD_BYTES)   /* 10 */

/* ---- All engine state: provided by the caller, never touched by anyone else ---- */
typedef struct
{
  uint32_t magic;               /* set by Fota_Init */
  uint8_t  runningSlot;
  uint8_t  targetSlot;
  uint8_t  state;               /* FotaState */
  uint8_t  reason;              /* FotaReason */
  uint8_t  checkpointState;     /* stagingState of the latest journal record */
  uint8_t  journalPage;         /* page holding the latest valid record */
  int16_t  journalNextSlot;     /* next record position, -1 = page full, -2 = no journal */
  uint32_t journalSeq;          /* sequence number of the latest valid record */
  uint16_t unitCount;           /* from the verified manifest */
  uint16_t totalPages;
  uint16_t committedPages;
  uint16_t unitsInBuffer;       /* units in pageBuffer (always the next page) */
  uint32_t savedHash[8];        /* SHA-256 state after the committed pages */
  FotaSha256 imageHash;         /* running SHA-256: committed pages + units in pageBuffer */
  uint8_t  manifest[FOTA_MANIFEST_BYTES];   /* verified (or checkpoint) manifest */
  uint8_t  record[FOTA_RECORD_BYTES];       /* journal record scratch */
  uint8_t  pageBuffer[FOTA_FLASH_PAGE_BYTES];
} FotaWorkArea;

/* Call once after every reset, before the other functions. Reads the checkpoint
 * journal (no flash writes). Returns FOTA_API_VERSION. */
uint32_t Fota_Init(FotaWorkArea *work);

/* Submit one 128-byte unit: the manifest (blockIndex = manifest block of the target
 * slot) or a firmware unit (blockIndex = even block of its first half). */
FotaResult Fota_SubmitUnit(FotaWorkArea *work, uint16_t blockIndex,
                           const uint8_t *unit, uint16_t length);

/* Status snapshot. Never writes flash. Call after startup and to see if a pause ended. */
FotaStatus Fota_GetStatus(FotaWorkArea *work);

/* Text for logs */
const char *Fota_StateText(uint8_t state);
const char *Fota_ResultText(uint8_t code);
const char *Fota_ReasonText(uint8_t reason);

#ifdef __cplusplus
}
#endif

#endif
