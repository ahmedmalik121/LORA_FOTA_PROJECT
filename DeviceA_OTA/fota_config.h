/* =====================================================================================
 * fota_config.h  -  fixed values of the FOTA engine (flash map, package, policy)
 *
 * Client spec V1.19: Section 4.1 (manifest), Section 7 (flash map), Appendix B (package).
 * ===================================================================================== */
#ifndef FOTA_CONFIG_H
#define FOTA_CONFIG_H

/* ---- Device A flash map (V1.19 Section 7) ---- */
#define FOTA_FLASH_PAGE_BYTES       2048u          /* STM32WLE5 erase page */
#define FOTA_FLASH_WRITE_BYTES      8u             /* STM32WLE5 programs 64-bit double words */
#define FOTA_JOURNAL_ADDR           0x0800C000u    /* boot state + FOTA checkpoints, 2 pages */
#define FOTA_JOURNAL_PAGES          2u
#define FOTA_SLOT_A_ADDR            0x0800D000u
#define FOTA_SLOT_B_ADDR            0x08026000u
#define FOTA_SLOT_BYTES             102400u        /* 100 KiB = 50 pages */

/* ---- Package and transfer (V1.19 Appendix B) ---- */
#define FOTA_UNIT_BYTES             128u           /* one firmware unit = 2 blocks */
#define FOTA_BLOCK_BYTES            64u
#define FOTA_UNITS_PER_PAGE         (FOTA_FLASH_PAGE_BYTES / FOTA_UNIT_BYTES)   /* 16 */
#define FOTA_BLOCKS_PER_PAGE        (2u * FOTA_UNITS_PER_PAGE)                  /* 32 */
#define FOTA_MAX_UNITS              800u
#define FOTA_SLOT_A_MANIFEST_BLOCK  0u
#define FOTA_SLOT_A_FIRST_FW_BLOCK  2u
#define FOTA_SLOT_B_MANIFEST_BLOCK  1602u
#define FOTA_SLOT_B_FIRST_FW_BLOCK  1604u

/* ---- Manifest v0x02 (V1.19 Section 4.1) ---- */
#define FOTA_MANIFEST_BYTES         128u    /* total manifest size */
#define FOTA_MANIFEST_FORMAT        0x02u   /* value that byte 0 must have (layout version) */
#define FOTA_MANIFEST_SIGNED_BYTES  45u     /* signature covers bytes 0..44 */

/* Start position of each field in the manifest (numbers: low byte first) */
#define FOTA_MANIFEST_POS_FORMAT    0u      /* byte  0,        1 byte:   layout version */
#define FOTA_MANIFEST_POS_HW_ID     1u      /* bytes 1..2,     2 bytes:  target hardware ID */
#define FOTA_MANIFEST_POS_REVISION  3u      /* bytes 3..4,     2 bytes:  firmware release number */
#define FOTA_MANIFEST_POS_SECURITY  5u      /* bytes 5..6,     2 bytes:  security version (anti-rollback) */
#define FOTA_MANIFEST_POS_COUNT     7u      /* bytes 7..8,     2 bytes:  number of 128-byte units (1..800) */
#define FOTA_MANIFEST_POS_EXEC_ADDR 9u      /* bytes 9..12,    4 bytes:  run address (slot A or slot B) */
#define FOTA_MANIFEST_POS_SHA256    13u     /* bytes 13..44,   32 bytes: SHA-256 of the padded image */
#define FOTA_MANIFEST_POS_SIGNATURE 45u     /* bytes 45..108,  64 bytes: ECDSA P-256 signature (r, s) */
#define FOTA_MANIFEST_POS_PADDING   109u    /* bytes 109..127, 19 bytes: must be all zero, not signed */
#define FOTA_MANIFEST_PADDING_BYTES 19u     /* size of the padding */

/* ---- Policy (developer decisions, documented in the engine design note) ---- */
#define FOTA_HARDWARE_ID            0x0001u        /* LoraCare V1.0 (Wio-E5 / STM32WLE5JC) */
#define FOTA_MIN_SECURITY_VERSION   1u             /* M2: fixed; M3: protected anti-rollback state */
#define FOTA_COMMIT_ATTEMPTS        2u             /* erase/program/verify tries per page */

#endif
