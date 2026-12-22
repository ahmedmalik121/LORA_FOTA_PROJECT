# FOTA engine (M2 step 4): design note and test record

Status (21 Dec 2026): **tested on PC only**, on a model of the STM32WLE5 flash
(63/63 checks; 30,888 single power-cut runs; 3,300 downloads with 9,498 random cuts).
Not yet built for or run on Device A (that is step 5).

Spec: client V1.19 Section 6 (Fota_SubmitUnit / Fota_GetStatus, FOTA-002..013),
Section 4.2 (manifest checks), Section 7 (flash map, MEM-005/008/012), ERR-004/005,
T-11, T-12, T-15, B.5.

## Files

| File | What it is |
|---|---|
| `fota_engine.h` / `.c` | the engine: API, manifest checks, page buffer, page commit, checkpoint journal, final hash |
| `fota_config.h` | flash map, package numbers, hardware ID, minimum security version |
| `fota_platform.h` | what the device must provide: erase page, program, checked read, running slot, energy check |
| `fota_sha256.h` / `.c` | SHA-256 in plain C (the bootloader cannot use the C++ `sha256.cpp`) |
| needs `uECC.h` / `uECC.c` | micro-ecc (P-256 only build, `micro-ecc-lfota`) |
| needs `ota_public_key.h` | from `lfota.py keygen` (your key) |

Plain C99, no dynamic memory, no global variables: all state is in a `FotaWorkArea`
(about 2.4 KB) that the caller owns. In M2 the Arduino app holds it; in M3 the same code
moves into the fixed bootloader and the work area becomes a reserved RAM area.

## API

```c
uint32_t   Fota_Init(FotaWorkArea *work);                       /* after every reset, no flash writes */
FotaResult Fota_SubmitUnit(FotaWorkArea *work, uint16_t blockIndex,
                           const uint8_t *unit, uint16_t length); /* exactly 128 bytes */
FotaStatus Fota_GetStatus(FotaWorkArea *work);                  /* never writes flash */
```

Difference from the V1.19 wording: every call takes the work-area pointer, so the
bootloader code has no RAM of its own (decision of 18-21 Dec). `Fota_Init` is an extra
entry for the function table.

**Result** (`FotaResult`): `code` ACCEPTED / DUPLICATE / REJECTED / PAUSED /
READY_FOR_TRIAL / FAILED, `reason`, `nextKind` (NONE / MANIFEST / FIRMWARE),
`mayRequest`, `nextBlock` (absolute 64-byte block), `committedPages`.
The app continues with `nextKind` / `nextBlock` without a status call. When paused,
ready or failed, `mayRequest` is 0.

**Status** (`FotaStatus`): running and target slot, state, reason, next request,
manifest block of the target slot, unit count, units stored, committed / total pages,
firmware revision and security version from the manifest.

States: IDLE, MANIFEST_NEEDED, FIRMWARE_NEEDED, PAUSED, READY_FOR_TRIAL, FAILED
(ROLLED_BACK and CONFIRMED are reserved for M3).

## How it works

1. **Manifest** (block 0 or 1602, the INACTIVE slot only). Checks in V1.19 order:
   format 0x02, hardware ID, execution address = inactive slot, count 1..800, security
   version >= minimum, padding zero, ECDSA P-256 signature over bytes 0..44.
   Any failure -> FAILED with the reason, before any image request; the existing
   checkpoint is kept.
   - Same manifest as the checkpoint -> continue from the checkpoint.
   - Different (or first) verified manifest -> fresh start: checkpoint "0 pages".
2. **Firmware units**: block = first firmware block + 2 x unit. A unit already stored ->
   DUPLICATE (progress never advances twice); a later unit -> REJECTED OUT_OF_ORDER;
   odd / outside the image / wrong slot -> REJECTED BAD_BLOCK. In each case `nextBlock`
   says what is really needed.
3. **Page commit**: 16 units (or the last unit of the image) -> erase the page, program,
   read back and compare. Up to 2 attempts, else FAILED FLASH_ERROR. Only then the
   checkpoint "N pages committed" is written.
4. **Energy pause**: if `fotaPlatformEnergyOkForFlash()` says no when a unit would complete
   a page, that unit is not stored, the result is PAUSED (no request allowed). When
   GetStatus sees energy again it reports FIRMWARE_NEEDED with the same block.
   So the RAM buffer is never full while waiting for a commit (FOTA-010).
5. **End**: after the last page, SHA-256 over count x 128 bytes is read back from flash
   and compared with the manifest. Match -> checkpoint COMPLETE, READY_FOR_TRIAL.
   Mismatch -> FAILED IMAGE_HASH (kept after reset, never ready).
6. **After a reset** (`Fota_Init`): checkpoint STAGING -> MANIFEST_NEEDED. The app re-reads
   the manifest; same -> resume at first firmware block + 32 x committed pages.
   Units that were only in RAM are lost: at most one page (ERR-004).

## Checkpoint journal (0x0800C000, 2 pages): record definition

12 records of 168 bytes per 2 KiB page. Each record is a full snapshot.

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic 0x4B434646 ("FFCK") |
| 4 | 4 | sequence number (+1 per record) |
| 8 | 1 | record version (1) |
| 9 | 1 | target slot (0 = A, 1 = B) |
| 10 | 1 | staging state: 0 none, 1 STAGING, 2 COMPLETE, 3 FAILED |
| 11 | 1 | reason |
| 12 | 2 | committed pages |
| 14 | 2 | reserved |
| 16 | 16 | reserved for M3 boot state (pending/confirmed slot, minimum security version) |
| 32 | 128 | manifest of the staged image |
| 160 | 4 | CRC-32 of bytes 0..159 |
| 164 | 4 | zero (pad to 21 double words) |

Power safety rules:
- A record counts only with the right magic, version and CRC, read without ECC error.
  The valid record with the highest sequence number wins.
- Records go only into erased positions, one after another. A damaged position is skipped.
- When a page is full, the OTHER page is erased and used. The page holding the latest
  valid record is never erased, so an interrupted write or erase always leaves the
  previous state readable (FOTA-009, ERR-005, MEM-012).
- A checkpoint is reused only for the same target slot and the same verified manifest.

Endurance: one full 100 KiB update writes 51 records = about 5 journal page erases.
At 10,000 erase cycles per page that is about 4,000 full updates.

## Developer decisions (V1.19 leaves these to the developer)

| Item | Decision |
|---|---|
| Work area | caller-owned `FotaWorkArea` passed to every call |
| Journal | 2-page snapshot journal, 168-byte records, CRC-32 + sequence number |
| Manifest after reset | always re-read from Device B (no stored-manifest re-verification) |
| Rejected manifest | FAILED in RAM only; the checkpoint of an earlier transfer is kept |
| Hash failure | persisted (FAILED IMAGE_HASH) until a new manifest starts a fresh attempt |
| Energy pause | unit not stored, re-requested later |
| Hardware ID | 0x0001 (LoraCare V1.0) |
| Minimum security version | 1, fixed in M2; protected anti-rollback storage in M3 |

## PC tests (folder `pc_fota_sim`)

The flash model: 2 KiB page erase, 8-byte programming only onto erased flash, ECC error
on a double word whose write or erase was interrupted, silent single-bit program errors,
a page with a stuck bit, and a power cut at any erase or double-word program with
3 outcomes (not done / half done = garbage with ECC error / done).

Results of the full run (`full_run.log`):

| Test | Result |
|---|---|
| Downloads: 2, 75, 510, 800 units; device running A and running B (B.5) | PASS |
| Manifest rejections (T-11): modified manifest, unsigned, other key, padding, wrong slot, wrong hardware ID, security version 0 - no flash written | PASS |
| Modified image: FAILED IMAGE_HASH after the last page, kept after reset (T-12) | PASS |
| Duplicates, out of order, odd block, filler block, other slot, 64-byte length, firmware before manifest | PASS |
| Same manifest re-read mid-transfer (buffer kept); different manifest = fresh start; tampered manifest mid-transfer keeps the checkpoint | PASS |
| Reset in a partly filled page: resume at first block + 32 x committed (T-15, B.5) | PASS |
| Energy pause before a page commit and resume | PASS |
| Silent bit error found by read-back and rewritten; stuck bit -> FAILED FLASH_ERROR | PASS |
| One power cut at every flash operation x 3 variants: 2 units (228 runs), 75 units (3,996), 510 units (26,664) | PASS |
| Random 1-5 / 1-8 cuts per download: 3,000 + 300 downloads, 9,498 cuts | PASS |
| Mutation check: 3 deliberate engine bugs (checkpoint before programming, erasing the live journal page, no read-back) are each caught | PASS |

Not covered here (step 5 / M3): 64-byte reassembly in the app, real flash timing and
current, the bootloader side (trial boot, confirm, rollback, anti-rollback storage).

### Running the PC tests yourself (optional)

Needs Python with `cryptography` and a C compiler (on Windows e.g. MSYS2 / MinGW gcc):

```
cd pc_fota_sim
python make_test_packages.py ..\..\pc_tool testdata slot_test_A.bin slot_test_B.bin
gcc -O2 -std=c99 -I..\fota_engine -Itestdata -I<micro-ecc>\src test_fota.c flash_sim.c ^
    ..\fota_engine\fota_engine.c ..\fota_engine\fota_sha256.c <micro-ecc>\src\uECC.c -o test_fota
test_fota testdata          (or: test_fota testdata quick)
```
