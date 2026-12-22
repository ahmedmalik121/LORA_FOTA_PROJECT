# DeviceA_OTA v2.1: Device A FOTA application (M2 step 5)

Status (21 Dec 2026): **v2 bench-tested on the LoraCare V1.0 PCB with Device B v4.1: all M2
tests passed** (results below). v2.1 = v2 + log fixes, reset cause and -705 radio diagnostics
(PC-tested; not yet run on hardware).

## Hardware results (v2, 21 Dec 2026, bench cycle 200 ms, 510-unit image, packages r1..r5)

| Test | Result |
|---|---|
| Full download, 128-byte reads | PASS (r1, r2, r3) |
| Mixed 128 / 2 x 64 + manifest as 2 x 64 | PASS (r3, r4, r5); 767 requests = no retry at -83 dBm |
| Power cut on Device A: mid-page (x3), right after a page commit, during the manifest check | PASS: always resumed at first block + 32 x committed pages |
| Reset, then continue with a different read mode | PASS |
| Different signed manifest -> fresh start; same package after complete -> READY, no download | PASS |
| Package replaced during download (`u` pause, `n` resume) | PASS |
| Device B power cut during download | PASS (Device A retried, then continued) |
| Unsigned package | FAILED SIGNATURE at the manifest, no firmware read |
| Package for the wrong slot (swap-slots) | FAILED EXEC_ADDRESS at the manifest, no firmware read; detected through the package number (flag still set) |
| Modified image | full download, then FAILED IMAGE_HASH; never ready |
| Good package after a failed one | fresh start, verified |

Measured (48 MHz): manifest check incl. ECDSA (micro-ecc) 240-258 ms; page commit (erase,
program, read back 2 KiB, checkpoint) 27-28 ms; last page + SHA-256 of 65,280 bytes 130-131 ms.
Responses end 90 ms (128) / 56 ms (64) after the request (Device B log). Lost responses: 0 at
-80..-87 dBm; 20 of 787 (2.5 %) at -92..-98 dBm, all retried.
Open: RadioLib -705 when no response arrives (sleep RX path); v2.1 logs details and reports it
as "no response".

## What it does

Every cycle Device A sends one request to Device B:
- `APP_REQ` when no update runs, or a FOTA read (`REQ_128`, or `REQ_64` halves) when it runs.
- The first application byte is A_STATUS: bit 0 FOTA in progress, bit 1 FOTA failed.

From Device B's B_STATUS byte:
- **New package** = New Firmware Available rises 0 -> 1, or the package number
  (bits 2..7, protocol v1 rev 1.1) changes. Device A then reads the manifest of its inactive
  slot. File bytes in that same response are not used.
- **Package Ready = 0** (Device B is replacing the package): FOTA reads pause.

Every complete 128-byte unit goes to the FOTA engine (`Fota_SubmitUnit`). The result says
what to read next. 64-byte halves are joined in RAM first.

At the end, the engine checks the image SHA-256 and reports **READY_FOR_TRIAL**. Installing
the image (trial boot, confirm, rollback) is Milestone 3. In M2 Device A logs the result and
keeps A_STATUS = in progress (V1.19: cleared only after activation).

After a reset the engine resumes from its checkpoint. Device A reads the manifest again,
then continues at first firmware block + 32 x committed pages.

## Setup (complete folder: only your two key-related files must be copied)

1. **Device A key:** copy `pc tool new\keys\ota_public_key.h` into this folder (overwrite).
   The placeholder stops the build with a message until you do.
2. **Device B package:** copy `pc tool new\release_r1\fw_package.h` into `DeviceB_OTA`
   (overwrite the placeholder). Both files must come from the same key.
3. **Device B:** upload `DeviceB_OTA` v4.1 (new: package number, exact flag-clearing rule).
4. **Device A flash:** the tester was uploaded as "Full flash at 0x08000000", which overwrote
   the jump stub. Recommended clean start:
   - STM32CubeProgrammer: connect (Mode: Under reset), **Full chip erase**, disconnect.
   - Put the M1 jump stub back at 0x08000000, the same way as in M1.
   - Arduino IDE: Board LoRa-E5 mini, **App flash slot: Slot A**, upload `DeviceA_OTA`.
   - The log must show `Running from slot: A, new image goes to slot B (VTOR 0x800D000)`.
5. Libraries as before: RadioLib 8.x, STM32RTC, micro-ecc (`micro-ecc-lfota.zip`).

## Settings (top of DeviceA_OTA.ino)

| Setting | Default | Meaning |
|---|---|---|
| `CYCLE_PERIOD_MS` | 200 | bench speed; 10000 = design |
| `FIRMWARE_READ_SIZE` | `READ_ALWAYS_128` | or `READ_ALWAYS_64`, `READ_MIXED` (even units 128, odd 2 x 64) |
| `MANIFEST_AS_TWO_64` | false | true = manifest as 2 x 64 bytes |
| `A_APP_DATA_BYTES` | 15 | free app bytes after A_STATUS: 15 = full-size packets |
| `START_FRESH_AT_BOOT` | false | true = erase FOTA checkpoints at start-up. **Keep false for power-cut tests** |
| `LOG_ENABLED` | true | false for current measurements |

To repeat a full download with the same package, set `START_FRESH_AT_BOOT = true`, upload,
then type `n` on Device B. Set it back to false afterwards. Otherwise the engine remembers
the finished image: it reports READY_FOR_TRIAL at once and downloads nothing.

## Bench tests

| # | Test | How | Pass when |
|---|---|---|---|
| 1 | Full download | defaults; Device B fresh package (or `n`) | `IMAGE COMPLETE AND VERIFIED`, 510 units, 32 pages |
| 2 | Power cut x 3 (T-15, ERR-004) | remove power (or press reset) at: (a) right after `manifest OK`, (b) between page commits, e.g. `progress` shows ~37 units, (c) ~300 units. Power on again each time | start-up line shows `MANIFEST_NEEDED, committed pages N`; after `manifest OK` the next block is 1604 + 32 x N; final image verified |
| 3 | Package replaced during download (B-FW-009/011) | type `u` on Device B, wait for `no package` on A, then `n` | A pauses, then `NEW FIRMWARE AVAILABLE`, manifest re-read, same manifest -> continues where it was; image verified |
| 4 | Mixed reads + split manifest (B.5) | `READ_MIXED`, `MANIFEST_AS_TWO_64 = true`, `START_FRESH_AT_BOOT = true` once | image verified |
| 5 | Rejections (T-11) | Device B serves a bad package (below), then your good one again | unsigned / modified manifest -> `UPDATE FAILED reason: SIGNATURE` at once; swapped slots -> `EXEC_ADDRESS`; modified image -> downloads all, then `IMAGE_HASH`. A_STATUS shows FAILED. Good package after it -> update runs |

Bad packages for test 5 (in `pc tool new`):
```
python lfota.py tamper --in release_r1\fota_package_r1.bin --mode unsigned   --out bad_unsigned.bin
python lfota.py tamper --in release_r1\fota_package_r1.bin --mode swap-slots --out bad_slot.bin
python lfota.py tamper --in release_r1\fota_package_r1.bin --mode image      --out bad_image.bin
python lfota.py export-header --in bad_unsigned.bin --note "TEST: unsigned" --out bad_unsigned_fw_package.h
```
Copy one of them over `DeviceB_OTA\fw_package.h` and upload Device B. Device B sees a new
fingerprint, so the package number goes up and Device A notices it. Afterwards, copy your
good `release_r1\fw_package.h` back.

Please send the Device A log of each test. For test 1, also send the summary block:
manifest check time (ECDSA at 48 MHz), slowest page commit, lost responses.

## PC test record (folder `pc_tests\device_a_sim` in the step 5 zip)

The real sketch, FOTA engine and Device B block server, with your 510-unit package:

| Scenario | Result |
|---|---|
| S1 clean download, 128 | image verified, 511 FOTA reads |
| S2 mixed 128 / 2 x 64 + split manifest, 5 % loss | verified (49 lost responses retried) |
| S3 resets after the manifest, at unit 37, at 200 reads, + power cut inside a page erase | verified after 4 resets |
| S4 64-byte reads, 3 % loss, same package replaced mid-download | pause, manifest re-read, verified |
| S5 a different package (revision 2) arrives mid-download | fresh start, revision 2 verified |
| S6 unsigned package, then a good one | FAILED SIGNATURE, then good one verified |
| S7 package for the wrong slot | FAILED EXEC_ADDRESS, nothing written |
| S8 modified image | FAILED IMAGE_HASH |
| S9 running from slot B (same package, B.5) | slot A image verified |
| S10 different package mid-download + reset right after | verified |

S5 and S6 failed on the first run. That led to Device B v4.1 and protocol v1 rev 1.1
(package number, flag cleared only after a manifest read of the current package).

## Files

| File | Purpose |
|---|---|
| DeviceA_OTA.ino | cycle, requests, half joining, status bits, B_STATUS handling, log |
| fota_engine.* fota_config.h fota_platform.h fota_sha256.* | FOTA engine (identical to the PC-tested copy) |
| fota_platform_stm32wl.cpp | engine -> flash driver; second range check (journal + inactive slot only) |
| flash_driver.h / flash_driver_stm32wl.cpp | HAL erase/program, ECC-checked read + NMI handler (from v1) |
| radio_link.* low_power.* | unchanged from v1 |
| lfota_protocol.h | identical to Device B's (rev 1.1) |
| ota_public_key.h | placeholder: replace with yours |

Removed from v1: ota_update, nvm_progress, flash_store, signature_check, sha256,
ota_protocol.h, flash_map.h (Option A design, replaced by the engine).
