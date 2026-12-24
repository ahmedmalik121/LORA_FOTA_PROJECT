# lfota.py v2: LoRa FOTA package tool (manifest 0x02, V1.19)

Status: tested on PC (30/30 self-test checks; signatures and hashes also checked with micro-ecc
and the Device A SHA-256 code). Not yet used with a real Arduino build or on hardware.

## Install (once)

```
pip install cryptography
```

## Usage (Windows cmd)

```
:: 1. Once per project: key pair. Make a NEW one before delivery (the old key was shared in chat).
python lfota.py keygen --out keys

:: 2. Each release: build slot A (0x0800D000) and slot B (0x08026000) in Arduino IDE, then
python lfota.py sign --key keys\signing_key.pem --slot-a app_A.bin --slot-b app_B.bin ^
       --hw-id 0x0001 --revision 1 --security-version 1 --out release_r1
::   release_r1\fota_package_r1.bin   the combined package, exactly 205,056 bytes
::   release_r1\fw_package.h          the same bytes for the Device B sketch (bench)

:: 3. Check a package the way Device A will
python lfota.py verify --pub keys\public_key.pem --hw-id 0x0001 --min-security 1 release_r1\fota_package_r1.bin

:: 4. Show manifests and block numbers (no key needed)
python lfota.py info release_r1\fota_package_r1.bin

:: 5. Self-test of the tool
python test_lfota.py
```

`sign` refuses an image that does not fit (padded size over 102,400 bytes), whose stack pointer is
not in RAM, or whose reset vector is outside its slot. That last check catches a slot B build
given as slot A, and the reverse. After building, `sign` re-checks the whole package (length,
region offsets, every Device A check) before writing it.

## Test packages for the rejection tests (T-11)

```
python lfota.py tamper --in release_r1\fota_package_r1.bin --mode image      --out bad_image.bin
python lfota.py tamper --in release_r1\fota_package_r1.bin --mode manifest   --out bad_manifest.bin
python lfota.py tamper --in release_r1\fota_package_r1.bin --mode unsigned   --out bad_unsigned.bin
python lfota.py tamper --in release_r1\fota_package_r1.bin --mode padding    --out bad_padding.bin
python lfota.py tamper --in release_r1\fota_package_r1.bin --mode swap-slots --out bad_slot.bin
python lfota.py export-header --in bad_image.bin --note "slot B image modified" --out fw_package.h
```

`--slot A` or `--slot B` picks the region to break (default B). Two more rejection cases are made
with `sign` itself, because they need a valid signature:

| Case | How | Device A rejects because |
|---|---|---|
| Modified image | `tamper --mode image` | SHA-256 differs (checked before activation) |
| Modified manifest | `tamper --mode manifest` (revision + 1) | signature invalid |
| Unsigned | `tamper --mode unsigned` | signature invalid |
| Non-zero manifest padding | `tamper --mode padding` | padding check |
| Wrong slot | `tamper --mode swap-slots` | execution address is not the inactive slot |
| Signed with another key | `sign` with a second key | signature invalid |
| Wrong hardware ID | `sign ... --hw-id 0x0002` | hardware ID check |
| Rollback | `sign ... --security-version 0` | security version below the minimum |
| Small image (B.5) | `sign` a small .bin | (accepted: only manifest + few units are read) |

## Package format (V1.19 Section 4.1 and Appendix B.1)

One file of 205,056 bytes = two regions of 102,528 bytes.

| Region | Bytes | Manifest blocks | First firmware block |
|---|---|---|---|
| Slot A | 0 .. 102,527 | 0, 1 | 2 |
| Slot B | 102,528 .. 205,055 | 1,602, 1,603 | 1,604 |

Region = manifest (128 B) + image zero-padded to a multiple of 128 B + zero filler.
Block *i* starts at byte 64 x *i*. The filler is not hashed and is never requested.

Manifest (128 bytes, little-endian):

| Offset | Size | Field | Value |
|---|---|---|---|
| 0 | 1 | format version | 0x02 |
| 1 | 2 | hardware ID | `--hw-id` |
| 3 | 2 | firmware revision | `--revision` |
| 5 | 2 | security version | `--security-version` (anti-rollback) |
| 7 | 2 | fragment count | padded image / 128, 1..800 |
| 9 | 4 | linked execution address | 0x0800D000 (A) or 0x08026000 (B) |
| 13 | 32 | SHA-256 | over count x 128 image bytes, padding included |
| 45 | 64 | signature | ECDSA P-256, raw r and s (32 B each, big-endian), over SHA-256 of bytes 0..44 |
| 109 | 19 | padding | all zero, not signed |

The signature format is the one micro-ecc's `uECC_verify()` takes:
hash = SHA-256(manifest[0..44]), signature = manifest[45..108].

## Values chosen by the developer (V1.19 leaves them open)

- Hardware ID **0x0001** = LoraCare V1.0 PCB (Wio-E5, STM32WLE5JC). The client's RAK3172 board
  gets its own ID later.
- Firmware revision and security version both start at **1**. Raise the security version only
  for a release that must block older images.
- `fw_package.h` is a bench shortcut so Device B can serve a package without the web upload
  (which is out of scope for now).
