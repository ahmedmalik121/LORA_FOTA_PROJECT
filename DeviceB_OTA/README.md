# Device B v4.1: LoRa FOTA block server (protocol v1 rev 1.1)

v4.1 (21 Dec 2026): B_STATUS bits 2..7 = package number (+1 per complete package stored);
New Firmware Available is cleared only by a firmware read AFTER a manifest read of the current
package (V1.19 B-FW-011 "following manifest retrieval"). v4 passed its bench test; v4.1 passed
the same PC tests plus the Device A simulation. Re-run DeviceA_ProtocolTest once after upload.

Status of v4: compiled and tested on PC only (block server: 25/25 checks; full simulated download
with DeviceA_ProtocolTest: 16/16). The RadioLib part was not compiled here (no ESP32
toolchain in that environment). **Ready for bench test, not yet tested on hardware.**

## Setup

Copy your `pc tool new\release_r1\fw_package.h` over the placeholder `fw_package.h`
(the placeholder stops the build with a message). Then open `DeviceB_OTA.ino` in Arduino IDE (same board, esp32 core 3.3.x,
RadioLib 8.x as before) and upload. Compiling takes longer than before because
`fw_package.h` holds 205,056 bytes.

`fw_package.h` here is a BENCH package: your `slot_test_A.bin` / `slot_test_B.bin`, hw 0x0001,
revision 1, security 1 (image SHA-256 slot A 41a31f0a..., slot B 293d4852...), but signed with a
temporary key, not yours. Device B and DeviceA_ProtocolTest never check signatures, so it is fine
for step 3. Before the real Device A test (step 5) replace it with your own
`pc tool new\release_r1\fw_package.h` (Device A will check the signature with your key).

`radio_link.h` / `radio_link.cpp` are unchanged from v3.

## Serial commands (Serial Monitor, 115200, type a letter and press Enter)

| Command | Simulates | Effect |
|---|---|---|
| `n` | a new package has been stored | Package Ready + New Firmware Available set, FOTA monitor reset |
| `u` | a replacement upload has started | No package: every FOTA read gets FOTA_REJECT NO_PACKAGE |
| `s` | | print status and counters |
| `r` | | reset counters |

`u` and `n` only change RAM and the NVS flag. After a reset Device B serves `fw_package.h` again.

## Bench test with DeviceA_ProtocolTest

1. Upload Device B v4, open its Serial Monitor, type `n`.
2. Upload `DeviceA_ProtocolTest` to Device A as a normal sketch (no bootloader, default
   address). Open Tera Term on the TTL converter (PA2), 115200.
3. Device A runs part 1 (15 protocol checks), then part 2: downloads the slot B image
   (510 units at 200 ms intervals, about 2.5 minutes) and checks its SHA-256.
4. Optional: during part 2, type `u` on Device B, wait for Device A to print
   "pausing", then type `n`. Device A must resume and still pass.
5. Expected end of Device A log: `RESULT: 16 passed, 0 failed`, slowest response under
   100 ms, `ALL PASSED`. Device B's last status line should show `SUCCESS`.

Send both logs (Device A Tera Term + Device B Serial Monitor, at least the last 2 blocks).

## Behaviour (protocol spec v1)

- Answers APP_REQ / FOTA_REQ_64 / FOTA_REQ_128; ignores anything else (no response).
- Read rules in order: no package -> NO_PACKAGE; past end of file -> OUT_OF_FILE;
  odd 128-byte index -> ODD_INDEX; crosses region -> CROSSES_REGION.
- B_STATUS (first app byte): bit 0 New Firmware Available, bit 1 Package Ready.
  Followed by `B_APP_DATA_BYTES` (15) test bytes 00 01 02 ..., so every response is full size.
- New Firmware Available is set for a new package (a `fw_package.h` with a different SHA-256
  than the last start, or command `n`), stays set through manifest reads (blocks 0, 1, 1602,
  1603) and is cleared by the first other read. Kept in NVS across Device B resets; the NVS
  write happens after the response, so it never delays it.
- Reply starts `REPLY_DELAY_MS` (5 ms) after the request arrives; the log shows when it ended.
  A response ending later than 100 ms is counted as "late".
