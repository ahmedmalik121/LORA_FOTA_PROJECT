// =====================================================================================
// package_store.h  -  the one stored firmware package and its two flags (Device B)
//
// The package is opaque: 205,056 bytes that Device B serves by offset, never parsed.
// Bench version: the package comes from fw_package.h (made by lfota.py) and is built
// into the sketch. Web upload / HTTPS download will replace that source later; the
// functions below stay the same.
//
// Flags (protocol spec section 5 and 8):
//   PACKAGE_READY     : a complete 205,056-byte package is stored (B-FW-009)
//   NEW_FW_AVAILABLE  : set when a new complete package is stored, cleared at Device A's
//                       first firmware block request after it read a manifest (B-FW-011)
//   package number    : 0..63, +1 per complete package stored (protocol v1 rev 1.1)
// Both are kept in ESP32 non-volatile storage (NVS), so they survive a Device B reboot.
// A new fw_package.h (different SHA-256) counts as a new package at the next start.
// =====================================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

// Call once at start-up. Computes the package fingerprint and restores the flags.
// Returns true if the package is the right length.
bool packageStoreBegin();

// True if a complete package can be served now
bool packageIsReady();

// Copy length bytes starting at file offset into destination. The caller checks the range.
void packageCopy(uint32_t offset, uint8_t destination[], size_t length);

// New Firmware Available flag. clearNewFirmwareFlag() only changes RAM (fast, safe to call
// before a response); the NVS copy is written later by packageStoreService().
bool newFirmwareFlag();
void clearNewFirmwareFlag();

// Write pending flag changes to NVS. Call from loop() AFTER the response has been sent,
// never between receiving a request and answering it (an NVS write can take milliseconds).
void packageStoreService();

// Package number 0..63: +1 for every complete package stored (B_STATUS bits 2..7).
// Lets Device A see a replacement even while New Firmware Available is still set.
uint8_t packageSequence();

// First 8 bytes of the package SHA-256 (to identify it in the log)
const uint8_t *packageFingerprint();

// True once after packageStoreBegin() if this package was not seen before
bool packageIsNewSinceLastStart();

// ---- Bench test controls (serial commands in the sketch) ----
// Simulate the start of a replacement upload: package not ready, both flags 0
void simulateReplacementStart();
// Simulate the end of a replacement upload: package ready and New Firmware Available set
void simulateReplacementDone();
