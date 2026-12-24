// =====================================================================================
// package_store.cpp  -  see package_store.h  (ESP32)
// =====================================================================================
#include <Arduino.h>
#include <Preferences.h>
#include <string.h>
#include "mbedtls/sha256.h"
#include "package_store.h"
#include "lfota_protocol.h"
#include "fw_package.h"          // made by lfota.py sign (copy from the release folder)

static_assert(FW_PACKAGE_SIZE == PACKAGE_BYTES, "fw_package.h must hold exactly 205,056 bytes");

// ---- NVS (non-volatile storage) names ----
const char *const NVS_NAMESPACE   = "lfota";
const char *const NVS_KEY_PACKAGE = "pkgid";    // fingerprint of the last package seen
const char *const NVS_KEY_NEW_FW  = "newfw";    // New Firmware Available flag
const char *const NVS_KEY_SEQ     = "pkgseq";   // package number (0..63)
const uint8_t     PACKAGE_SEQ_COUNT = 64;
const size_t      FINGERPRINT_BYTES = 8;        // first 8 bytes of SHA-256
const size_t      SHA256_BYTES      = 32;

static Preferences nvs;
static uint8_t fingerprint[FINGERPRINT_BYTES];
static bool packageReady      = false;   // complete package can be served
static bool newFwAvailable    = false;   // New Firmware Available flag (RAM copy)
static bool nvsWritePending   = false;   // RAM flag differs from NVS copy
static bool newSinceLastStart = false;
static uint8_t sequence = 0;            // package number

// Write the flag to NVS now
static void saveNewFwFlag()
{
  nvs.putBool(NVS_KEY_NEW_FW, newFwAvailable);
  nvsWritePending = false;
}

// Called once at start-up: is the package in fw_package.h new, or the same as before?
//
//   1. Fingerprint = first 8 bytes of the SHA-256 of the whole file.
//   2. Compare it with the fingerprint saved in NVS (kept during a restart or power cut).
//        different -> new package: number + 1, New Firmware flag set, all saved in NVS
//        same      -> only a restart: number and flag are restored as they were
//   The very first package ever gets number 0.
//
// This is only bookkeeping ("same file or not"), not security. The signature is checked by
// Device A.
bool packageStoreBegin()
{
  uint8_t hash[SHA256_BYTES];
  mbedtls_sha256(FW_PACKAGE, FW_PACKAGE_SIZE, hash, 0);     // 0 = SHA-256 (not SHA-224)
  memcpy(fingerprint, hash, FINGERPRINT_BYTES);

  nvs.begin(NVS_NAMESPACE, false);
  uint8_t stored[FINGERPRINT_BYTES] = {};
  size_t storedLength = nvs.getBytes(NVS_KEY_PACKAGE, stored, sizeof(stored));
  newSinceLastStart = (storedLength != FINGERPRINT_BYTES)
                   || (memcmp(stored, fingerprint, FINGERPRINT_BYTES) != 0);
  sequence = nvs.getUChar(NVS_KEY_SEQ, 0);
  if (newSinceLastStart)
  {
    // A package Device B has not offered before: advertise it.
    // The very first package keeps number 0; later ones count up.
    if (storedLength == FINGERPRINT_BYTES) sequence = (uint8_t)((sequence + 1) % PACKAGE_SEQ_COUNT);
    nvs.putUChar(NVS_KEY_SEQ, sequence);
    nvs.putBytes(NVS_KEY_PACKAGE, fingerprint, FINGERPRINT_BYTES);
    newFwAvailable = true;
    saveNewFwFlag();
  }
  else
  {
    // Same package as before the reboot: keep the flag as it was
    newFwAvailable = nvs.getBool(NVS_KEY_NEW_FW, true);
  }
  packageReady = true;     // fw_package.h is complete by construction (length checked above)
  return true;
}

// Is a complete package available?
bool packageIsReady()
{
  return packageReady;
}

// Copy bytes of the package file. The range was already checked by checkRead() in block_server.cpp.
void packageCopy(uint32_t offset, uint8_t destination[], size_t length)
{
  memcpy(destination, &FW_PACKAGE[offset], length);
}

// Is the package still announced as new?
bool newFirmwareFlag()
{
  return newFwAvailable;
}

// Clear the New Firmware flag in RAM only. Writing NVS is slow and this runs while an answer is
// being built, so packageStoreService() saves it after the answer was sent.
void clearNewFirmwareFlag()
{
  if (!newFwAvailable) return;
  newFwAvailable = false;
  nvsWritePending = true;        // written by packageStoreService() after the response
}

// Save a changed flag to NVS. Called when no answer is waiting to be sent.
void packageStoreService()
{
  if (nvsWritePending) saveNewFwFlag();
}

// Package number (0..63), goes up with every new package
uint8_t packageSequence()
{
  return sequence;
}

// SHA-256 of the package
const uint8_t *packageFingerprint()
{
  return fingerprint;
}

// Was the package new at this start-up?
bool packageIsNewSinceLastStart()
{
  return newSinceLastStart;
}

// Serial command 'u': as if a new file is being uploaded. No package, flag cleared.
void simulateReplacementStart()
{
  packageReady = false;          // nothing served while a replacement arrives
  newFwAvailable = false;
  saveNewFwFlag();
}

// Serial command 'n': as if a new file was stored completely. Package ready, flag set,
// number + 1. The file itself stays the same.
void simulateReplacementDone()
{
  packageReady = true;           // a completed replacement sets the flag again
  newFwAvailable = true;
  sequence = (uint8_t)((sequence + 1) % PACKAGE_SEQ_COUNT);   // a new package number
  nvs.putUChar(NVS_KEY_SEQ, sequence);
  saveNewFwFlag();
}
