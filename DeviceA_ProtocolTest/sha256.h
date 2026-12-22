// =====================================================================================
// sha256.h  -  SHA-256 hash ("fingerprint") calculation
//
// How to use it, piece by piece:
//     Sha256Calculation calc;
//     sha256Start(calc);
//     sha256AddBytes(calc, fragment1, 128);
//     sha256AddBytes(calc, fragment2, 128);
//     ...
//     sha256Finish(calc, hash);          // hash = 32 bytes, the fingerprint
//
// Or all at once:   sha256OfBytes(data, length, hash);
//
// The "progress" (8 numbers + byte count) can be saved and restored, so a hash
// calculation can continue after a reset (needed by Device A to resume a download).
// =====================================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

const size_t SHA256_HASH_SIZE_BYTES   = 32;   // size of the result
const size_t SHA256_BLOCK_SIZE_BYTES  = 64;   // SHA-256 works on 64-byte blocks
const size_t SHA256_PROGRESS_NUMBERS  = 8;    // the progress is 8 numbers of 32 bits

// Everything needed while a hash is being calculated
struct Sha256Calculation
{
  uint32_t progress[SHA256_PROGRESS_NUMBERS];      // running result (the "hash state")
  uint64_t totalBytesAdded;                        // how many bytes were added so far
  uint8_t  waitingBytes[SHA256_BLOCK_SIZE_BYTES];  // bytes waiting until a 64-byte block is full
  size_t   waitingCount;                           // how many bytes are waiting (0..63)
};

// Start a new hash calculation
void sha256Start(Sha256Calculation &calc);

// Add more data to the calculation
void sha256AddBytes(Sha256Calculation &calc, const uint8_t data[], size_t length);

// Finish the calculation and write the 32-byte hash into hash[]
void sha256Finish(Sha256Calculation &calc, uint8_t hash[]);

// Calculate the hash of one complete block of data in one call
void sha256OfBytes(const uint8_t data[], size_t length, uint8_t hash[]);

// Copy out the progress so it can be saved in flash.
// Only possible when no bytes are waiting (the bytes added so far are a multiple of 64,
// which is true after every full 128-byte fragment). Returns false otherwise.
bool sha256SaveProgress(const Sha256Calculation &calc,
                        uint32_t savedProgress[], uint64_t &savedByteCount);

// Continue a calculation from progress saved earlier with sha256SaveProgress()
void sha256RestoreProgress(Sha256Calculation &calc,
                           const uint32_t savedProgress[], uint64_t savedByteCount);
