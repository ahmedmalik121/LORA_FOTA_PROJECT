// =====================================================================================
// sha256.cpp  -  see sha256.h. Follows the official standard FIPS 180-4.
// The short names a..h, K and the rotate/shift steps are the names used in that standard.
// =====================================================================================
#include "sha256.h"
#include <string.h>

// 64 fixed constants defined by the SHA-256 standard
static const uint32_t K[64] = {
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
};

// Starting values of the progress, defined by the SHA-256 standard
static const uint32_t START_VALUES[SHA256_PROGRESS_NUMBERS] = {
  0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19
};

const size_t  LENGTH_FIELD_SIZE_BYTES = 8;     // the total length is stored in the last 8 bytes
const uint8_t PADDING_FIRST_BYTE      = 0x80;  // padding starts with a single 1 bit
const unsigned BITS_PER_BYTE          = 8;

// Rotate a 32-bit number right by "count" bits
static uint32_t rotateRight(uint32_t value, unsigned count)
{
  return (value >> count) | (value << (32 - count));
}

// Mix one full 64-byte block into the progress (the core of SHA-256)
static void processBlock(uint32_t progress[], const uint8_t block[])
{
  // Expand the 16 input words of the block into 64 words
  uint32_t words[64];
  for (int i = 0; i < 16; i++)
  {
    words[i] = ((uint32_t)block[4 * i] << 24) | ((uint32_t)block[4 * i + 1] << 16) |
               ((uint32_t)block[4 * i + 2] << 8) | (uint32_t)block[4 * i + 3];
  }
  for (int i = 16; i < 64; i++)
  {
    uint32_t s0 = rotateRight(words[i - 15], 7) ^ rotateRight(words[i - 15], 18) ^ (words[i - 15] >> 3);
    uint32_t s1 = rotateRight(words[i - 2], 17) ^ rotateRight(words[i - 2], 19) ^ (words[i - 2] >> 10);
    words[i] = words[i - 16] + s0 + words[i - 7] + s1;
  }

  // 64 rounds of mixing on 8 working values a..h
  uint32_t a = progress[0], b = progress[1], c = progress[2], d = progress[3];
  uint32_t e = progress[4], f = progress[5], g = progress[6], h = progress[7];
  for (int i = 0; i < 64; i++)
  {
    uint32_t sum1   = rotateRight(e, 6) ^ rotateRight(e, 11) ^ rotateRight(e, 25);
    uint32_t choose = (e & f) ^ (~e & g);
    uint32_t temp1  = h + sum1 + choose + K[i] + words[i];
    uint32_t sum0   = rotateRight(a, 2) ^ rotateRight(a, 13) ^ rotateRight(a, 22);
    uint32_t major  = (a & b) ^ (a & c) ^ (b & c);
    uint32_t temp2  = sum0 + major;
    h = g; g = f; f = e; e = d + temp1;
    d = c; c = b; b = a; a = temp1 + temp2;
  }

  // Add the result of this block to the progress
  progress[0] += a; progress[1] += b; progress[2] += c; progress[3] += d;
  progress[4] += e; progress[5] += f; progress[6] += g; progress[7] += h;
}

// Start a new hash calculation
void sha256Start(Sha256Calculation &calc)
{
  memcpy(calc.progress, START_VALUES, sizeof(START_VALUES));
  calc.totalBytesAdded = 0;
  calc.waitingCount = 0;
}

// Add data: collect bytes until 64 are waiting, then process them as one block
void sha256AddBytes(Sha256Calculation &calc, const uint8_t data[], size_t length)
{
  calc.totalBytesAdded += length;
  for (size_t i = 0; i < length; i++)
  {
    calc.waitingBytes[calc.waitingCount] = data[i];
    calc.waitingCount++;
    if (calc.waitingCount == SHA256_BLOCK_SIZE_BYTES)
    {
      processBlock(calc.progress, calc.waitingBytes);
      calc.waitingCount = 0;
    }
  }
}

// Finish: add the standard padding (a 1 bit, zeros, total length in bits) and output the hash
void sha256Finish(Sha256Calculation &calc, uint8_t hash[])
{
  uint64_t totalBits = calc.totalBytesAdded * BITS_PER_BYTE;

  // Padding starts with one 1 bit
  calc.waitingBytes[calc.waitingCount] = PADDING_FIRST_BYTE;
  calc.waitingCount++;

  // If there is no room left for the 8-byte length, fill this block with zeros and process it
  if (calc.waitingCount > SHA256_BLOCK_SIZE_BYTES - LENGTH_FIELD_SIZE_BYTES)
  {
    while (calc.waitingCount < SHA256_BLOCK_SIZE_BYTES) calc.waitingBytes[calc.waitingCount++] = 0;
    processBlock(calc.progress, calc.waitingBytes);
    calc.waitingCount = 0;
  }

  // Zeros up to the length field, then the total length in bits (highest byte first)
  while (calc.waitingCount < SHA256_BLOCK_SIZE_BYTES - LENGTH_FIELD_SIZE_BYTES)
  {
    calc.waitingBytes[calc.waitingCount++] = 0;
  }
  for (size_t i = 0; i < LENGTH_FIELD_SIZE_BYTES; i++)
  {
    calc.waitingBytes[SHA256_BLOCK_SIZE_BYTES - 1 - i] = (uint8_t)(totalBits >> (BITS_PER_BYTE * i));
  }
  processBlock(calc.progress, calc.waitingBytes);
  calc.waitingCount = 0;

  // The hash is the 8 progress numbers written out as 32 bytes (highest byte first)
  for (size_t i = 0; i < SHA256_PROGRESS_NUMBERS; i++)
  {
    hash[4 * i]     = (uint8_t)(calc.progress[i] >> 24);
    hash[4 * i + 1] = (uint8_t)(calc.progress[i] >> 16);
    hash[4 * i + 2] = (uint8_t)(calc.progress[i] >> 8);
    hash[4 * i + 3] = (uint8_t)(calc.progress[i]);
  }
}

// Hash of one complete block of data in one call
void sha256OfBytes(const uint8_t data[], size_t length, uint8_t hash[])
{
  Sha256Calculation calc;
  sha256Start(calc);
  sha256AddBytes(calc, data, length);
  sha256Finish(calc, hash);
}

// Copy out the progress (only when no bytes are waiting)
bool sha256SaveProgress(const Sha256Calculation &calc,
                        uint32_t savedProgress[], uint64_t &savedByteCount)
                        {
  if (calc.waitingCount != 0) return false;
  for (size_t i = 0; i < SHA256_PROGRESS_NUMBERS; i++) savedProgress[i] = calc.progress[i];
  savedByteCount = calc.totalBytesAdded;
  return true;
}

// Continue from saved progress
void sha256RestoreProgress(Sha256Calculation &calc,
                           const uint32_t savedProgress[], uint64_t savedByteCount)
                           {
  for (size_t i = 0; i < SHA256_PROGRESS_NUMBERS; i++) calc.progress[i] = savedProgress[i];
  calc.totalBytesAdded = savedByteCount;
  calc.waitingCount = 0;
}
