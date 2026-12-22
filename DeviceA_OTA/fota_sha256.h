/* =====================================================================================
 * fota_sha256.h  -  small SHA-256 in plain C for the FOTA engine (FIPS 180-4)
 * ===================================================================================== */
#ifndef FOTA_SHA256_H
#define FOTA_SHA256_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint32_t state[8];
  uint64_t totalBytes;
  uint8_t  block[64];
  uint32_t blockBytes;
} FotaSha256;

void fotaSha256Start(FotaSha256 *ctx);
void fotaSha256Add(FotaSha256 *ctx, const uint8_t *data, uint32_t length);
void fotaSha256Finish(FotaSha256 *ctx, uint8_t hash[32]);

#ifdef __cplusplus
}
#endif

#endif
