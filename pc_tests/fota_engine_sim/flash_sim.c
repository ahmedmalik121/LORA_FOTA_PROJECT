/* =====================================================================================
 * flash_sim.c  -  see flash_sim.h. Also implements fota_platform.h for the PC tests.
 * ===================================================================================== */
#include <string.h>
#include "flash_sim.h"
#include "fota_platform.h"
#include "fota_config.h"

#define DOUBLE_WORDS   (SIM_FLASH_BYTES / 8u)
#define PAGES          (SIM_FLASH_BYTES / FOTA_FLASH_PAGE_BYTES)

static uint8_t  memory[SIM_FLASH_BYTES];
static uint8_t  eccBad[DOUBLE_WORDS];      /* 1 = uncorrectable ECC error */
static uint32_t eraseCounts[PAGES];
static uint32_t operations = 0;
static uint32_t cutAt = 0;
static int      cutVariant = CUT_BEFORE;
static uint8_t  runningSlot = 0;
static int      energyOk = 1;
static uint32_t rng = 12345;
static uint32_t faultOnceAt = 0;
static uint32_t badPage = 0;

static uint32_t nextRandom(void)
{
  rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
  return rng;
}

void flashSimSeed(uint32_t seed) { rng = seed ? seed : 1u; }
void flashSimSetFaultOnce(uint32_t atOperation) { faultOnceAt = atOperation; }
void flashSimSetBadPage(uint32_t pageAddress) { badPage = pageAddress; }

void flashSimReset(void)
{
  memset(memory, 0xFF, sizeof(memory));
  memset(eccBad, 0, sizeof(eccBad));
  memset(eraseCounts, 0, sizeof(eraseCounts));
  operations = 0;
  cutAt = 0;
  energyOk = 1;
  faultOnceAt = 0;
  badPage = 0;
}

void flashSimSetCut(uint32_t atOperation, int variant) { cutAt = atOperation; cutVariant = variant; }
uint32_t flashSimOperations(void) { return operations; }
void flashSimSetRunningSlot(uint8_t slot) { runningSlot = slot; }
void flashSimSetEnergy(int ok) { energyOk = ok; }
uint8_t *flashSimMemory(uint32_t address) { return &memory[address - SIM_FLASH_BASE]; }
uint32_t flashSimEraseCount(uint32_t pageAddress)
{
  return eraseCounts[(pageAddress - SIM_FLASH_BASE) / FOTA_FLASH_PAGE_BYTES];
}

int flashSimEccError(uint32_t address, uint32_t length)
{
  uint32_t first = (address - SIM_FLASH_BASE) / 8u;
  uint32_t last = (address - SIM_FLASH_BASE + length - 1u) / 8u;
  uint32_t i;
  for (i = first; i <= last; i++) if (eccBad[i]) return 1;
  return 0;
}

static void garbageDoubleWord(uint32_t index)
{
  uint32_t i;
  for (i = 0; i < 8; i++) memory[index * 8u + i] = (uint8_t)nextRandom();
  eccBad[index] = 1;
}

/* Count one operation; at the cut point apply the cut variant and "reset" */
static int operationStarts(void)
{
  operations++;
  return cutAt != 0 && operations == cutAt;
}

int fotaPlatformErasePage(uint32_t address)
{
  uint32_t offset = address - SIM_FLASH_BASE;
  uint32_t firstDw = offset / 8u;
  uint32_t i;
  if (address < SIM_FLASH_BASE || offset >= SIM_FLASH_BYTES || (offset % FOTA_FLASH_PAGE_BYTES) != 0u) return 0;
  if (operationStarts())
  {
    if (cutVariant == CUT_DURING)
    {
      /* Partly erased: each double word either erased or garbage with ECC error */
      for (i = 0; i < FOTA_FLASH_PAGE_BYTES / 8u; i++)
      {
        if (nextRandom() & 1u) { memset(&memory[(firstDw + i) * 8u], 0xFF, 8); eccBad[firstDw + i] = 0; }
        else garbageDoubleWord(firstDw + i);
      }
    }
    else if (cutVariant == CUT_AFTER)
    {
      memset(&memory[offset], 0xFF, FOTA_FLASH_PAGE_BYTES);
      memset(&eccBad[firstDw], 0, FOTA_FLASH_PAGE_BYTES / 8u);
    }
    eraseCounts[offset / FOTA_FLASH_PAGE_BYTES]++;
    flashSimCut();
  }
  memset(&memory[offset], 0xFF, FOTA_FLASH_PAGE_BYTES);
  memset(&eccBad[firstDw], 0, FOTA_FLASH_PAGE_BYTES / 8u);
  eraseCounts[offset / FOTA_FLASH_PAGE_BYTES]++;
  return 1;
}

int fotaPlatformProgram(uint32_t address, const uint8_t *data, uint32_t length)
{
  uint32_t offset = address - SIM_FLASH_BASE;
  uint32_t done;
  if (address < SIM_FLASH_BASE || (offset % 8u) != 0u || (length % 8u) != 0u
      || offset + length > SIM_FLASH_BYTES) return 0;
  for (done = 0; done < length; done += 8u)
  {
    uint32_t dw = (offset + done) / 8u;
    uint32_t i;
    /* The chip refuses to program a double word that is not erased */
    if (eccBad[dw]) return 0;
    for (i = 0; i < 8; i++) if (memory[dw * 8u + i] != 0xFF) return 0;
    if (operationStarts())
    {
      if (cutVariant == CUT_DURING) garbageDoubleWord(dw);
      else if (cutVariant == CUT_AFTER) memcpy(&memory[dw * 8u], data + done, 8);
      flashSimCut();
    }
    memcpy(&memory[dw * 8u], data + done, 8);
    if ((faultOnceAt != 0 && operations == faultOnceAt)
        || (badPage != 0 && (address + done) / FOTA_FLASH_PAGE_BYTES == badPage / FOTA_FLASH_PAGE_BYTES))
    {
      memory[dw * 8u] ^= 0x01;                  /* silent single-bit error */
    }
  }
  return 1;
}

int fotaPlatformRead(uint32_t address, uint8_t *data, uint32_t length)
{
  uint32_t offset = address - SIM_FLASH_BASE;
  if (address < SIM_FLASH_BASE || offset + length > SIM_FLASH_BYTES) return 0;
  memcpy(data, &memory[offset], length);
  return !flashSimEccError(address, length);
}

uint8_t fotaPlatformRunningSlot(void) { return runningSlot; }
int fotaPlatformEnergyOkForFlash(void) { return energyOk; }
