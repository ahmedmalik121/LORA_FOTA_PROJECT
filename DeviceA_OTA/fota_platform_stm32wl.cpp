// =====================================================================================
// fota_platform_stm32wl.cpp  -  fota_platform.h for Device A (STM32WLE5)
//
// Connects the FOTA engine to the flash driver (HAL erase/program with timeouts, ECC-
// checked reads with the NMI handler in flash_driver_stm32wl.cpp).
//
// Second safety net: besides the engine's own checks, every erase/program here must lie
// inside the checkpoint journal (0x0800C000-0x0800CFFF) or the INACTIVE slot. The
// bootloader area, the running slot and the application NVM can never be changed.
// =====================================================================================
#include <Arduino.h>
#include <string.h>
#include "fota_platform.h"
#include "fota_config.h"
#include "flash_driver.h"

const uint32_t JOURNAL_BYTES = FOTA_JOURNAL_PAGES * FOTA_FLASH_PAGE_BYTES;

// Running slot from the vector table address set by the jump stub (0 = A, 1 = B)
uint8_t fotaPlatformRunningSlot(void)
{
  return (SCB->VTOR == FOTA_SLOT_B_ADDR) ? 1u : 0u;
}

// Address range check: journal or inactive slot only
static bool changeAllowed(uint32_t address, uint32_t length)
{
  uint32_t inactive = fotaPlatformRunningSlot() ? FOTA_SLOT_A_ADDR : FOTA_SLOT_B_ADDR;
  bool inJournal = address >= FOTA_JOURNAL_ADDR && length <= JOURNAL_BYTES
                && address - FOTA_JOURNAL_ADDR <= JOURNAL_BYTES - length;
  bool inSlot = address >= inactive && length <= FOTA_SLOT_BYTES
             && address - inactive <= FOTA_SLOT_BYTES - length;
  return inJournal || inSlot;
}

// Erase one 2 KiB page, only inside the journal or the inactive slot
int fotaPlatformErasePage(uint32_t address)
{
  if (!changeAllowed(address, FOTA_FLASH_PAGE_BYTES)) return 0;
  return flashDriverErasePage(address) ? 1 : 0;
}

// Program erased flash in steps of 8 bytes, only inside the journal or the inactive slot
int fotaPlatformProgram(uint32_t address, const uint8_t *data, uint32_t length)
{
  if ((address % FOTA_FLASH_WRITE_BYTES) != 0 || (length % FOTA_FLASH_WRITE_BYTES) != 0) return 0;
  if (!changeAllowed(address, length)) return 0;
  for (uint32_t done = 0; done < length; done += FOTA_FLASH_WRITE_BYTES)
  {
    uint64_t value;
    memcpy(&value, data + done, sizeof(value));          // little-endian, as the CPU reads it
    if (!flashDriverWriteDoubleWord(address + done, value)) return 0;
  }
  return 1;
}

// Read flash. Returns 0 if the flash reported an ECC error (damaged by a power cut)
int fotaPlatformRead(uint32_t address, uint8_t *data, uint32_t length)
{
  // The driver reads 4 bytes at a time; the engine always reads multiples of 4
  if ((address % 4u) != 0 || (length % 4u) != 0) return 0;
  return flashDriverReadChecked(address, data, length) ? 1 : 0;
}

// Enough energy for a page write? Device A does not measure its energy, so always yes. Return 0
// here when the supply is too low, and the engine waits before the next page write.
int fotaPlatformEnergyOkForFlash(void)
{
  return 1;
}
