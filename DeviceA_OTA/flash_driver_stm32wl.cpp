// =====================================================================================
// flash_driver_stm32wl.cpp  -  see flash_driver.h (STM32WLE5)
//
// Waits: HAL_FLASH_Program() and HAL_FLASHEx_Erase() wait for the flash with a timeout
// (FLASH_TIMEOUT_VALUE in the HAL, 1000 ms), so no wait here can hang.
//
// ECC: every 8-byte flash block has an error check. One wrong bit is corrected by the
// hardware. Two or more wrong bits (e.g. a write or erase cut by a power loss) cannot be
// corrected: the value read is garbage and the chip raises an NMI. The Arduino core's
// default NMI handler is an endless loop, so this file has its own handler:
//   - during flashDriverReadChecked(): it only sets a flag and clears the error; the read
//     reports "damaged" and the calling code throws the data away and repairs the area
//   - anywhere else (e.g. inside the running firmware): it resets the chip, because that
//     cannot be repaired safely.
// =====================================================================================
#include <Arduino.h>
#include <string.h>
#include "flash_driver.h"
#include "fota_config.h"

const uint32_t DEVICE_FLASH_START_ADDRESS = 0x08000000;   // first byte of flash
const uint32_t FLASH_PAGE_SIZE_BYTES      = FOTA_FLASH_PAGE_BYTES;  // 2 KB erase page

const uint32_t ERASE_DONE_NO_ERROR = 0xFFFFFFFF;   // HAL_FLASHEx_Erase() page error value when all went well
const size_t   READ_WORD_BYTES     = 4;            // flash is read 32 bits at a time

static volatile bool     checkedReadActive = false;   // true while flashDriverReadChecked() reads
static volatile bool     eccErrorSeen      = false;   // set by the NMI handler
static volatile uint32_t lastEccRegister   = 0;       // FLASH->ECCR at the last ECC error (for debugging)

// NMI: a flash ECC error with 2 or more wrong bits. Only sets flags (or resets the chip).
extern "C" void NMI_Handler(void)
{
  uint32_t eccRegister = FLASH->ECCR;
  if (((eccRegister & FLASH_ECCR_ECCD) != 0) && checkedReadActive)
  {
    lastEccRegister = eccRegister;
    eccErrorSeen    = true;
    FLASH->ECCR     = eccRegister;   // writing 1 to ECCD (and ECCC) clears them
    return;
  }
  NVIC_SystemReset();                // ECC error outside a checked read, or another NMI source
}

// Clear old error flags so the HAL does not report an error from an earlier operation
static void clearFlashErrorFlags()
{
#if defined(FLASH_FLAG_SR_ERRORS)
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS);
#elif defined(FLASH_FLAG_ALL_ERRORS)
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
#endif
}

// Forget an ECC error that was left from before the reset
void flashDriverBegin()
{
  checkedReadActive = false;
  eccErrorSeen      = false;
  FLASH->ECCR       = FLASH->ECCR;   // clear an ECC error left from before the reset
}

// Erase one 2 KB page
bool flashDriverErasePage(uint32_t pageAddress)
{
  if (HAL_FLASH_Unlock() != HAL_OK) return false;
  clearFlashErrorFlags();

  FLASH_EraseInitTypeDef erase = {};
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Page      = (pageAddress - DEVICE_FLASH_START_ADDRESS) / FLASH_PAGE_SIZE_BYTES;
  erase.NbPages   = 1;
  uint32_t pageError = 0;
  HAL_StatusTypeDef result = HAL_FLASHEx_Erase(&erase, &pageError);   // waits with a timeout

  HAL_FLASH_Lock();
  return (result == HAL_OK) && (pageError == ERASE_DONE_NO_ERROR);
}

// Write 8 bytes to erased flash
bool flashDriverWriteDoubleWord(uint32_t address, uint64_t value)
{
  if (HAL_FLASH_Unlock() != HAL_OK) return false;
  clearFlashErrorFlags();
  HAL_StatusTypeDef result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address, value);  // waits with a timeout
  HAL_FLASH_Lock();
  return result == HAL_OK;
}

// Read flash and report an ECC error instead of stopping the chip
bool flashDriverReadChecked(uint32_t address, uint8_t destination[], size_t length)
{
  eccErrorSeen      = false;
  checkedReadActive = true;
  __DSB();
  for (size_t i = 0; i < length; i += READ_WORD_BYTES)
  {
    uint32_t word = *(volatile const uint32_t *)(address + i);   // an ECC error here raises the NMI
    memcpy(&destination[i], &word, READ_WORD_BYTES);
  }
  __DSB();                           // make sure a pending NMI has run before the flag is read
  __ISB();
  checkedReadActive = false;
  return !eccErrorSeen;
}
