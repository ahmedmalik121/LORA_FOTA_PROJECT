// =====================================================================================
// flash_driver.h  -  lowest level flash access (STM32WL registers / HAL)
//
// Called by fota_platform_stm32wl.cpp, which checks every address first.
// Implementation: flash_driver_stm32wl.cpp
// =====================================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

// Erase one 2 KB flash page (all bytes become 0xFF). Returns true on success.
bool flashDriverErasePage(uint32_t pageAddress);

// Write one 8-byte double word to an erased place. Returns true on success.
bool flashDriverWriteDoubleWord(uint32_t address, uint64_t value);

// Copy flash bytes into RAM and report whether a flash ECC error (2 or more wrong bits,
// a block damaged by a power cut) happened while reading. address and length must be
// multiples of 4. Returns true if the bytes are good, false if an ECC error was seen.
bool flashDriverReadChecked(uint32_t address, uint8_t destination[], size_t length);

// Install the flash ECC handling (NMI). Call once at start-up.
void flashDriverBegin();
