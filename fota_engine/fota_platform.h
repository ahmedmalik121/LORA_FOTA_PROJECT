/* =====================================================================================
 * fota_platform.h  -  what the FOTA engine needs from the device (implemented elsewhere)
 *
 * Device A (M2):   fota_platform_stm32wl.c(pp) in the Arduino app (HAL flash, slot menu)
 * PC simulation:   flash_sim.c (STM32WL flash model with power-cut injection)
 * Bootloader (M3): register-level flash code in the CubeIDE project
 *
 * The engine checks every address itself before calling these functions (MEM-008):
 * it only erases/programs pages of the inactive slot and the two journal pages.
 * ===================================================================================== */
#ifndef FOTA_PLATFORM_H
#define FOTA_PLATFORM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Erase the 2 KiB page that starts at address. Returns 1 on success, 0 on error. */
int fotaPlatformErasePage(uint32_t address);

/* Program length bytes (a multiple of 8) at address (8-byte aligned) onto erased flash.
 * Returns 1 on success, 0 on error. */
int fotaPlatformProgram(uint32_t address, const uint8_t *data, uint32_t length);

/* Read length bytes from address. Returns 1 if read without ECC error, 0 otherwise
 * (an uncorrectable ECC error, e.g. after a write interrupted by a power cut). */
int fotaPlatformRead(uint32_t address, uint8_t *data, uint32_t length);

/* 0 = running from slot A, 1 = running from slot B */
uint8_t fotaPlatformRunningSlot(void);

/* 1 if there is enough stored energy for a flash erase + program + verify now.
 * 0 makes the engine pause before a page commit (V1.19 PWR-006, ERR-008). */
int fotaPlatformEnergyOkForFlash(void);

#ifdef __cplusplus
}
#endif

#endif
