/* =====================================================================================
 * flash_sim.h  -  PC model of the STM32WLE5 flash (256 KiB) with power-cut injection
 *
 * Rules modelled:
 *   - erase in 2 KiB pages (sets all bytes to 0xFF)
 *   - program in 8-byte double words, only onto an erased double word
 *     (anything else is a programming error, like PROGERR / WRPERR on the chip)
 *   - each double word has an ECC state: a double word whose program or erase was cut
 *     by a power failure holds garbage and gives an ECC error when read
 *
 * Power cut: every erase and every double-word program is one "operation". When the
 * operation counter reaches the cut point, the operation ends in one of 3 ways
 *   CUT_BEFORE  : nothing changed
 *   CUT_DURING  : erase: part of the page erased, the rest garbage with ECC errors;
 *                 program: the double word is garbage with an ECC error
 *   CUT_AFTER   : the operation completed
 * and then flashSimCut() is called (the test does a longjmp = "reset").
 * ===================================================================================== */
#ifndef FLASH_SIM_H
#define FLASH_SIM_H

#include <stdint.h>

#define SIM_FLASH_BASE   0x08000000u
#define SIM_FLASH_BYTES  (256u * 1024u)

enum { CUT_BEFORE = 0, CUT_DURING = 1, CUT_AFTER = 2 };

void     flashSimReset(void);                       /* all erased, no ECC errors, counters 0 */
void     flashSimSetCut(uint32_t atOperation, int variant);  /* 0 = no cut */
uint32_t flashSimOperations(void);                  /* operations done so far */
void     flashSimSetRunningSlot(uint8_t slot);
void     flashSimSetEnergy(int ok);
uint8_t *flashSimMemory(uint32_t address);          /* direct view for checks */
int      flashSimEccError(uint32_t address, uint32_t length);
uint32_t flashSimEraseCount(uint32_t pageAddress);  /* endurance statistics */
void     flashSimSeed(uint32_t seed);
/* Silent programming faults (the chip reports success but a bit is wrong, no ECC error):
 *   flashSimSetFaultOnce(n): the n-th operation (a double-word program) writes one wrong bit
 *   flashSimSetBadPage(a):  every program into the page at a writes one wrong bit (stuck bit)
 *   0 = off. Only the engine's read-back check can find these. */
void     flashSimSetFaultOnce(uint32_t atOperation);
void     flashSimSetBadPage(uint32_t pageAddress);

/* Provided by the test: called at the cut point, must not return (longjmp) */
void flashSimCut(void);

#endif
