// =====================================================================================
// low_power.h  -  Device A low-power functions (STM32WLE5, STM32duino core)
//
// Low-power Sleep at MSI 1 MHz with the low-power regulator, woken by an RTC alarm
// (32.768 kHz LSE crystal) or earlier by an interrupt that sets a flag (e.g. the radio).
// No radio code and no log printing here.
// =====================================================================================
#pragma once
#include <stdint.h>

// Chip state read just before entering sleep (for one diagnostic line in the log)
struct SleepDiagnostics
{
  bool     valid;          // false until the first sleep
  uint32_t sysClkHz;       // system clock during sleep (should be 1000000)
  bool     lpRegulator;    // low-power regulator active (should be true)
  bool     hsiOn;          // HSI16 running (adds about 150 uA if on)
  bool     hseOn;          // HSE / TCXO running (mA range if on)
  bool     pllOn;          // PLL running
  bool     flashPowerDown; // flash powered down during Low-power Sleep
  uint32_t dbgmcuCr;       // debug-in-low-power bits (should be 0)
};

// Set the system clock to MSI 8 MHz for all work while awake. Call first in setup(), before the
// log, the radio and startLowPower(). Returns false if the system clock is not MSI.
bool setClockTo8MHz();

// Start the RTC on the LSE crystal, attach the alarm interrupt, power the flash down
// during sleep and keep the debug logic out of low-power modes.
// Returns true if the system clock is MSI, so the 1 MHz switch can be used.
bool startLowPower();

// Current RTC time in milliseconds. Keeps counting during sleep (millis() does not).
uint64_t rtcNowMs();

// Low-power Sleep @ 1 MHz until the RTC time wakeRtcMs, or earlier if *wakeEarlyFlag
// becomes true (wakeEarlyFlag may be nullptr). The RTC alarm is the timeout of every sleep.
// Waits for the UART log to finish sending before changing the clock.
void lowPowerSleepUntil(uint64_t wakeRtcMs, volatile bool *wakeEarlyFlag);

// Chip state captured during the last sleep
SleepDiagnostics lastSleepDiagnostics();
