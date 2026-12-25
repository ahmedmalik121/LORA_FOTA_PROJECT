// =====================================================================================
// low_power.cpp  -  see low_power.h
// =====================================================================================
#include <Arduino.h>
#include <STM32RTC.h>
#include "low_power.h"

// ---- Settings ----
const uint32_t AWAKE_MSI_RANGE           = RCC_MSIRANGE_7;  // MSI 8 MHz while awake
const uint32_t SLEEP_MSI_RANGE           = RCC_MSIRANGE_4;  // MSI 1 MHz (Low-power Sleep needs <= 2 MHz)
const uint32_t MS_PER_SECOND_LP          = 1000;            // RTC alarm: seconds + milliseconds
const uint32_t REGULATOR_SWITCH_MAX_LOOPS = 1000;           // bounded wait for the LP regulator flag
const uint32_t HSI_READY_MAX_LOOPS       = 10000;           // bounded wait for HSI16 after wake-up

// ---- State ----
STM32RTC &rtc = STM32RTC::getInstance();
bool     clockSwitchAllowed = false;   // true if the system clock is MSI (checked at start-up)
uint32_t fastMsiRange       = 0;       // MSI range while awake (8 MHz), restored after sleep
volatile bool rtcAlarmFired = false;   // set by the RTC alarm interrupt
SleepDiagnostics diagnostics = {};     // chip state during the last sleep

// RTC alarm interrupt: only sets a flag
static void onRtcAlarm(void *)
{
  rtcAlarmFired = true;
}

// Change the MSI range while MSI is the system clock. The HAL updates the flash
// wait states, SystemCoreClock and the SysTick reload value.
static bool setMsiRange(uint32_t msiRange)
{
  RCC_OscInitTypeDef oscillator = {};
  oscillator.OscillatorType      = RCC_OSCILLATORTYPE_MSI;
  oscillator.MSIState            = RCC_MSI_ON;
  oscillator.MSIClockRange       = msiRange;
  oscillator.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
  oscillator.PLL.PLLState        = RCC_PLL_NONE;
  return HAL_RCC_OscConfig(&oscillator) == HAL_OK;
}

// Set the clock used while awake. The board package starts the chip with a faster MSI clock.
bool setClockTo8MHz()
{
  if (__HAL_RCC_GET_SYSCLK_SOURCE() != RCC_SYSCLKSOURCE_STATUS_MSI) return false;
  return setMsiRange(AWAKE_MSI_RANGE);
}

// Read the clock / regulator / oscillator state from the RCC and PWR registers
static void captureDiagnostics()
{
  diagnostics.valid       = true;
  diagnostics.sysClkHz    = SystemCoreClock;
  diagnostics.lpRegulator = READ_BIT(PWR->SR2, PWR_SR2_REGLPF) != 0;
  diagnostics.hsiOn       = READ_BIT(RCC->CR, RCC_CR_HSIRDY) != 0;
  diagnostics.hseOn       = READ_BIT(RCC->CR, RCC_CR_HSEON) != 0;
  diagnostics.pllOn       = READ_BIT(RCC->CR, RCC_CR_PLLON) != 0;
#ifdef PWR_CR1_FPDS
  diagnostics.flashPowerDown = READ_BIT(PWR->CR1, PWR_CR1_FPDS) != 0;
#endif
  diagnostics.dbgmcuCr    = DBGMCU->CR;
}

// Start the RTC and its alarm, and prepare the chip for a low sleep current
bool startLowPower()
{
  clockSwitchAllowed = (__HAL_RCC_GET_SYSCLK_SOURCE() == RCC_SYSCLKSOURCE_STATUS_MSI);
  fastMsiRange       = __HAL_RCC_GET_MSI_RANGE();

  rtc.setClockSource(STM32RTC::LSE_CLOCK);   // accurate, keeps running in sleep
  rtc.begin();
  rtc.attachInterrupt(onRtcAlarm);

#ifdef PWR_CR1_FPDS
  SET_BIT(PWR->CR1, PWR_CR1_FPDS);           // power the flash down during Low-power Sleep
#endif
  // Keep the debug logic out of low-power modes (it adds current if left enabled)
#ifdef DBGMCU_CR_DBG_SLEEP
  CLEAR_BIT(DBGMCU->CR, DBGMCU_CR_DBG_SLEEP);
#endif
#ifdef DBGMCU_CR_DBG_STOP
  CLEAR_BIT(DBGMCU->CR, DBGMCU_CR_DBG_STOP);
#endif
#ifdef DBGMCU_CR_DBG_STANDBY
  CLEAR_BIT(DBGMCU->CR, DBGMCU_CR_DBG_STANDBY);
#endif
  return clockSwitchAllowed;
}

// RTC time in milliseconds (keeps counting during sleep)
uint64_t rtcNowMs()
{
  uint32_t subSecondsMs = 0;
  time_t seconds = rtc.getEpoch(&subSecondsMs);
  return (uint64_t)seconds * MS_PER_SECOND_LP + subSecondsMs;
}

// Sleep until wakeRtcMs or until *wakeEarlyFlag becomes true:
//   1. set the RTC alarm   2. wait for the log, slow down to 1 MHz, low-power regulator
//   3. sleep               4. back to 8 MHz
void lowPowerSleepUntil(uint64_t wakeRtcMs, volatile bool *wakeEarlyFlag)
{
  // RTC alarm at the wake-up time (ms resolution): the timeout of this sleep
  rtcAlarmFired = false;
  rtc.setAlarmEpoch((time_t)(wakeRtcMs / MS_PER_SECOND_LP),
                    STM32RTC::MATCH_DHHMMSS,
                    (uint32_t)(wakeRtcMs % MS_PER_SECOND_LP));

  // The UART must be idle before the clock changes. If Serial was never used
  // (log switched off), flush() returns at once.
  Serial.flush();

  // HSI16 is left running by the core (LPUART1 kernel clock) and costs about 150 uA
  // in sleep. Nothing needs it while sleeping, so stop it and restart it on wake-up.
  bool hsiWasOn = (READ_BIT(RCC->CR, RCC_CR_HSION) != 0) &&
                  (__HAL_RCC_GET_SYSCLK_SOURCE() != RCC_SYSCLKSOURCE_STATUS_HSI);
  if (hsiWasOn) CLEAR_BIT(RCC->CR, RCC_CR_HSION);

  // 8 MHz -> 1 MHz, then the low-power regulator
  bool slowClock = clockSwitchAllowed && setMsiRange(SLEEP_MSI_RANGE);
  if (slowClock)
  {
    HAL_PWREx_EnableLowPowerRunMode();
    for (uint32_t i = 0; (i < REGULATOR_SWITCH_MAX_LOOPS) && !READ_BIT(PWR->SR2, PWR_SR2_REGLPF); i++)
    {
    }
  }
  uint32_t regulator = slowClock ? PWR_LOWPOWERREGULATOR_ON : PWR_MAINREGULATOR_ON;

  captureDiagnostics();
  HAL_SuspendTick();                           // no 1 ms SysTick wake-ups

  // Sleep until the RTC alarm or the wake-early flag. Interrupts are masked around the
  // flag check so an interrupt just before WFI is not missed (a pending one still ends WFI).
  while (true)
  {
    __disable_irq();
    bool wakeEarly = (wakeEarlyFlag != nullptr) && *wakeEarlyFlag;
    if (rtcAlarmFired || wakeEarly)
    {
      __enable_irq();
      break;
    }
    HAL_PWR_EnterSLEEPMode(regulator, PWR_SLEEPENTRY_WFI);
    __enable_irq();                            // let the pending interrupt run
  }

  HAL_ResumeTick();

  // Back to the main regulator and the awake clock for the radio, SHA-256 and the log
  if (slowClock)
  {
    HAL_PWREx_DisableLowPowerRunMode();
    setMsiRange(fastMsiRange);
  }
  if (hsiWasOn)
  {
    SET_BIT(RCC->CR, RCC_CR_HSION);
    for (uint32_t i = 0; (i < HSI_READY_MAX_LOOPS) && !READ_BIT(RCC->CR, RCC_CR_HSIRDY); i++)
    {
    }
  }
  rtc.disableAlarm();
}

// Chip state during the last sleep, for the log
SleepDiagnostics lastSleepDiagnostics()
{
  return diagnostics;
}
