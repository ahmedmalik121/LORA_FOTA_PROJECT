/* =====================================================================================
 * main.c  -  Milestone 1 jump stub at 0x08000000 (STM32WLE5JC, Wio-E5 custom PCB)
 *
 * Chooses slot A or slot B with the SOS button and jumps to the application there.
 *   SOS button (PB3, pressed = LOW, internal pull-up) held at reset -> slot B
 *   button not pressed                                               -> slot A
 * Before jumping, the stub checks that the chosen slot holds a plausible image
 * (stack pointer in RAM, reset handler inside the slot, Thumb bit set). If it does not,
 * the stub tries the other slot. If neither slot is valid it stops (see stopForever()).
 *
 * This is NOT the Milestone 3 bootloader: no signature check, no pending/confirmed
 * state, no rollback. It only proves that both slot builds boot through a stub.
 *
 * Runs on the reset clock (MSI 4 MHz). Uses only CMSIS register access, no HAL calls,
 * and restores every register it touches before jumping, so the application starts
 * from (almost) reset state.
 *
 * CubeIDE project: STM32WLE5JCIx, STM32Cube project type, no peripherals needed.
 * Replace Core/Src/main.c with this file. In STM32WLE5JCIX_FLASH.ld set
 *   FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 50K
 * so the stub can never grow into the NVM area (0x0800C800) or slot A (0x0800D000).
 * ===================================================================================== */

#include "stm32wlxx.h"
#include <stdint.h>
#include <stdbool.h>

/* ---- Flash map (agreed design) ---- */
#define SLOT_A_START_ADDRESS      0x0800D000UL
#define SLOT_B_START_ADDRESS      0x08026000UL
#define SLOT_SIZE_BYTES           (100UL * 1024UL)

/* ---- RAM range for a valid initial stack pointer (64 KB SRAM) ---- */
#define RAM_START_ADDRESS         0x20000000UL
#define RAM_END_ADDRESS           0x20010000UL

/* ---- Vector table layout ---- */
#define VECTOR_INDEX_STACK_POINTER  0U
#define VECTOR_INDEX_RESET_HANDLER  1U
#define THUMB_BIT                   0x1UL

/* ---- Slot-select button: SOS on PB3, pressed = LOW (schematic: switch to GND) ---- */
#define BUTTON_PORT               GPIOB
#define BUTTON_PIN_NUMBER         3U
#define BUTTON_SETTLE_MS          5U    /* pull-up needs a moment to charge the line */
#define BUTTON_SAMPLE_COUNT       10U   /* debounce: number of samples */
#define BUTTON_SAMPLE_PERIOD_MS   2U    /* time between samples */
#define BUTTON_PRESSED_MIN_COUNT  8U    /* samples that must read LOW to count as pressed */

/* ---- GPIO register field values ---- */
#define GPIO_MODER_FIELD_MASK     0x3UL
#define GPIO_MODER_INPUT          0x0UL
#define GPIO_PUPDR_FIELD_MASK     0x3UL
#define GPIO_PUPDR_PULL_UP        0x1UL
#define GPIO_FIELD_BITS           2U    /* MODER / PUPDR use 2 bits per pin */

/* ---- SysTick used only for polled millisecond delays (no interrupt) ---- */
#define MS_PER_SECOND             1000UL

/* ---- NVIC: number of interrupt enable / pending registers on Cortex-M4 ---- */
#define NVIC_REGISTER_COUNT       8U
#define NVIC_ALL_BITS             0xFFFFFFFFUL

/* Slot numbers */
typedef enum { SLOT_A = 0, SLOT_B = 1 } Slot;

/* ===================================================================================== */

/* Error_Handler is declared in the CubeIDE-generated main.h and may be referenced by
 * generated files; the stub itself never calls it. */
void Error_Handler(void);

static void delayMs(uint32_t ms);
static bool isButtonPressed(void);
static uint32_t slotStartAddress(Slot slot);
static bool isImageValid(uint32_t slotStart);
static void jumpToImage(uint32_t slotStart);
static void startImage(uint32_t stackPointer, uint32_t resetHandler) __attribute__((naked, noreturn));
static void stopForever(void) __attribute__((noreturn));

/* ===================================================================================== */

int main(void)
{
  Slot wanted = isButtonPressed() ? SLOT_B : SLOT_A;
  Slot other  = (wanted == SLOT_A) ? SLOT_B : SLOT_A;

  if (isImageValid(slotStartAddress(wanted))) jumpToImage(slotStartAddress(wanted));
  if (isImageValid(slotStartAddress(other)))  jumpToImage(slotStartAddress(other));

  stopForever();   /* no valid image in either slot */
}

/* Polled delay with SysTick on the core clock (MSI 4 MHz after reset). No interrupt is
 * enabled, and SysTick is switched off again afterwards. */
static void delayMs(uint32_t ms)
{
  SysTick->LOAD = (SystemCoreClock / MS_PER_SECOND) - 1UL;
  SysTick->VAL  = 0UL;
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
  for (uint32_t i = 0; i < ms; i++)
  {
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0UL) { }   /* ends after 1 ms */
  }
  SysTick->CTRL = 0UL;
  SysTick->VAL  = 0UL;
}

/* Read the SOS button with the internal pull-up and a simple debounce.
 * All GPIOB / RCC registers are restored afterwards, so PB3 is back in its reset state
 * (debug function JTDO) when the application starts. */
static bool isButtonPressed(void)
{
  const uint32_t shift = BUTTON_PIN_NUMBER * GPIO_FIELD_BITS;

  uint32_t savedAhb2Enr = RCC->AHB2ENR;
  RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
  (void)RCC->AHB2ENR;                                  /* wait for the clock to be on */

  uint32_t savedModer = BUTTON_PORT->MODER;
  uint32_t savedPupdr = BUTTON_PORT->PUPDR;

  BUTTON_PORT->PUPDR = (savedPupdr & ~(GPIO_PUPDR_FIELD_MASK << shift)) | (GPIO_PUPDR_PULL_UP << shift);
  BUTTON_PORT->MODER = (savedModer & ~(GPIO_MODER_FIELD_MASK << shift)) | (GPIO_MODER_INPUT << shift);

  delayMs(BUTTON_SETTLE_MS);

  uint32_t lowCount = 0;
  for (uint32_t i = 0; i < BUTTON_SAMPLE_COUNT; i++)
  {
    if ((BUTTON_PORT->IDR & (1UL << BUTTON_PIN_NUMBER)) == 0UL) lowCount++;
    delayMs(BUTTON_SAMPLE_PERIOD_MS);
  }

  BUTTON_PORT->MODER = savedModer;
  BUTTON_PORT->PUPDR = savedPupdr;
  RCC->AHB2ENR       = savedAhb2Enr;

  return lowCount >= BUTTON_PRESSED_MIN_COUNT;
}

static uint32_t slotStartAddress(Slot slot)
{
  return (slot == SLOT_A) ? SLOT_A_START_ADDRESS : SLOT_B_START_ADDRESS;
}

/* A slot holds a plausible image if its vector table has a stack pointer inside RAM and
 * a Thumb reset-handler address inside the slot. An erased slot (0xFFFFFFFF) fails. */
static bool isImageValid(uint32_t slotStart)
{
  const volatile uint32_t *vectors = (const volatile uint32_t *)slotStart;
  uint32_t stackPointer = vectors[VECTOR_INDEX_STACK_POINTER];
  uint32_t resetHandler = vectors[VECTOR_INDEX_RESET_HANDLER];
  uint32_t resetTarget  = resetHandler & ~THUMB_BIT;

  bool stackPointerOk = (stackPointer > RAM_START_ADDRESS) && (stackPointer <= RAM_END_ADDRESS);
  bool thumbBitOk     = (resetHandler & THUMB_BIT) != 0UL;
  bool insideSlot     = (resetTarget >= slotStart) && (resetTarget < slotStart + SLOT_SIZE_BYTES);
  return stackPointerOk && thumbBitOk && insideSlot;
}

/* Leave the core as close to reset state as possible, point VTOR at the image and start it. */
static void jumpToImage(uint32_t slotStart)
{
  const volatile uint32_t *vectors = (const volatile uint32_t *)slotStart;
  uint32_t stackPointer = vectors[VECTOR_INDEX_STACK_POINTER];
  uint32_t resetHandler = vectors[VECTOR_INDEX_RESET_HANDLER];

  __disable_irq();

  SysTick->CTRL = 0UL;                                   /* SysTick off, no pending tick */
  SysTick->VAL  = 0UL;
  SCB->ICSR     = SCB_ICSR_PENDSTCLR_Msk;

  for (uint32_t i = 0; i < NVIC_REGISTER_COUNT; i++)     /* no interrupt enabled or pending */
  {
    NVIC->ICER[i] = NVIC_ALL_BITS;
    NVIC->ICPR[i] = NVIC_ALL_BITS;
  }

  SCB->VTOR = slotStart;                                 /* the image also sets this itself */
  __DSB();
  __ISB();

  __enable_irq();                                        /* reset state: interrupts enabled */
  startImage(stackPointer, resetHandler);
}

/* Load the image's stack pointer and branch to its reset handler.
 * Naked: no compiler-generated code uses the stack after MSP changes. */
static void startImage(uint32_t stackPointer __attribute__((unused)), uint32_t resetHandler __attribute__((unused)))
{
  __asm volatile (
    "msr msp, r0  \n"   /* r0 = stackPointer */
    "bx  r1       \n"   /* r1 = resetHandler (Thumb bit set) */
  );
}

/* Neither slot holds a valid image: nothing can be started. Sleep until reset
 * (press RST or power-cycle after flashing a slot). */
static void stopForever(void)
{
  __disable_irq();
  for (;;)
  {
    __WFI();
  }
}

void Error_Handler(void)
{
  stopForever();
}
