// =====================================================================================
// radio_link.cpp  -  see radio_link.h. Radio settings are the same as Milestone 1.
// Board: custom PCB with Seeed Wio-E5 / LoRa-E5-HF (STM32WLE5JC).
// =====================================================================================
#include <Arduino.h>
#include <RadioLib.h>
#include "radio_link.h"
#include "low_power.h"

static_assert(RADIOLIB_ERR_NONE == RADIO_OK, "RADIO_OK must be RadioLib's no-error code");

// ---- Radio settings (agreed design, must match Device B exactly) ----
const uint32_t RF_FREQUENCY_HZ      = RADIOLIB_UNIT_MEGA(868);   // 868 MHz
const uint32_t RF_BANDWIDTH_HZ      = RADIOLIB_UNIT_KILO(125);   // 125 kHz
const uint8_t  RF_SPREADING_FACTOR  = 5;                         // SF5
const uint8_t  RF_CODING_RATE_DENOM = 5;                         // CR 4/5
const uint8_t  RF_SYNC_WORD         = RADIOLIB_LORA_SYNC_WORD_PRIVATE;  // 0x12
const int8_t   RF_TX_POWER_DBM      = 14;                        // +14 dBm, as in Milestone 1
const uint16_t RF_PREAMBLE_SYMBOLS  = 8;                         // preamble length

// ---- HP amplifier: optimal settings for +14 dBm ----
// RadioLib's STM32WLx::setOutputPower() always configures the HP amplifier for +22 dBm
// (paDutyCycle 0x04, hpMax 0x07) and only lowers the power register, so the amplifier
// draws almost the same current at any lower power. The STM32WL reference manual (RM0453)
// / SX1262 datasheet "optimal PA settings" table gives, for +14 dBm on HP:
//   paDutyCycle 0x02, hpMax 0x02, power register +22 dBm.
// Only used when RF_TX_POWER_DBM == 14. Do not change these values without measuring the
// output power: wrong PA settings can damage the radio.
const bool    USE_OPTIMAL_HP_PA_14DBM       = true;
const int8_t  OPTIMAL_HP_PA_TARGET_DBM      = 14;
const uint8_t OPTIMAL_HP_PA_14DBM_DUTY      = 0x02;
const uint8_t OPTIMAL_HP_PA_14DBM_HP_MAX    = 0x02;
const int8_t  OPTIMAL_HP_PA_14DBM_POWER_REG = 22;    // value written to SetTxParams

// ---- CPU sleep while the radio works ----
const uint32_t RADIO_GUARD_MS = 50;      // extra time before the RTC wakes the CPU if a radio interrupt never comes
const uint32_t US_PER_MS      = 1000;    // RadioLib times are in microseconds
// Radio interrupts that wake the CPU while receiving: packet received, or receive timeout
const RadioLibIrqFlags_t RX_WAKE_IRQ_MASK = (1UL << RADIOLIB_IRQ_RX_DONE) | (1UL << RADIOLIB_IRQ_TIMEOUT);

bool cpuSleepsWhileRadioBusy = false;    // set by startRadio()
static RadioDiagnostics diagnostics = {};
volatile bool radioIrqFired  = false;    // set by the radio interrupt

// The radio object built into the STM32WL (created once, never deleted)
STM32WLx radio = new STM32WLx_Module();

// RF switch of the Wio-E5 / LoRa-E5-HF module: PA4 = RF_CTRL1, PA5 = RF_CTRL2.
// No MODE_TX_LP entry: the -HF module has only the HP output, so RadioLib uses HP for all powers.
const uint32_t rfSwitchPins[] = {PA4, PA5, RADIOLIB_NC, RADIOLIB_NC, RADIOLIB_NC};
const Module::RfSwitchMode_t rfSwitchTable[] = {
  {STM32WLx::MODE_IDLE,  {LOW,  LOW }},
  {STM32WLx::MODE_RX,    {HIGH, LOW }},
  {STM32WLx::MODE_TX_HP, {LOW,  HIGH}},
  END_OF_MODE_TABLE,
};

// Radio interrupt (send done, packet received, receive timeout): only sets a flag
static void onRadioIrq()
{
  radioIrqFired = true;
}

// Send a packet. The CPU sleeps at 1 MHz until the radio's send-done interrupt
// (the RTC wakes it after the time on air + RADIO_GUARD_MS if the interrupt never comes).
static int16_t transmitWhileSleeping(const uint8_t data[], size_t length)
{
  // Wake the radio first (blocking transmit() does the same; startTransmit() does not)
  int16_t result = radio.standby();
  if (result != RADIOLIB_ERR_NONE) return result;

  radioIrqFired = false;
  result = radio.startTransmit(data, length);
  if (result != RADIOLIB_ERR_NONE) return result;

  uint32_t timeOnAirMs = (uint32_t)(radio.getTimeOnAir(length) / US_PER_MS);
  lowPowerSleepUntil(rtcNowMs() + timeOnAirMs + RADIO_GUARD_MS, &radioIrqFired);

  bool sendDone = radioIrqFired;
  result = radio.finishTransmit();             // clear the interrupt, radio to standby
  if (!sendDone) return RADIOLIB_ERR_TX_TIMEOUT;
  return result;
}

// Receive one packet within timeoutMs. The CPU sleeps at 1 MHz until the radio's
// packet-received or receive-timeout interrupt. Returns RADIOLIB_ERR_RX_TIMEOUT on timeout.
//
// -705 NOTE (M2 bench, 21 Dec 2026): when no packet arrived, radio.standby() after the
// receive timeout returned RADIOLIB_ERR_SPI_CMD_TIMEOUT (-705) while the next cycle always
// worked. Likely cause: the SX126x status byte still reports "command timeout" right after
// an RX timeout and RadioLib turns that status into -705. This case is therefore reported
// as a plain RX timeout (no response); the details are kept in lastRadioDiagnostics() so
// the log shows them, until confirmed on hardware.
static int16_t receiveWhileSleeping(uint8_t buffer[], size_t maxLength, uint32_t timeoutMs)
{
  int16_t result = radio.standby();
  if (result != RADIOLIB_ERR_NONE) return result;

  radioIrqFired = false;
  uint32_t timeoutRaw = radio.calculateRxTimeout((RadioLibTime_t)timeoutMs * US_PER_MS);
  result = radio.startReceive(timeoutRaw, RADIOLIB_IRQ_RX_DEFAULT_FLAGS, RX_WAKE_IRQ_MASK, 0);
  if (result != RADIOLIB_ERR_NONE) return result;

  uint64_t startRtcMs = rtcNowMs();               // millis() stops while the CPU sleeps
  lowPowerSleepUntil(rtcNowMs() + timeoutMs + RADIO_GUARD_MS, &radioIrqFired);

  diagnostics.valid = true;
  diagnostics.irqFired = radioIrqFired;
  diagnostics.irqFlags = (uint16_t)radio.getIrqFlags();
  diagnostics.standbyResult = RADIOLIB_ERR_NONE;
  diagnostics.waitMs = (uint32_t)(rtcNowMs() - startRtcMs);

  if (!radioIrqFired || (diagnostics.irqFlags & RADIOLIB_SX126X_IRQ_TIMEOUT))
  {
    // no packet: receive timeout, or no interrupt at all (RTC safety wake-up)
    result = radio.standby();
    diagnostics.standbyResult = result;
    if (result != RADIOLIB_ERR_NONE && result != RADIOLIB_ERR_SPI_CMD_TIMEOUT) return result;
    return RADIOLIB_ERR_RX_TIMEOUT;
  }
  return radio.readData(buffer, maxLength);    // also reports CRC / header errors
}

RadioDiagnostics lastRadioDiagnostics()
{
  return diagnostics;
}

// Set up the RF switch and configure the radio
int16_t startRadio(bool cpuSleepsDuringRadio)
{
  cpuSleepsWhileRadioBusy = cpuSleepsDuringRadio;
  radio.setRfSwitchTable(rfSwitchPins, rfSwitchTable);

  ConfigLoRa_t settings;
  settings.frequency       = RF_FREQUENCY_HZ;
  settings.bandwidth       = RF_BANDWIDTH_HZ;
  settings.spreadingFactor = RF_SPREADING_FACTOR;
  settings.codingRate      = RF_CODING_RATE_DENOM;
  settings.syncWord        = RF_SYNC_WORD;
  settings.power           = RF_TX_POWER_DBM;
  settings.preambleLength  = RF_PREAMBLE_SYMBOLS;

  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V7;   // the Wio-E5 has a 1.7 V TCXO
  int16_t result = radio.begin(settings);
  if (result != RADIOLIB_ERR_NONE) return result;

  // Replace RadioLib's +22 dBm HP amplifier configuration with the optimal one for +14 dBm.
  // Must come after begin(), which sets the default configuration.
  if (USE_OPTIMAL_HP_PA_14DBM && (RF_TX_POWER_DBM == OPTIMAL_HP_PA_TARGET_DBM))
  {
    // Qualified call: STM32WLx hides this SX126x overload with its own setOutputPower(power)
    result = radio.SX126x::setOutputPower(OPTIMAL_HP_PA_14DBM_POWER_REG,
                                          OPTIMAL_HP_PA_14DBM_DUTY,
                                          OPTIMAL_HP_PA_14DBM_HP_MAX,
                                          RADIOLIB_SX126X_PA_CONFIG_SX1262);
    if (result != RADIOLIB_ERR_NONE) return result;
  }

  // The radio interrupt wakes the CPU from sleep. Only attached when used:
  // the blocking transmit()/receive() calls check the interrupt themselves.
  if (cpuSleepsWhileRadioBusy) radio.setDio1Action(onRadioIrq);
  return result;
}

// Send one request, then wait for one reply
ExchangeResult sendAndWaitForReply(const uint8_t request[], size_t requestLength,
                                   uint8_t reply[], size_t replyMaxLength, size_t &replyLength,
                                   uint32_t timeoutMs, float &rssi, float &snr, int16_t &radioErrorCode)
                                   {
  replyLength = 0;
  rssi = 0;
  snr  = 0;
  diagnostics.valid = false;

  // 1. Send the request
  radioErrorCode = cpuSleepsWhileRadioBusy ? transmitWhileSleeping(request, requestLength)
                                           : radio.transmit(request, requestLength);
  if (radioErrorCode != RADIOLIB_ERR_NONE) return EXCHANGE_SEND_FAILED;

  // 2. Wait for the reply (RadioLib stops waiting after timeoutMs)
  radioErrorCode = cpuSleepsWhileRadioBusy ? receiveWhileSleeping(reply, replyMaxLength, timeoutMs)
                                           : radio.receive(reply, replyMaxLength, timeoutMs);
  if (radioErrorCode == RADIOLIB_ERR_RX_TIMEOUT) return EXCHANGE_NO_REPLY;
  if (radioErrorCode != RADIOLIB_ERR_NONE)       return EXCHANGE_RECEIVE_FAILED;

  // 3. Reply received: read its length and the signal quality
  replyLength = radio.getPacketLength();
  rssi = radio.getRSSI();
  snr  = radio.getSNR();
  return EXCHANGE_OK;
}

// Put the radio to sleep
int16_t sleepRadio()
{
  return radio.sleep();
}