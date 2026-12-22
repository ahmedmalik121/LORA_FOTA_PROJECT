// =====================================================================================
// radio_link.cpp  -  see radio_link.h. Pins and radio settings are the same as Milestone 1.
// =====================================================================================
#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include "radio_link.h"

static_assert(RADIOLIB_ERR_NONE == RADIO_OK, "RADIO_OK must be RadioLib's no-error code");

// ---- SPI pins (shield D13 / D12 / D11) ----
const int PIN_SPI_SCK      = 18;   // SPI clock
const int PIN_SPI_MISO     = 19;   // SPI data from radio
const int PIN_SPI_MOSI     = 23;   // SPI data to radio

// ---- SX1262 shield control pins ----
const int PIN_LORA_NSS     = 5;    // shield D7: SPI chip select
const int PIN_LORA_BUSY    = 4;    // shield D3: radio busy signal
const int PIN_LORA_DIO1    = 26;   // shield D5: radio interrupt
const int PIN_LORA_RESET   = 27;   // shield A0: radio reset
const int PIN_ANT_SW_POWER = 25;   // shield D8: antenna switch power, must be HIGH

// ---- Radio settings (agreed design, must match Device A exactly) ----
const uint32_t RF_FREQUENCY_HZ      = RADIOLIB_UNIT_MEGA(868);   // 868 MHz
const uint32_t RF_BANDWIDTH_HZ      = RADIOLIB_UNIT_KILO(125);   // 125 kHz
const uint8_t  RF_SPREADING_FACTOR  = 5;                         // SF5
const uint8_t  RF_CODING_RATE_DENOM = 5;                         // CR 4/5
const uint8_t  RF_SYNC_WORD         = RADIOLIB_LORA_SYNC_WORD_PRIVATE;  // 0x12
const int8_t   RF_TX_POWER_DBM      = 22;  // bench value from Milestone 1; lower it for the final setup
const uint16_t RF_PREAMBLE_SYMBOLS  = 8;   // preamble length

// TCXO: SX1262MB2CAS has a TCXO (1.7 V); SX1262MB2DAS has a crystal (use VoltageNone)
const RadioLibTCXOVoltage_t TCXO_VOLTAGE = RadioLibTCXOVoltage_t::Voltage1V7;

// The radio object (created once at start-up, never deleted)
SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RESET, PIN_LORA_BUSY, SPI);

// Set to true by the radio interrupt; read and cleared by isRadioEventWaiting()
volatile bool radioEventFlag = false;

// Radio interrupt: only sets a flag (rule: ISRs only set flags)
void IRAM_ATTR onRadioInterrupt()
{
  radioEventFlag = true;
}

// Power the antenna switch, start SPI and configure the radio
int16_t startRadio()
{
  pinMode(PIN_ANT_SW_POWER, OUTPUT);
  digitalWrite(PIN_ANT_SW_POWER, HIGH);

  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_LORA_NSS);

  radio.tcxoVoltage = TCXO_VOLTAGE;

  ConfigLoRa_t settings;
  settings.frequency       = RF_FREQUENCY_HZ;
  settings.bandwidth       = RF_BANDWIDTH_HZ;
  settings.spreadingFactor = RF_SPREADING_FACTOR;
  settings.codingRate      = RF_CODING_RATE_DENOM;
  settings.syncWord        = RF_SYNC_WORD;
  settings.power           = RF_TX_POWER_DBM;
  settings.preambleLength  = RF_PREAMBLE_SYMBOLS;

  int16_t result = radio.begin(settings);     // also enables DIO2 as RF switch control
  if (result != RADIOLIB_ERR_NONE) return result;

  radio.setIrqAction(onRadioInterrupt);
  return RADIOLIB_ERR_NONE;
}

// Put the radio in continuous receive mode
int16_t startListening()
{
  radioEventFlag = false;                     // forget the flag left by the last send
  return radio.startReceive();
}

// True once when the radio has signalled an event
bool isRadioEventWaiting()
{
  if (!radioEventFlag) return false;
  radioEventFlag = false;
  return true;
}

// Copy the received packet into buffer and read RSSI / SNR
int16_t readReceivedPacket(uint8_t buffer[], size_t maxLength,
                           size_t &receivedLength, float &rssi, float &snr)
                           {
  receivedLength = radio.getPacketLength();   // RadioLib: must be called before readData()
  int16_t result = radio.readData(buffer, maxLength);
  rssi = radio.getRSSI();
  snr  = radio.getSNR();
  return result;
}

// Send one packet and wait until it has been sent
int16_t sendPacket(const uint8_t data[], size_t length)
{
  return radio.transmit(data, length);
}
