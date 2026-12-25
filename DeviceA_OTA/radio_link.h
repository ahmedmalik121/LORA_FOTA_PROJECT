// =====================================================================================
// radio_link.h  -  Device A radio functions (Wio-E5 / STM32WLE5)
//
// This is the only part of Device A that uses RadioLib. Uses low_power.h to sleep
// while the radio is busy.
// =====================================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

const int16_t RADIO_OK = 0;   // RadioLib's "no error" code (RADIOLIB_ERR_NONE)

// What happened during one send-and-wait-for-reply
enum ExchangeResult
{
  EXCHANGE_OK,              // request sent and a reply received
  EXCHANGE_SEND_FAILED,     // the radio could not send the request
  EXCHANGE_NO_REPLY,        // no reply before the timeout
  EXCHANGE_RECEIVE_FAILED   // something was received but with an error (e.g. CRC error)
};

// Set up the RF switch and configure the radio (agreed settings), including the optimal
// HP amplifier settings for +14 dBm. Returns RADIO_OK or a RadioLib error code.
//   cpuSleepsDuringRadio : true  = the CPU sleeps while the radio works and wakes on the
//                                  radio interrupt: at 8 MHz while sending (the receiver must
//                                  start quickly after it), at 1 MHz while receiving
//                          false = blocking RadioLib calls, the CPU polls at 8 MHz
int16_t startRadio(bool cpuSleepsDuringRadio);

// Send one request, then wait up to timeoutMs for one reply.
//   reply          : array of at least replyMaxLength bytes, receives the reply
//   replyLength    : set to the number of bytes received
//   rssi, snr      : set to signal strength (dBm) and signal-to-noise ratio (dB)
//   radioErrorCode : set to the RadioLib code when something failed (RADIO_OK otherwise)
ExchangeResult sendAndWaitForReply(const uint8_t request[], size_t requestLength,
                                   uint8_t reply[], size_t replyMaxLength, size_t &replyLength,
                                   uint32_t timeoutMs, float &rssi, float &snr, int16_t &radioErrorCode);

// Details of the last receive when the CPU slept during it (for the log; see
// receiveWhileSleeping() in radio_link.cpp). valid = false when the last exchange did not end in the sleeping RX path.
struct RadioDiagnostics
{
  bool     valid;           // the fields below describe the last receive
  bool     irqFired;        // the radio interrupt woke the CPU (false = RTC safety wake-up)
  uint16_t irqFlags;        // radio IRQ flags read after waking
  int16_t  standbyResult;   // result of radio.standby() after a receive timeout
  uint32_t waitMs;          // time from start of receive to wake-up
  uint32_t receiverStartUs;    // CPU work from the send-done wake-up until the receiver is on
};
RadioDiagnostics lastRadioDiagnostics();

// Put the radio to sleep (keeps its settings). Returns RADIO_OK or a RadioLib error code.
int16_t sleepRadio();
