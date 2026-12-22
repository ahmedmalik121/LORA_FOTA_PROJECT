// =====================================================================================
// radio_link.h  -  Device B radio functions (ESP32 + SX1262 shield, RadioLib 8.x)
//
// This is the only part of Device B that uses RadioLib. Every function returns the
// RadioLib result code: RADIO_OK (0) means success, any other number is an error.
// =====================================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

const int16_t RADIO_OK = 0;   // RadioLib's "no error" code (RADIOLIB_ERR_NONE)

// Power the antenna switch, start SPI and configure the radio (agreed settings)
int16_t startRadio();

// Put the radio in continuous receive mode
int16_t startListening();

// True once when the radio has signalled an event (packet received, or send finished)
bool isRadioEventWaiting();

// Copy the received packet into buffer (at most maxLength bytes).
//   receivedLength : set to the packet length reported by the radio
//   rssi, snr      : set to the signal strength (dBm) and signal-to-noise ratio (dB)
int16_t readReceivedPacket(uint8_t buffer[], size_t maxLength,
                           size_t &receivedLength, float &rssi, float &snr);

// Send one packet and wait until it has been sent
int16_t sendPacket(const uint8_t data[], size_t length);
