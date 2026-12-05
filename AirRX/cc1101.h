/*
 * cc1101.h  -  CC1101 / CC110L receiver driver for the ATtiny84A (USI as SPI master)
 *
 * Replaces spi.c/spi.h. The function names and return conventions match the
 * translator's cc1101.h so the two projects read the same:
 *
 *   uint8_t initializeSPI(void)         sets up the USI + pins, programs all
 *                                       registers, leaves the radio IDLE.
 *   uint8_t startModem(uint8_t channel) tunes to channel 0-16 and enters RX.
 *   uint8_t cc1101CheckVersion(void)    1 if a CC1101/CC110L answers on SPI.
 *   uint8_t cc1101GetMarcState(void)    raw MARCSTATE, bring-up aid only.
 *
 * Unlike the transmitter, the receiver never refuses to run: the radio is
 * always programmed on a best-effort basis, because this firmware has always
 * done that and an unexpected VERSION byte should not take a working board
 * offline. initializeSPI() simply reports whether the chip was identified.
 */
#ifndef CC1101_H_
#define CC1101_H_

#include <stdint.h>
#include "cc1101_config.h"

uint8_t initializeSPI(void);
uint8_t startModem(uint8_t channel);
uint8_t cc1101CheckVersion(void);
uint8_t cc1101GetMarcState(void);

#endif /* CC1101_H_ */
