/*
 * dccdecode.h  -  DCC packet interpretation for AirRX (pure C, no hardware access)
 *
 * dcc.c turns the bit stream into a checksummed byte packet. This module
 * decides what that packet MEANS. It is kept free of any AVR register access
 * so it can be unit-tested on a PC against packets built by the translator's
 * own library.c (see tests/).
 *
 * Packet layout is driven by the address byte first, then the instruction,
 * not by the packet length - several different instructions share a length:
 *
 *   short addr, 1 instruction byte :  A  I  E              (3 bytes)
 *   short addr, 2 instruction bytes:  A  I  D  E           (4 bytes)
 *   short addr, 3 instruction bytes:  A  I  C  D  E        (5 bytes)  CV write
 *   long  addr, 1 instruction byte :  AH AL I  E           (4 bytes)
 *   long  addr, 2 instruction bytes:  AH AL I  D  E        (5 bytes)
 *   long  addr, 3 instruction bytes:  AH AL I  C  D  E     (6 bytes)  CV write
 *
 * (E = XOR checksum, already verified by dcc.c.)
 */
#ifndef DCCDECODE_H_
#define DCCDECODE_H_

#include <stdint.h>

#define DCC_PKT_IGNORE    0   /* idle, broadcast, accessory, or not understood */
#define DCC_PKT_SPEED     1
#define DCC_PKT_FUNCTION  2
#define DCC_PKT_CV_WRITE  3

typedef struct
{
    uint8_t  type;       /* DCC_PKT_xxx                                              */
    uint16_t address;    /* locomotive address, short (1-127) or long (128-10239)    */
    uint8_t  forward;    /* SPEED: 1 = forward                                       */
    uint8_t  speed;      /* SPEED: 0-127. 28-step values are scaled x4 (112 max)     */
    uint8_t  instr;      /* FUNCTION: instruction byte. CV_WRITE: CV address on the
                          *           wire (CV number minus 1)                       */
    uint8_t  data;       /* FUNCTION: data byte (F13-F28 only). CV_WRITE: CV value   */
} DccPacket;

/* Decode one packet. `raw` holds `len` bytes including the checksum.
 * Returns pkt->type. */
uint8_t dccDecode(const uint8_t *raw, uint8_t len, DccPacket *pkt);

/* Is function `fn` (0-28) ON in a FUNCTION packet?
 * Returns 1 = on, 0 = off, -1 = this packet does not carry function `fn`
 * (a different function group) and must be ignored. */
int8_t dccFunctionState(uint8_t fn, uint8_t instr, uint8_t data);

/* Servo-pulse mapping (0-1000 scale) for the two servo throttle modes. */
uint16_t dccSteamPulse(uint8_t speed);                    /* 0 .. 1000, speed x10 clamped        */
uint16_t dccEscPulse(uint8_t forward, uint8_t speed);     /* 500 = stop, 1000 = full forward,
                                                             0 = full reverse                    */

#endif /* DCCDECODE_H_ */
