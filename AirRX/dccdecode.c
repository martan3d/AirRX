/*
 * dccdecode.c  -  DCC packet interpretation for AirRX. See dccdecode.h.
 */
#include "dccdecode.h"

#ifdef __AVR__
#include <avr/pgmspace.h>
#else
#define PROGMEM
#define pgm_read_byte(p) (*(p))
#endif

/*
 * 28-step speed table. The 5-bit field of a 01DCSSSS instruction has its
 * least-significant speed bit in the odd "C" position (bit 4), which is why
 * the values below are interleaved - see the speed-step table in the DCC spec.
 *
 *   index (C,SSSS)  0,0000 stop      1,0000 stop (second code)
 *                   0,0001 e-stop    1,0001 e-stop (second code)
 *                   0,0010 step 1    1,0010 step 2    0,0011 step 3 ...
 *                   0,1111 step 27   1,1111 step 28
 *
 * Entries are 0..28; the caller scales them x4 to share the 0-127 range of
 * the 128-step mode.
 */
static const uint8_t stepTable[32] PROGMEM =
{
    //  00  01  02  03  04  05  06  07  08  09  10  11  12  13  14  15
         0,  0,  1,  3,  5,  7,  9, 11, 13, 15, 17, 19, 21, 23, 25, 27,
    //  16  17  18  19  20  21  22  23  24  25  26  27  28  29  30  31
         0,  0,  2,  4,  6,  8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28
};

int8_t dccFunctionState(uint8_t fn, uint8_t instr, uint8_t data)
{
    /* 100DDDDD  Function group one: bit 4 = FL (F0), bits 0-3 = F1-F4 */
    if ((instr & 0xE0) == 0x80)
    {
        if (fn == 0)  return (instr & 0x10) ? 1 : 0;
        if (fn <= 4)  return (instr >> (fn - 1)) & 1;
        return -1;
    }

    /* 101SDDDD  Function group two. S (bit 4) = 1 -> F5-F8, S = 0 -> F9-F12 */
    if ((instr & 0xF0) == 0xB0)
    {
        if (fn >= 5 && fn <= 8)   return (instr >> (fn - 5)) & 1;
        return -1;
    }
    if ((instr & 0xF0) == 0xA0)
    {
        if (fn >= 9 && fn <= 12)  return (instr >> (fn - 9)) & 1;
        return -1;
    }

    /* 11011110 DDDDDDDD  F13-F20     11011111 DDDDDDDD  F21-F28 */
    if (instr == 0xDE)
    {
        if (fn >= 13 && fn <= 20) return (data >> (fn - 13)) & 1;
        return -1;
    }
    if (instr == 0xDF)
    {
        if (fn >= 21 && fn <= 28) return (data >> (fn - 21)) & 1;
        return -1;
    }

    return -1;
}

uint8_t dccDecode(const uint8_t *raw, uint8_t len, DccPacket *pkt)
{
    uint8_t first, ai, ilen, instr;

    pkt->type    = DCC_PKT_IGNORE;
    pkt->address = 0;
    pkt->forward = 0;
    pkt->speed   = 0;
    pkt->instr   = 0;
    pkt->data    = 0;

    if (len < 3 || len > 6)
        return DCC_PKT_IGNORE;

    first = raw[0];

    if (first >= 1 && first <= 127)              /* short address */
    {
        pkt->address = first;
        ai = 1;
    }
    else if (first >= 0xC0 && first <= 0xE7)     /* long address: 11AAAAAA AAAAAAAA */
    {
        pkt->address = ((uint16_t)(first & 0x3F) << 8) | raw[1];
        ai = 2;
    }
    else                                          /* broadcast 0, accessory, idle 0xFF, reserved */
        return DCC_PKT_IGNORE;

    if (len < (uint8_t)(ai + 2))                 /* need at least instruction + checksum */
        return DCC_PKT_IGNORE;

    ilen  = len - ai - 1;                        /* instruction bytes, checksum excluded */
    instr = raw[ai];

    switch (ilen)
    {
        case 1:
            if ((instr & 0xC0) == 0x40)          /* 01DCSSSS  28-step speed/direction */
            {
                pkt->type    = DCC_PKT_SPEED;
                pkt->forward = (instr & 0x20) ? 1 : 0;
                pkt->speed   = pgm_read_byte(&stepTable[instr & 0x1F]) * 4;
            }
            else if ((instr & 0xC0) == 0x80)     /* 100DDDDD / 101SDDDD  function groups */
            {
                pkt->type  = DCC_PKT_FUNCTION;
                pkt->instr = instr;
            }
            break;

        case 2:
            if (instr == 0x3F)                   /* 00111111 DDDDDDDD  128-step speed/direction */
            {
                pkt->type    = DCC_PKT_SPEED;
                pkt->forward = (raw[ai + 1] & 0x80) ? 1 : 0;
                pkt->speed   = raw[ai + 1] & 0x7F;
            }
            else if (instr == 0xDE || instr == 0xDF)   /* F13-F20 / F21-F28 */
            {
                pkt->type  = DCC_PKT_FUNCTION;
                pkt->instr = instr;
                pkt->data  = raw[ai + 1];
            }
            break;

        case 3:
            if (instr == 0xEC)                   /* 11101100 CVCV DDDDDDDD  CV write byte, CV 1-256 */
            {
                pkt->type  = DCC_PKT_CV_WRITE;
                pkt->instr = raw[ai + 1];
                pkt->data  = raw[ai + 2];
            }
            break;

        default:
            break;
    }

    return pkt->type;
}

uint16_t dccSteamPulse(uint8_t speed)
{
    uint16_t s = (uint16_t)speed * 10;          /* 127 steps is a bit over the 1000 servo range */
    if (s > 1000)
        s = 1000;
    return s;
}

/* Signed arithmetic on purpose. In reverse, 500 - speed*4 goes negative for
 * 128-step speeds of 126 and 127; in unsigned math that wrapped to a huge
 * value, was clamped to 1000, and sent the ESC to FULL FORWARD. */
uint16_t dccEscPulse(uint8_t forward, uint8_t speed)
{
    int16_t s = (int16_t)speed * 4;
    s = forward ? (500 + s) : (500 - s);
    if (s > 1000) s = 1000;
    if (s < 0)    s = 0;
    return (uint16_t)s;
}
