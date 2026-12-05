/*
 * cc1101_config.h  -  SHARED radio register/channel tables
 *
 * This file is meant to be byte-for-byte identical in AirRX (receiver) and
 * Protothrottle2Airwire (transmitter) so the two ends of the link cannot
 * drift apart. The ONLY thing that differs between the two builds is which
 * role macro is defined before this file is included:
 *
 *     Transmitter (Protothrottle2Airwire):  #define CC1101_ROLE_TX
 *     Receiver    (AirRX):                  (nothing - RX is the default)
 *
 * and, in boardconfig.h, whether CC1101_XTAL_27MHZ is defined:
 *
 *     Ebyte E07-900M10S      26 MHz crystal   ->  leave CC1101_XTAL_27MHZ undefined
 *     Anaren A110LR09C       27 MHz crystal   ->  #define CC1101_XTAL_27MHZ
 *
 * Everything below is the 47-register burst for registers 0x00..0x2E. The
 * values are the same ones both projects already used; they are only given
 * names here so each byte can be checked against the datasheet.
 *
 * TX vs RX: only MDMCFG4/MDMCFG3 (data-rate exponent/mantissa) differ. The
 * transmitter uses the 0x8C/0x22 (~115 kbaud) pair from the AirMiniTransmitter
 * TX table; the receiver keeps the 0x8A/0x93 (~40 kbaud) pair from the
 * original Rx table. Channel filter bandwidth (the upper nibble of MDMCFG4)
 * and everything else are identical. In asynchronous serial TX the data-rate
 * registers do not gate the bit timing - the DCC edges on GDO0 go straight
 * onto the carrier - so this difference is deliberate and carried over as-is.
 */
#ifndef CC1101_CONFIG_H_
#define CC1101_CONFIG_H_

#ifndef CC1101_NUM_CHANNELS
#define CC1101_NUM_CHANNELS    17
#endif
#define CC1101_NUM_CONFIG_REGS 47

/* ---- values that depend on the reference crystal -------------------------- */
#ifdef CC1101_XTAL_27MHZ
  /* 27 MHz (Anaren A110LR09C / CC110L). Same real-world base frequency
   * (~902.62 MHz), channel spacing (~250 kHz) and deviation (~50 kHz) as the
   * 26 MHz set, re-encoded for the different reference. */
  #define CC1101_FREQ2    0x21
  #define CC1101_FREQ1    0x6E
  #define CC1101_FREQ0    0x2C
  #define CC1101_MDMCFG0  0x2F
  #define CC1101_DEVIATN  0x47
#else
  /* 26 MHz (Ebyte E07-900M10S) */
  #define CC1101_FREQ2    0x22
  #define CC1101_FREQ1    0xB7
  #define CC1101_FREQ0    0x55
  #define CC1101_MDMCFG0  0x3B
  #define CC1101_DEVIATN  0x50
#endif

/* ---- data rate: TX and RX intentionally differ ----------------------------- */
#ifdef CC1101_ROLE_TX
  #define CC1101_MDMCFG4  0x8C
  #ifdef CC1101_XTAL_27MHZ
    #define CC1101_MDMCFG3 0x17          /* 114944 baud @ 27 MHz */
  #else
    #define CC1101_MDMCFG3 0x22          /* 115051 baud @ 26 MHz */
  #endif
#else
  #define CC1101_MDMCFG4  0x8A
  #define CC1101_MDMCFG3  0x93           /* ~40 kbaud (39971 @ 26 MHz, 41500 @ 27 MHz) */
#endif

/* ---- register burst, address 0x00 first ------------------------------------ */
#define CC1101_CONFIG_BYTES \
    0x2E,                /* 00 IOCFG2   GDO2 high-impedance (unused)               */ \
    0x2E,                /* 01 IOCFG1   GDO1/SO high-impedance when CSn high       */ \
    0x0D,                /* 02 IOCFG0   GDO0 = asynchronous serial data (DCC pin)  */ \
    0x07,                /* 03 FIFOTHR                                             */ \
    0xD3,                /* 04 SYNC1                                               */ \
    0x91,                /* 05 SYNC0                                               */ \
    0xFF,                /* 06 PKTLEN                                              */ \
    0x04,                /* 07 PKTCTRL1                                            */ \
    0x32,                /* 08 PKTCTRL0 async serial mode, infinite packet length  */ \
    0x00,                /* 09 ADDR                                                */ \
    0x4B,                /* 0A CHANNR   (overwritten per channel by startModem)    */ \
    0x06,                /* 0B FSCTRL1                                             */ \
    0x00,                /* 0C FSCTRL0                                             */ \
    CC1101_FREQ2,        /* 0D FREQ2                                               */ \
    CC1101_FREQ1,        /* 0E FREQ1                                               */ \
    CC1101_FREQ0,        /* 0F FREQ0                                               */ \
    CC1101_MDMCFG4,      /* 10 MDMCFG4                                             */ \
    CC1101_MDMCFG3,      /* 11 MDMCFG3                                             */ \
    0x00,                /* 12 MDMCFG2  2-FSK, no manchester, no sync word         */ \
    0x23,                /* 13 MDMCFG1                                             */ \
    CC1101_MDMCFG0,      /* 14 MDMCFG0                                             */ \
    CC1101_DEVIATN,      /* 15 DEVIATN                                             */ \
    0x07,                /* 16 MCSM2                                               */ \
    0x30,                /* 17 MCSM1                                               */ \
    0x18,                /* 18 MCSM0    FS_AUTOCAL on IDLE->RX/TX                  */ \
    0x16,                /* 19 FOCCFG                                              */ \
    0x6C,                /* 1A BSCFG                                               */ \
    0x03,                /* 1B AGCCTRL2                                            */ \
    0x40,                /* 1C AGCCTRL1                                            */ \
    0x91,                /* 1D AGCCTRL0                                            */ \
    0x87,                /* 1E WOREVT1                                             */ \
    0x6B,                /* 1F WOREVT0                                             */ \
    0xF8,                /* 20 WORCTRL                                             */ \
    0x56,                /* 21 FREND1                                              */ \
    0x10,                /* 22 FREND0   PA_POWER = PATABLE index 0                 */ \
    0xE9,                /* 23 FSCAL3                                              */ \
    0x2A,                /* 24 FSCAL2                                              */ \
    0x00,                /* 25 FSCAL1                                              */ \
    0x1F,                /* 26 FSCAL0                                              */ \
    0x40,                /* 27 RCCTRL1                                             */ \
    0x00,                /* 28 RCCTRL0                                             */ \
    0x59,                /* 29 FSTEST                                              */ \
    0x7F,                /* 2A PTEST                                               */ \
    0x3F,                /* 2B AGCTEST                                             */ \
    0x81,                /* 2C TEST2                                               */ \
    0x35,                /* 2D TEST1                                               */ \
    0x09                 /* 2E TEST0                                               */

/* ---- CHANNR value for each Airwire channel 0..16 ---------------------------
 *
 * Channel 15 is 0x09. The translator's table previously had 0x89 there, which
 * works out to ~936.9 MHz (outside the 902-928 MHz US ISM band) and did not
 * match the receiver, which has always used 0x09 (~904.9 MHz). 0x09 is also
 * the only value in the table consistent with the others (all are < 0x60).
 *
 * f = base (~902.62 MHz) + CHANNR * ~0.24994 MHz     (identical on both crystals)
 */
#define CC1101_CHANNEL_BYTES \
    0x4B, 0x45, 0x33, 0x27, 0x1B, 0x15, 0x0F, 0x03, 0x5E, \
    0x58, 0x52, 0x3E, 0x39, 0x2C, 0x21, 0x09, 0x37

#endif /* CC1101_CONFIG_H_ */
