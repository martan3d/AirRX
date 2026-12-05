/*
 * boardconfig.h  -  AirRX (ATtiny84A receiver)
 *
 * Mirrors boardconfig.h in Protothrottle2Airwire so both ends of the link
 * select the radio module the same way, with the same macro name.
 *
 * ---- Clock ---------------------------------------------------------------
 * F_CPU used to be #defined in servotimer.h. It lives here now, in one place.
 * The ATtiny84A runs from its 8 MHz internal oscillator (CKDIV8 fuse cleared).
 * dcc.c derives its bit-width threshold from this value and servo.c's timing
 * constants (ONEMS etc.) assume Timer1 = F_CPU/8 = 1 MHz.
 *
 * ---- Radio module selection ------------------------------------------------
 * Change this ONE line and rebuild when switching board populations:
 *
 *   Anaren A110LR09C (CC110L, 27 MHz crystal) ... #define CC1101_XTAL_27MHZ
 *   Ebyte  E07-900M10S (CC1101, 26 MHz crystal) .. leave it undefined
 *
 * Both are the same CC1101-family silicon behind the same SPI protocol, so
 * cc1101.c is shared; only the register encoding for the reference crystal
 * changes (see cc1101_config.h).
 *
 * NOTE: the translator's boardconfig.h ships with this line commented out
 * (Ebyte is its default). It is ENABLED here because every AirRX build tested
 * so far used the Anaren modules (the old spi.c hard-wired Rx_Anaren_NA).
 * A wrong setting is not subtle - the carrier lands ~3.8% off frequency and
 * nothing is received - but double-check it before flashing a batch.
 */
#ifndef BOARDCONFIG_H_
#define BOARDCONFIG_H_

#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#define CC1101_XTAL_27MHZ        /* Anaren A110LR09C. Comment out for Ebyte E07-900M10S */

#endif /* BOARDCONFIG_H_ */
