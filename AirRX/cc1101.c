/*
 * cc1101.c  -  CC1101 / CC110L receiver driver (ATtiny84A, USI in 3-wire mode)
 *
 * Pin map (unchanged from the original spi.h - the PCB routing is correct as is):
 *   PA4  USCK   -> radio SCLK
 *   PA5  DO     -> radio SI   (MOSI)    ATtiny names the USI pins from the slave's
 *   PA6  DI     <- radio SO   (MISO)    point of view, so "DO" is the master's MOSI.
 *   PA7  CSn    -> radio CSn
 *   PB2  INT0   <- radio GDO0 (async serial data out = the raw DCC stream, see dcc.c)
 *
 * Differences from the old spi.c:
 *   - Register and channel tables come from cc1101_config.h, shared with the
 *     translator, and live in flash (PROGMEM) instead of SRAM. That frees 76
 *     bytes of SRAM that the old initData/channels/powers arrays and the two
 *     unused 48-byte tables were holding.
 *   - After CSn goes low we wait for SO to go low (crystal stable) as the
 *     CC1101 datasheet requires, instead of relying on timing luck. The wait
 *     is best-effort with a timeout: if SO is not wired or never drops, the
 *     transaction proceeds anyway, exactly as the old driver did.
 *   - PA6 gets its pull-up so SO has a defined level while CSn is high.
 *   - CSn is driven high BEFORE it becomes an output (it used to pulse low).
 *   - The PATABLE write was dropped. The old code sent the PATABLE address and
 *     the data byte in two separate CSn cycles, so the data byte was parsed as
 *     a read-register header and PATABLE was never written. It is irrelevant
 *     in a receive-only design.
 *   - An out-of-range channel number falls back to channel 0 instead of
 *     indexing past the end of the table.
 */
#include <avr/io.h>
#include <avr/pgmspace.h>
#include "boardconfig.h"
#include "cc1101.h"

#define SPI_PORT      PORTA
#define SPI_DDR       DDRA
#define SPI_PIN       PINA
#define SPI_USCK_BIT  0x10      /* PA4 */
#define SPI_DO_BIT    0x20      /* PA5 */
#define SPI_DI_BIT    0x40      /* PA6 */
#define SPI_LATCH     0x80      /* PA7, CSn */

/* Command strobes / registers */
#define STROBE_SIDLE  0x36
#define STROBE_SRX    0x34
#define REG_CHANNR    0x0A

/* Status registers (read with addr | 0xC0) */
#define STATUS_PARTNUM    0x30
#define STATUS_VERSION    0x31
#define STATUS_MARCSTATE  0x35

static const uint8_t cc1101ConfigTable[CC1101_NUM_CONFIG_REGS] PROGMEM = { CC1101_CONFIG_BYTES };
static const uint8_t channels[CC1101_NUM_CHANNELS]             PROGMEM = { CC1101_CHANNEL_BYTES };

/* Clock one byte out/in. Mode 0 (idle low, sample on rising edge). */
static uint8_t spiTransfer(uint8_t data)
{
    USIDR = data;
    USISR = (1 << USIOIF);                  // clear counter and overflow flag
    while (!(USISR & (1 << USIOIF)))
        USICR |= (1 << USITC);              // toggle USCK; 16 toggles = 1 byte
    return USIDR;
}

/* Assert CSn, then wait (bounded) for SO to drop = chip ready. Best effort. */
static void csSelect(void)
{
    uint16_t timeout = 6000;                // ~4.5 ms worst case at 8 MHz
    SPI_PORT &= ~SPI_LATCH;
    while ((SPI_PIN & SPI_DI_BIT) && --timeout)
        ;
}

static void csDeselect(void)
{
    SPI_PORT |= SPI_LATCH;
}

static void strobe(uint8_t cmd)
{
    csSelect();
    spiTransfer(cmd);
    csDeselect();
}

static void writeReg(uint8_t addr, uint8_t value)
{
    csSelect();
    spiTransfer(addr);
    spiTransfer(value);
    csDeselect();
}

static uint8_t readStatusReg(uint8_t addr)
{
    uint8_t v;
    csSelect();
    spiTransfer(addr | 0xC0);               // burst bit required, or it is a strobe
    v = spiTransfer(0x00);
    csDeselect();
    return v;
}

static void burstWriteConfig(void)
{
    uint8_t i;
    csSelect();
    spiTransfer(0x00 | 0x40);               // burst write starting at register 0x00
    for (i = 0; i < CC1101_NUM_CONFIG_REGS; i++)
        spiTransfer(pgm_read_byte(&cc1101ConfigTable[i]));
    csDeselect();
}

/* PARTNUM is architecturally fixed at 0x00. VERSION: CC1101 0x04/0x14,
 * CC110L (Anaren) 0x07/0x17 - the same acceptance rule as the translator. */
uint8_t cc1101CheckVersion(void)
{
    uint8_t version;
    if (readStatusReg(STATUS_PARTNUM) != 0x00)
        return 0;
    version = readStatusReg(STATUS_VERSION);
    return (version == 0x04) || (version == 0x14) ||
           (version == 0x07) || (version == 0x17);
}

uint8_t cc1101GetMarcState(void)
{
    return readStatusReg(STATUS_MARCSTATE);
}

/* NOTE: call this AFTER initServoTimer()/initPWM() - servo.c assigns DDRA
 * with '=' and would turn the SPI pins back into inputs. */
uint8_t initializeSPI(void)
{
    SPI_PORT |= SPI_LATCH | SPI_DI_BIT;     // CSn idles high, SO pull-up on
    SPI_DDR  |= SPI_USCK_BIT | SPI_DO_BIT | SPI_LATCH;
    SPI_DDR  &= ~SPI_DI_BIT;

    USICR = (1 << USIWM0) | (1 << USICS1) | (1 << USICLK);   // 3-wire, software clock strobe

    strobe(STROBE_SIDLE);
    burstWriteConfig();
    return cc1101CheckVersion();
}

uint8_t startModem(uint8_t channel)
{
    uint8_t idx = (channel < CC1101_NUM_CHANNELS) ? channel : 0;

    strobe(STROBE_SIDLE);
    writeReg(REG_CHANNR, pgm_read_byte(&channels[idx]));
    strobe(STROBE_SRX);                     // MCSM0.FS_AUTOCAL calibrates on this transition
    return 1;
}
