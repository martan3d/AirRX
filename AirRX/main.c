/*
 * AirRX.c
 *
 * Created: 12/10/2018 8:19:10 PM
 * Author : martan
 
   Airwire DCC plus two Servos
   
   This is for the Attiny24/44/84 series 14pin DIP
  
 */ 

#include <avr/io.h>
#include <avr/interrupt.h>

#include "servotimer.h"
#include "cc1101.h"
#include "dccdecode.h"
#include "dcc.h"
#include "eedata.h"

static uint8_t rawbuff[7];             // main-loop private copy; the DCC ISR fills dcc.c's own buffer
static volatile uint8_t flagbyte;

#define DEBUG 1

void setFlag()
{
    flagbyte = 1;
}

uint16_t dccaddress;
uint16_t servolow0;
uint16_t servolow1;
uint16_t servohigh0;
uint16_t servohigh1;
uint8_t  servoreverse0;
uint8_t  servoreverse1;
uint8_t  servomode;
uint8_t  radioChannel = 0;
uint8_t  radioOk = 0;       // 1 if a CC1101/CC110L answered on SPI at start-up (diagnostic only)
uint8_t  dccspeed = 0;
uint8_t  direction = 0;

uint8_t functioncode0 = 16;
uint8_t functioncode1 = 16;

uint8_t functionstate0 = 0;
uint8_t functionstate1 = 1;
uint8_t couplerFuncCode0 = 0;
uint8_t couplerFuncCode1 = 0;



#define TRUE 1
#define FALSE 0
#define STEAM 0
#define COUPLERS 1
#define ESC 2
#define PWM 3





/*
 * Drive one digital output from a function state.
 *
 * `offstate` is the level the output rests at while its function is OFF
 * (CV219 / CV220). While the function is ON the output goes to the opposite
 * level, and it returns to `offstate` when the function turns off again.
 *
 *   offstate  function  pin
 *      0         off     0
 *      0         on      1
 *      1         off     1
 *      1         on      0
 */
static void setFunctionOutput(uint8_t pinmask, uint8_t offstate, uint8_t on)
{
    if (offstate ^ on)
        PORTA |= pinmask;
    else
        PORTA &= ~pinmask;
}

/*
 * A function packet addressed to us came in. dccFunctionState() returns
 * 1 = on, 0 = off, -1 = "this packet is for a different function group,
 * says nothing about the function I care about". The -1 case must be ignored:
 * the translator sends all function groups round-robin, so reacting to it
 * would drop an output or coupler every time an unrelated group goes by.
 */
static void checkOurFunctionCodes(uint8_t instr, uint8_t data)
{
    int8_t f;

    f = dccFunctionState(functioncode0, instr, data);          // physical output X (PA2)
    if (f >= 0)
        setFunctionOutput(0x04, functionstate0, f);

    f = dccFunctionState(functioncode1, instr, data);          // physical output Y (PA3)
    if (f >= 0)
        setFunctionOutput(0x08, functionstate1, f);

    if (servomode != COUPLERS)                                 // couplers only matter in coupler mode
        return;

    f = dccFunctionState(couplerFuncCode0, instr, data);
    if (f >= 0)
        setServoPulse(0, f ? servohigh0 : servolow0);          // on = high limit, off = low limit

    f = dccFunctionState(couplerFuncCode1, instr, data);
    if (f >= 0)
        setServoPulse(1, f ? servohigh1 : servolow1);
}

/*
 * Setup only, initialize the EEPROM with defaults
 *
 */

void initEEPROM()
{
    setEEAirwireChannel(0);
    setEEDCCAddress(3);
    setEEServoHi(0, 1000);
    setEEServoHi(1, 1000);
    setEEServoLow(0, 0);
    setEEServoLow(1, 0);
    setEEServoReverse(0, 0);
    setEEServoReverse(1, 0);
    setEEServoMode(ESC);
    setEEFunctionOutput(0,4);
    setEEFunctionOutput(1,4);
    setEEFunctionState(0,1);
    setEEFunctionState(1,1);
    setEECouplerfunctionCode(0,16);
    setEECouplerfunctionCode(1,16);
}

/*
 * Decode message packets here and do servos and config variables
 *
 *   CV 201 - Radio Channel 0-15
 *   CV 202 - DCC Address lo
 *   CV 203 - DCC Address hi
 *   CV 204 - Servo Mode 0=Steam, 1=couplers, 2=ESC, 4=CYTRON PWM, 5=DRV8871
 *   CV 205 - Servo0 LowLimit Lo
 *   CV 206 - Servo0 LowLimit Hi
 *   CV 207 - Servo0 HighLimit Lo
 *   CV 208 - Servo0 HighLimit Hi
 *   CV 209 - Servo0 Reverse
 *   CV 210 - Servo1 LowLimit Lo
 *   CV 211 - Servo1 LowLimit Hi
 *   CV 212 - Servo1 HighLimit Lo
 *   CV 213 - Servo1 HighLimit Hi
 *   CV 214 - Servo1 Reverse
 *   CV 215 - Function Code for Coupler 0
 *   CV 216 - Function Code for Coupler 1
 *   CV 217 - Function Code for Output x
 *   CV 218 - Function Code for Output y
 *   CV 219 - On/Off Code for Output x
 *   CV 220 - On/Off Code for Output y
 *   CV 230 - Reset to factory defaults
 */


uint8_t lastaddr;

/*
 * Low byte of a two-part CV (202/203, 205/206, 207/208, 210/211, 212/213).
 * The low-byte CV is written first and the high-byte CV completes the value,
 * so this MUST live between calls to checkConfigurationCode(). Making it a
 * local variable loses the low byte (the compiler warns "may be used
 * uninitialized"). It does not need to be volatile - only the main loop
 * touches it.
 */
static uint16_t cvTemp;

void checkConfigurationCode(uint8_t addr, uint8_t data)
{
    // command is  1110CCVV VVVVVVVV DDDDDDDD
	
    uint16_t cvd;
    uint8_t mdata;
    
            cvd = data;
            mdata = data;
            
            addr ++;     // DCC sends address - 1

            switch(addr)
            {
                case 201:
                          if(mdata > 16) break;
                          setEEAirwireChannel(mdata);
                          radioChannel = mdata;
                          startModem(radioChannel);
                          break;
                          
                case 202: // DCC address low byte
                          cvTemp = mdata;
                          break;  
                          
                case 203: // DCC address high byte - cvTemp should be filled by 202 CV first, this is an operator mandate
                          cvTemp &= 0x00ff;
                          mdata = cvd & 0x00ff;
                          cvTemp |= (cvd<<8);
                          
                          if(cvTemp < 10240)       // Max DCC address
                          {
                            setEEDCCAddress(cvTemp);
                            dccaddress = cvTemp;
                          }                          
                          break;
                          
                case 204: // Servo Mode
                          if(cvd>5) break;       // allow pwm mode through cytron and drv8871 now
                          setEEServoMode(cvd);
                          servomode = cvd;
                          break;
                          
                          // **** Servo 0 Limits and Reverse *******
                          
                case 205: // Servo 0 Low Limit low byte - do this one first
                          cvTemp = cvd;
                          break;
                          
                case 206: // Servo 0 Low Limit high byte - when high byte comes in, write to EEPROM
                          cvTemp &= 0x00ff;
                          cvTemp |= (cvd<<8);
                          setEEServoLow(0, cvTemp);
                          setServoPulse(0, cvTemp);
                          servolow0 = cvTemp;
                          break;
                                       
                case 207: // Servo 0 High Limit low byte - do this one first
                          cvTemp = cvd;
                          break;
                          
                case 208: // Servo 0 High Limit high byte - when high byte comes in, write to EEPROM
                          cvTemp &= 0x00ff;
                          cvTemp |= (cvd<<8);
                          setEEServoHi(0, cvTemp);
                          setServoPulse(0, cvTemp);
                          servohigh0 = cvTemp;
                          break;

                case 209: 
				          cvd &= 0x01;
                          servoreverse0 = cvd;
                          setServoReverseValue(0, cvd);
                          setEEServoReverse(0, cvd);
                          break;
                                
                          // ***** Servo 1 Low Limit, High Limit, reverse *******
                
                case 210: // Servo 1 Low Limit low byte - do this one first
                          cvTemp = cvd;
                          break;
                          
                case 211: // Servo 1 Low Limit high byte - when high byte comes in, write to EEPROM
                          cvTemp &= 0x00ff;
                          cvTemp |= (cvd<<8);
                          setEEServoLow(1, cvTemp);
                          setServoPulse(1, cvTemp);
                          servolow1 = cvTemp;
                          break;
                                       
                case 212: // Servo 1 High Limit low byte - do this one first
                          cvTemp = cvd;
                          break;
                          
                case 213: // Servo 1 High Limit high byte - when high byte comes in, write to EEPROM
                          cvTemp &= 0x00ff;
                          cvTemp |= (cvd<<8);
                          setEEServoHi(1, cvTemp);
                          setServoPulse(1, cvTemp);
                          servohigh1 = cvTemp;
                          break;
                          
                case 214:
                          cvd &= 0x01;
                          servoreverse1 = cvd;
                          setServoReverseValue(1, cvd);
                          setEEServoReverse(1, cvd);
                          break;
                          
                          //*** Servo 0 Coupler Mode FUNCTION CODE *****
                case 215:
                          if(cvd > 28) break;
                          setEECouplerfunctionCode(0, cvd);
                          couplerFuncCode0 = cvd;
                          break;

                          //*** Servo 1 Coupler Mode FUNCTION CODE *******
                case 216:
                          if(cvd > 28) break;
                          setEECouplerfunctionCode(1, cvd);
                          couplerFuncCode1 = cvd;
                          break;

                case 217: // ***** Function code for OUTPUT X ****
                          if(cvd > 28) break;
                          setEEFunctionOutput(0,cvd);
                          functioncode0 = cvd;
                          break;

                case 218: // ***** Function code for OUTPUT Y ***
                          if(cvd > 28) break;
                          setEEFunctionOutput(1,cvd);
                          functioncode1 = cvd;
                          break;

                          // **** Digital Outputs default (OFF) State
                case 219:
				          cvd &= 0x01;
                          setEEFunctionState(0, cvd);
                          functionstate0 = cvd;
                          break;

                case 220:
				          cvd &= 0x01;
                          setEEFunctionState(1, cvd);
                          functionstate1 = cvd;
                          break;
                          
                          // ******** FACTORY RESET
                case 230:
                          initEEPROM();
                          break;
        }
		
		lastaddr = addr;
}


/*
 * Apply the current dccspeed/direction to whatever the output stage is.
 * Called after a speed packet addressed to us.
 */
static void applySpeed(void)
{
    switch (servomode)
    {
        case STEAM:                                     // live steam: servo 1 = direction, servo 0 = throttle
            if (direction == FORWARD)
            {
                setServoPulse(1, servohigh1);           // high limit is forward
                PORTA &= 0xf7;                          // output Y low
            }
            else
            {
                setServoPulse(1, servolow1);            // low limit is reverse
                PORTA |= 0x08;                          // output Y high
            }
            setServoPulse(0, dccSteamPulse(dccspeed));
            break;

        case ESC:                                       // centre-off ESC
            setServoPulse(0, dccEscPulse(direction == FORWARD, dccspeed));
            break;

        case PWM:
        case CYTRON:
        case DRV8871:
            setPWM(direction, dccspeed);
            break;
    }
}

/* 
 * Main Loop
 *
 */


int main(void)
{
      
    DDRB &= 0xfd;    // PB1 = input
    PORTB |= 0x02;   // Pull up
    DDRB |= 0x01;    // PB0 = output
    DDRA |= 0x0f;    // PA0-PA3 outputs
    
    //initEEPROM();
    
    if(getEEProgrammed() != 0)   /** First time power up, set all to defaults **/
    {
        initEEPROM();  
        setEEProgrammed(0);
    }
    
    // check port pin B1 - if low, initialize EEPROM *** USER FACTORY RESET  ***  NEED to test this
 
    if ( (PINB & 0x02) == 0 )
    {
        initEEPROM();
    }        

    // restore all from EEPROM
        
    radioChannel   = getEEAirwireChannel();
    dccaddress     = getEEDCCAddress();
    
    functioncode0  = getEEfunctionOutput(0);
    functioncode1  = getEEfunctionOutput(1);
    
    functionstate0 = getEEfunctionState(0) & 1;
    functionstate1 = getEEfunctionState(1) & 1;
    
    // set outputs to default states
    
    PORTA &= 0xfb;   // output x
    PORTA |= (functionstate0 << 2);
    
    PORTA &= 0xf7;
    PORTA |= (functionstate1 << 3);
    
    // Load up servo values from EEPROM
        
    servolow0      = getEEServoLow(0);
    servolow1      = getEEServoLow(1);
    servohigh0     = getEEServoHi(0);
    servohigh1     = getEEServoHi(1);

    servoreverse0  = getEEServoReverse(0);
    setServoReverseValue(0, servoreverse0);
    
    servoreverse1  = getEEServoReverse(1);
    setServoReverseValue(1, servoreverse1);
    
    servomode      = getEEServoMode();
	
	//servomode      = DRV8871;    // debug *******************
    
    couplerFuncCode0 = getEECouplerfunctionCode(0);
    couplerFuncCode1 = getEECouplerfunctionCode(1);
    
    // Set Servo outputs to startup states depending on mode
    
    switch(servomode)
    {
        case STEAM:                           // servomode = 0 Steam
            initServoTimer(1);
            setServoPulse(0,servolow0);
            setServoPulse(1,servohigh1);      // high limit is forward
        break;
        
        case COUPLERS:
            initServoTimer(1);
            setServoPulse(0,servolow0);       // Coupler mode
            setServoPulse(1,servolow1);       // low limit is couplers normal
        break;
        
        case ESC:                             // ESC - center off
            initServoTimer(1);
            setServoPulse(0, 500);            // ESC Center off is middle of servo pulse 0-1000
            setServoPulse(1,servolow1);
        break;
        
        case PWM:
		case CYTRON:
		case DRV8871:
		
             initPWM(servomode);
             initServoTimer(1);
             direction = FORWARD;
        break;        
    }    
        
    radioOk = initializeSPI();               // after the servo/PWM init: servo.c assigns DDRA
    startModem(radioChannel);
    dccInit();
    
    sei();                                   // enable interrupts

    /**************************************************************************************************************/
    
    while (1)
    {
        /* wait for DCC message to be constructed via interrupt */

        if (flagbyte)
        {
            DccPacket pkt;

            cli();
            getDCC(rawbuff);                       // snapshot of the last good packet
            flagbyte = 0;                          // clear now: a packet that arrives while we work sets it again
            sei();

            dccDecode(rawbuff, rawbuff[5], &pkt);  // rawbuff[5] = length stored by the DCC ISR

            if (pkt.type != DCC_PKT_IGNORE && pkt.address == dccaddress)
            {
                switch (pkt.type)
                {
                    case DCC_PKT_SPEED:
                        dccspeed  = pkt.speed;
                        direction = pkt.forward ? FORWARD : REVERSE;
                        applySpeed();
                        break;

                    case DCC_PKT_FUNCTION:
                        switch (servomode)
                        {
                            case PWM:              // outputs X/Y belong to the motor driver in these modes
                            case CYTRON:
                            case DRV8871:
                                break;
                            default:
                                checkOurFunctionCodes(pkt.instr, pkt.data);
                                break;
                        }
                        break;

                    case DCC_PKT_CV_WRITE:
                        checkConfigurationCode(pkt.instr, pkt.data);
                        break;
                }
            }
        }
    }
}

