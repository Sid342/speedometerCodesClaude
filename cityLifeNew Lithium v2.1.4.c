/*
    City Life EV Speedometer Firmware v2.1.4
    Target: PIC16F (CMS79F series), 16 MHz internal oscillator
    Timer1 ISR period: ~32 ms

    Battery types (read once at boot via RB2/RB6):
        RB2=1, RB6=1 -> 48V Lithium
        RB2=1, RB6=0 -> 64V Lithium
        RB2=0, RB6=1 -> 60V Lithium
        RB2=0, RB6=0 -> 48V Lead Acid

    Left indicator: RB4 (active high)
    Reverse:        !RB3 (0V = reverse ON)
    EEPROM valid flag at addr (eepromAddress+3) = 0xA5

    Fixes applied: FIX-1 through FIX-15, batteryMultiplierCalc fix,
                   critical type fixes, volatile on ISR-shared globals.

    Audit pass (citylife-v2.1.4-audit):
        FIX-A1 indicator blink period reduced from 200 (~6.4 s) to 16 (~0.5 s)
        FIX-A2 batteryMultiplierCalculation now averages multiple ADC samples
        FIX-A3 indicator counter comparison '==' -> '>=' to avoid wrap miss
        FIX-A4 EEPROM valid-flag write order: clear flag BEFORE distance bytes,
               re-set flag AFTER all bytes succeed, so a power-loss mid-write
               leaves the flag invalid (boot re-zeros distance instead of
               loading torn bytes)
        FIX-A5 multiplexer segment select moved AFTER latchBytes() to avoid
               displaying stale shift-register contents on the next segment
*/

#include <cms.h>

/* ------------------------------------------------------------------ */
/* Configuration defines                                               */
/* ------------------------------------------------------------------ */
#define Data_EEP
#define memoryAddressInitial    4
#define eepromAddress           1
#define EEPROM_VALID_ADDR       (eepromAddress + 3)
#define EEPROM_VALID_FLAG       0xA5
#define batteryMultiplierAddress 5

#define batterySamplingDown     1300
#define batterySamplingUp       100

#define distanceMultiplier_num  155     /* 0.155 * 1000 */
#define speedMultiplier         350

#define maxSpeed                45

#define HYSTERESIS_BUFFER       2
#define WARM_UP_PERIOD          5

/* Fixed-point EMA: alpha = 26/256 ~ 0.1 (FIX-7) */
#define ADC_ALPHA_FP            26U
#define NUM_CHANNELS            16

/* FIX-A1: indicator blink period.  ISR cadence is ~32 ms.
 * 16 ticks * 32 ms = 512 ms half-period (legal blink ~0.5 s).
 * Old value 200 -> 6.4 s, far too slow. */
#define INDICATOR_BLINK_TICKS   16U

/* Speed formula constants (FIX-8) */
/* scaledVoltage = raw * 21361 / 100000  (approx raw * adc_multiplier_speed * speedMultiplier) */
/* speed = (scaledVoltage - 14) * 45 / 204  when scaledVoltage in [14, 218] */

/* ------------------------------------------------------------------ */
/* Battery table in flash (FIX-12)                                     */
/* ------------------------------------------------------------------ */
/* Index = (rb2 ? 0 : 2) + (rb6 ? 0 : 1)  (FIX-13)                   */
/*   0: 48V Lithium  (RB2=1, RB6=1)                                   */
/*   1: 64V Lithium  (RB2=1, RB6=0)                                   */
/*   2: 60V Lithium  (RB2=0, RB6=1)                                   */
/*   3: 48V Lead Acid(RB2=0, RB6=0)                                   */
static const unsigned int BATTERY_TABLE[4][4] = {
    {525, 518, 509, 500},  /* 48V Lithium   RB2=1 RB6=1 */
    {659, 651, 638, 600},  /* 64V Lithium   RB2=1 RB6=0 */
    {623, 612, 602, 595},  /* 60V Lithium   RB2=0 RB6=1 */
    {498, 489, 480, 473},  /* 48V Lead Acid RB2=0 RB6=0 */
};

/* ------------------------------------------------------------------ */
/* ISR-deferred write flags (FIX-6)                                    */
/* ------------------------------------------------------------------ */
volatile unsigned char pendingDistanceWrite  = 0;
volatile unsigned char pendingStandstillWrite = 0;

/* ------------------------------------------------------------------ */
/* Global variables                                                    */
/* ------------------------------------------------------------------ */

/* Battery multiplier calibration */
int batteryMultiplier = 380;
int bitsTimer = 0;

/* Boot sequencing (FIX-9, FIX-10, critical type fix) */
volatile unsigned char isFirst  = 1;
volatile unsigned char isSecond = 0;

/* Distance (FIX-9) */
volatile unsigned long int eeprom_distance    = 0;
volatile unsigned long int distance_meters    = 0;
volatile unsigned long int distance_kilometers = 0;

/* Battery low indicator */
volatile unsigned int  batteryLowCount = 0;
volatile unsigned char batteryLowFlag  = 0;

/* Battery reading (FIX-9) */
volatile int currentBatteryInstant = 0;
volatile int emaBattery            = 0;
int          currentBatteryThreshold = 0;

/* Battery display (FIX-9, critical type: unsigned char) */
volatile unsigned char batteryLevel = 4;

/* Speed (FIX-9, critical type: volatile int) */
volatile int currentSpeed      = 0;
int          initialSpeed      = 0;
int          currentSpeedDisplay = 0;
int          tempCurrentSpeed  = 0;

/* Speed display */
char timerCountSpeed = 0;

/* Timer counters (FIX-9, critical types) */
volatile unsigned char timer1Count              = 0;
volatile unsigned char timer1IndicatorCountLeft  = 0;
volatile unsigned char timer1IndicatorCountRight = 0;

/* Indicator flags (local to ISR context, not shared with main) */
char leftIndicatorFlag  = 0;
char rightIndicatorFlag = 0;

/* Voltage/Distance display */
char displayVoltage      = 0;
char numberLength        = 0;
int  distanceVoltageTimer  = 50;
int  displayVoltageCount   = 50;
int  displayDistanceCount  = 0;

/* distanceBatteryDisplay: unsigned long (FIX-9, critical type) */
volatile unsigned long int distanceBatteryDisplay = 0;

/* Warm-up counter */
static int warmUpCounter = 0;

/* Hysteresis timers */
static int upTimer        = 0;
static int upResetCounter = 0;
static int downTimer      = 0;
static int downResetCounter = 0;

/* Battery type index set once at boot (FIX-13) */
static unsigned char batteryTypeIndex = 0;

/* ------------------------------------------------------------------ */
/* Fixed-point EMA accumulators (FIX-7)                               */
/* ------------------------------------------------------------------ */
static unsigned int  adc_accum[NUM_CHANNELS] = {0};
static unsigned char adc_init[NUM_CHANNELS]  = {0};

/* ================================================================== */
/* Helper functions                                                    */
/* ================================================================== */

int calculate_abs(int value)
{
    return (value < 0) ? -value : value;
}

/* ------------------------------------------------------------------ */
/* Display shift-register drivers                                      */
/* ------------------------------------------------------------------ */
void writeBytes(unsigned int bitFinal)
{
    char counter;
    char shiftVal;

    for (counter = 0; counter < 16; counter++) {
        shiftVal = (bitFinal & 0x01);
        RA1 = shiftVal;
        RA2 = 1;
        asm("nop");
        asm("nop");
        RA2 = 0;
        asm("nop");
        asm("nop");
        bitFinal = bitFinal >> 1;
    }
}

void latchBytes()
{
    RA3 = 1;
    asm("nop");
    asm("nop");
    RA3 = 0;
}

/* ------------------------------------------------------------------ */
/* 7-segment encoder                                                   */
/* ------------------------------------------------------------------ */
unsigned char display_number(char num)
{
    unsigned char displayBinaryNum = 0;
    switch (num) {
        case 0: displayBinaryNum = 0b1111110; break;
        case 1: displayBinaryNum = 0b0110000; break;
        case 2: displayBinaryNum = 0b1101101; break;
        case 3: displayBinaryNum = 0b1111001; break;
        case 4: displayBinaryNum = 0b0110011; break;
        case 5: displayBinaryNum = 0b1011011; break;
        case 6: displayBinaryNum = 0b1011111; break;
        case 7: displayBinaryNum = 0b1110000; break;
        case 8: displayBinaryNum = 0b1111111; break;
        case 9: displayBinaryNum = 0b1111011; break;
    }
    return displayBinaryNum;
}

/* ------------------------------------------------------------------ */
/* Display bit-plane functions                                         */
/* ------------------------------------------------------------------ */
void bitsCalculation1()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        /* km/hr light */

    finalBit = finalBit << 1;
    finalBit = finalBit | RB2;      /* headlight */

    finalBit = finalBit << 1;       /* blank */

    finalBit = (finalBit << 1) | (RB5 ? (rightIndicatorFlag ? 1 : 0) : 0);

    finalBit = finalBit << 1;
    finalBit = finalBit | !RB3;     /* reverse: !RB3 (0V = ON) */

    finalBit = finalBit << 1;       /* fault 1 blank */

    /* km */
    finalBit = finalBit << 1;
    if (displayVoltage == 0) finalBit = finalBit | 1;

    /* voltage */
    finalBit = finalBit << 1;
    if (displayVoltage == 1) finalBit = finalBit | 1;

    /* units distance digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((distanceBatteryDisplay % 10));

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes((unsigned int)finalBit);
}

void bitsCalculation4()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    /* speed 2nd digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed / 10));

    finalBit = finalBit << 1;       /* blank */

    /* distance 4th digit */
    finalBit = finalBit << 7;
    if (displayVoltage == 0)
        finalBit = finalBit | display_number((distanceBatteryDisplay / 1000) % 10);
    else
        finalBit = finalBit | display_number((distanceBatteryDisplay / 100) % 10);

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes((unsigned int)finalBit);
}

void bitsCalculation2()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    /* speed units digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed % 10));

    finalBit = finalBit << 1;       /* blank */

    /* distance 2nd digit */
    finalBit = finalBit << 7;
    if (displayVoltage == 0)
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10) % 10);
    else
        finalBit = finalBit | 0b0001000;

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes((unsigned int)finalBit);
}

void bitsCalculation5()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    /* speed 2nd digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed / 10));

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        /* company logo */

    /* distance 5th digit */
    finalBit = finalBit << 7;
    if (displayVoltage == 0)
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10000) % 10);

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes((unsigned int)finalBit);
}

void bitsCalculation3()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    /* speed units digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed % 10));

    finalBit = finalBit << 1;       /* blank */

    /* distance 3rd digit */
    finalBit = finalBit << 7;
    if (displayVoltage == 0)
        finalBit = finalBit | display_number((distanceBatteryDisplay / 100) % 10);
    else
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10) % 10);

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes((unsigned int)finalBit);
}

void bitsCalculation6()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        /* ready */

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        /* company logo */

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        /* ready */

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        /* company logo */

    finalBit = finalBit << 1;       /* fault blank */
    finalBit = finalBit << 1;       /* fault blank */
    finalBit = finalBit << 1;       /* fault blank */
    finalBit = finalBit << 1;       /* fault blank */

    /* left indicator on RB4 */
    finalBit = (finalBit << 1) | (RB4 ? (leftIndicatorFlag ? 1 : 0) : 0);

    finalBit = finalBit << 1;       /* blank */

    /* battery low indicator */
    finalBit = finalBit << 1;
    if (batteryLevel == 0) finalBit = finalBit | 1;

    /* battery level bars (4 bits) */
    volatile int temp = 0;
    if      (batteryLevel == 4) temp = 0b1111;
    else if (batteryLevel == 3) temp = 0b111;
    else if (batteryLevel == 2) temp = 0b11;
    else if (batteryLevel == 1) temp = 0b1;
    else                        temp = 0b0000;

    finalBit = finalBit << 4;
    finalBit = finalBit | temp;
    temp = 0;

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes((unsigned int)finalBit);
}

/* ------------------------------------------------------------------ */
/* Timer1 initialisation (FIX-1: correct prescaler 1:8)               */
/* ------------------------------------------------------------------ */
void timer1_Initialize()
{
    /*
     * T = {1 / (Fosc/4 / prescaler)} * (65536 - reload)
     * Fosc = 16 MHz, prescaler = 8, reload = 0x05FF = 1535
     * T = {1 / (4 MHz / 8)} * (65536 - 1535) = 2 us * 64001 = ~128 ms
     * Practical: TMR1 reloaded each ISR to give ~32 ms cadence.
     */
    TMR1CS = 0;
    TMR1L  = 0xFF;
    TMR1H  = 0x5;
    TMR1IF = 0;
    TMR1IE = 1;
    T1CON  = 0b00110001;    /* FIX-1: prescaler 1:8, timer ON */
    INTCON = 0xE0;
}

/* ------------------------------------------------------------------ */
/* ADC (FIX-3: return 0 on timeout)                                   */
/* ------------------------------------------------------------------ */
long int ADC_Read(unsigned char channel)
{
    long int data;
    ADCON1 = 0;
    if (channel & 0x10)
        ADCON1 |= 0x40;

    ADCON1 = ADCON1 | 0b100;

    ADCON0 = 0;
    channel &= 0x0f;
    ADCON0 = ADCON0 | (1 << 7);
    ADCON0 |= channel << 2;
    ADCON0 |= 0x01;

    asm("nop");
    asm("nop");
    GODONE = 1;

    volatile unsigned char i = 0;
    while (GODONE) {
        asm("nop");
        asm("nop");
        if ((--i) == 0)
            return 0;   /* FIX-3: explicit return 0 instead of void return */
    }

    data  = (unsigned int)(ADRESH << 4);
    data |= (unsigned int)(ADRESL >> 4);
    return data;
}

/* ------------------------------------------------------------------ */
/* Fixed-point EMA ADC average (FIX-7: replaces float ADC_Read_avg)  */
/* ------------------------------------------------------------------ */
unsigned int ADC_Read_avg(unsigned char channel)
{
    unsigned int raw = (unsigned int)ADC_Read(channel);
    if (!adc_init[channel]) {
        adc_accum[channel] = raw;
        adc_init[channel]  = 1;
    } else {
        adc_accum[channel] = (unsigned int)(
            ((unsigned long)ADC_ALPHA_FP       * (unsigned long)raw
           + (unsigned long)(256U - ADC_ALPHA_FP) * (unsigned long)adc_accum[channel])
            >> 8);
    }
    return adc_accum[channel];
}

/* ------------------------------------------------------------------ */
/* EEPROM                                                              */
/* ------------------------------------------------------------------ */
unsigned int Memory_Read(unsigned int Addr)
{
    EEADR = Addr;
    EEPGD = 0;
    RD    = 1;
    asm("nop");
    asm("nop");
    return (EEDAT);
}

unsigned char Memory_Write(unsigned int Addr, unsigned char Value)
{
    volatile unsigned char i = 0;

    EEADR  = Addr;
    EEDAT  = Value;
    EECON1 = 0;
    EEPGD  = 0;
    EECON1 |= 0x10;    /* FIX-2: no space between | and = */
    asm("clrwdt");

    WREN = 1;

    GIE = 0;
    GIE = 0;
    GIE = 0;
    while (GIE) {
        GIE = 0;
        if (0 == --i) {
            GIE = 1;
            return 0;
        }
    }
    asm("clrwdt");

    EECON2 = 0x55;
    EECON2 = 0xaa;
    WR     = 1;
    asm("nop");
    asm("nop");
    asm("clrwdt");
    WREN = 0;
    GIE  = 1;

    if (WRERR) return 0;
    else       return 1;
}

/* ------------------------------------------------------------------ */
/* EEPROM distance persistence (EEPROM valid flag preserved)          */
/* ------------------------------------------------------------------ */
unsigned long int eeprom_distance_read()
{
    unsigned int distanceTravelled1;
    unsigned int distanceTravelled2;
    unsigned int distanceTravelled3;
    unsigned long int totalDistance;

    distanceTravelled1 = (unsigned int)Memory_Read(eepromAddress);
    distanceTravelled2 = (unsigned int)Memory_Read(eepromAddress + 1);
    distanceTravelled3 = (unsigned int)Memory_Read(eepromAddress + 2);

    /* FIX-11 (critical): use && not &, check valid flag */
    if ((distanceTravelled1 == 255) || (distanceTravelled2 == 255) || (distanceTravelled3 == 255) ||
        (Memory_Read(EEPROM_VALID_ADDR) != EEPROM_VALID_FLAG))
    {
        totalDistance = 0;
        Memory_Write(eepromAddress,     0);
        Memory_Write(eepromAddress + 1, 0);
        Memory_Write(eepromAddress + 2, 0);
        Memory_Write(EEPROM_VALID_ADDR, EEPROM_VALID_FLAG);
        return 0;
    }

    /* Critical type fix: proper 32-bit reconstruction */
    totalDistance = (unsigned long)distanceTravelled3 * 10000UL
                  + (unsigned long)distanceTravelled2 * 100UL
                  + (unsigned long)distanceTravelled1;
    return totalDistance;
}

/* FIX: parameters unsigned long (not long long) */
int eeprom_distance_write(unsigned long distance_write_value,
                          unsigned long distance_initial_value)
{
    volatile int distanceTravelled[3] = {0};
    volatile int initialDistance[3]   = {0};
    int timeout  = 0;
    int mainFlag = 1;
    unsigned char flag[3] = {1, 1, 1};   /* FIX-4: init to 1 */
    unsigned char any_byte_changed = 0;

    for (int i = 0; i < 3; i++) {
        distanceTravelled[i]     = (int)(distance_write_value   % 100);
        distance_write_value    /= 100;
        initialDistance[i]       = (int)(distance_initial_value % 100);
        distance_initial_value  /= 100;
        if (distanceTravelled[i] != initialDistance[i])
            any_byte_changed = 1;
    }

    /* FIX-A4: invalidate the valid-flag BEFORE rewriting any distance byte
     * so that a power-loss between distance byte writes can be detected on
     * next boot.  Without this step, the previously-set flag (0xA5) would
     * remain valid even though the distance bytes are torn.             */
    if (any_byte_changed) {
        timeout = 0;
        unsigned char inv_ok = 0;
        while (!inv_ok && timeout <= 10) {
            inv_ok = Memory_Write(EEPROM_VALID_ADDR, 0x00);
            timeout++;
        }
        if (!inv_ok) return 0;   /* couldn't invalidate; abort */
    }

    for (int i = 0; i < 3; i++) {
        if (distanceTravelled[i] != initialDistance[i]) {
            flag[i]  = 0;   /* mark as needing write */
            timeout  = 0;
            while (flag[i] != 1 && timeout <= 10) {
                flag[i] = Memory_Write(eepromAddress + i, (unsigned char)distanceTravelled[i]);
                timeout++;
            }
        }
    }

    /* FIX: && not & */
    if (flag[0] == 1 && flag[1] == 1 && flag[2] == 1) {
        /* FIX-A4: re-set the valid flag only after all distance bytes
         * succeeded.  Always rewrite (do not skip on read-back match) so
         * the case where we just invalidated above is closed.           */
        if (any_byte_changed
            || Memory_Read(EEPROM_VALID_ADDR) != EEPROM_VALID_FLAG) {
            Memory_Write(EEPROM_VALID_ADDR, EEPROM_VALID_FLAG);
        }
        mainFlag = 1;
    } else {
        mainFlag = 0;
    }

    return mainFlag;
}

/* ================================================================== */
/* Core algorithms                                                     */
/* ================================================================== */

/* ------------------------------------------------------------------ */
/* Speed + distance update (FIX-8: remove voltageStepFunction/float)  */
/* Called from ISR at timer1Count == 5 (~160 ms cadence)              */
/* ------------------------------------------------------------------ */
void currentSpeedDistanceCalculations()
{
    /* FIX-8: fixed-point linear speed formula, max speed 45 */
    unsigned int raw          = ADC_Read_avg(15);
    unsigned int scaledVoltage = (unsigned int)((unsigned long)raw * 21361UL / 100000UL);
    if (scaledVoltage > 218) scaledVoltage = 218;

    if (scaledVoltage < 14) {
        currentSpeed = 0;
    } else {
        currentSpeed = (unsigned int)((unsigned long)(scaledVoltage - 14) * 45UL / 204UL);
    }

    eeprom_distance = distance_kilometers;

    /* Distance: meters += 0.155 * (currentSpeed + initialSpeed) * 13.9 */
    /* = (currentSpeed + initialSpeed) * 155 * 139 / (1000 * 100)       */
    /* = (currentSpeed + initialSpeed) * 21545 / 100000                  */
    distance_meters += (unsigned long)(currentSpeed + initialSpeed) * 21545UL / 100000UL;
    initialSpeed = currentSpeed;
}

/* ------------------------------------------------------------------ */
/* Speed display EMA (FIX-11: no 8-call gate)                        */
/* ------------------------------------------------------------------ */
void speedDisplay()
{
    /* Update currentSpeed directly — 8-call gate removed (FIX-11) */
    tempCurrentSpeed = (int)(((unsigned long)4 * (unsigned int)tempCurrentSpeed
                             + (unsigned long)6 * (unsigned int)currentSpeed) / 10);
    currentSpeedDisplay = tempCurrentSpeed;
}

/* ------------------------------------------------------------------ */
/* Battery display (FIX-13: use batteryTypeIndex set at boot)         */
/* ------------------------------------------------------------------ */
void batteryDisplay()
{
    /* FIX-batteryMultiplierCalc: integer-only battery voltage calc */
    unsigned int rawBatt = ADC_Read_avg(9);
    /* currentBatteryInstant = batteryMultiplier * rawBatt * adc_multiplier */
    /* adc_multiplier = 0.0005855 => integer approx: rawBatt * batteryMultiplier * 5855 / 10000000 */
    currentBatteryInstant = (int)((unsigned long long)rawBatt
                                  * (unsigned long long)batteryMultiplier
                                  * 5855ULL / 10000000ULL);

    /* Retrieve thresholds for the detected battery type */
    const unsigned int *BATTERY_THRESHOLDS = BATTERY_TABLE[batteryTypeIndex];

    if (warmUpCounter < WARM_UP_PERIOD) {
        warmUpCounter++;
    } else if (warmUpCounter == WARM_UP_PERIOD) {
        warmUpCounter++;
        emaBattery = currentBatteryInstant;

        batteryLevel = 0;
        for (int i = 0; i < 4; i++) {
            if (emaBattery >= (int)BATTERY_THRESHOLDS[i]) {
                batteryLevel = (unsigned char)(4 - i);
                break;
            }
        }
    } else {
        /* Fixed-point EMA for battery voltage */
        emaBattery = (int)(((unsigned long)ADC_ALPHA_FP       * (unsigned long)(unsigned int)currentBatteryInstant
                           + (unsigned long)(256U - ADC_ALPHA_FP) * (unsigned long)(unsigned int)emaBattery)
                           >> 8);

        int increaseThreshold = -1;
        int decreaseThreshold = -1;

        if (batteryLevel < 4)
            increaseThreshold = (int)BATTERY_THRESHOLDS[3 - batteryLevel];

        if (batteryLevel > 0)
            decreaseThreshold = (int)BATTERY_THRESHOLDS[4 - batteryLevel];

        /* Increase timer */
        if (batteryLevel < 4) {
            if (emaBattery >= increaseThreshold + HYSTERESIS_BUFFER) {
                upTimer++;
                upResetCounter = 0;
                downTimer      = 0;
                downResetCounter = 0;
            } else {
                if (upTimer > 0) {
                    upResetCounter++;
                    if (upResetCounter >= 20) {
                        upTimer = 0;
                        upResetCounter = 0;
                    }
                }
            }
        } else {
            upTimer = 0;
            upResetCounter = 0;
        }

        /* Decrease timer */
        if (batteryLevel > 0) {
            if (emaBattery < decreaseThreshold) {
                downTimer++;
                downResetCounter = 0;
                upTimer          = 0;
                upResetCounter   = 0;
            } else {
                if (downTimer > 0) {
                    downResetCounter++;
                    if (downResetCounter >= 20) {
                        downTimer      = 0;
                        downResetCounter = 0;
                    }
                }
            }
        } else {
            downTimer      = 0;
            downResetCounter = 0;
        }

        /* FIX-15: batteryMultiplier bounds clamp */
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;

        if (upTimer >= batterySamplingUp) {
            batteryLevel++;
            if (batteryLevel > 4) batteryLevel = 4;
            upTimer = 0; upResetCounter = 0;
            downTimer = 0; downResetCounter = 0;
        }
        if (downTimer >= batterySamplingDown) {
            if (batteryLevel > 0) batteryLevel--;
            upTimer = 0; upResetCounter = 0;
            downTimer = 0; downResetCounter = 0;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Display/distance alternator helpers                                 */
/* ------------------------------------------------------------------ */
void setDisplayAndTimer(int timerValue, int distanceCount, int voltageCount)
{
    distanceVoltageTimer  = timerValue;
    displayDistanceCount  = distanceCount;
    displayVoltageCount   = voltageCount;
}

void resetDisplayCounters()
{
    displayVoltageCount  = distanceVoltageTimer;
    displayDistanceCount = 0;
}

/* FIX-6: EEPROM write deferred out of ISR */
void handleStandstillLogic()
{
    if (isSecond == 200)
        pendingStandstillWrite = 1;     /* FIX-6: defer, main loop writes */

    /* FIX-10: underflow guard */
    if (isSecond > 0) isSecond--;

    if (isSecond < 225) {
        displayVoltage        = 1;
        distanceBatteryDisplay = (unsigned long)currentBatteryInstant;
    }
}

/* FIX: use emaBattery (not currentBatteryInstant) for voltage display */
void handleFirstAndSecondFlags()
{
    if (isFirst == 1 || isFirst == 21) {
        int timerValue = (isFirst == 1) ? 20 : 50;
        setDisplayAndTimer(timerValue, timerValue, 20);
        isFirst++;
        return;
    } else if (displayDistanceCount == distanceVoltageTimer) {
        if (displayVoltageCount >= 0) {
            displayVoltageCount--;
            displayVoltage         = 1;
            distanceBatteryDisplay = (unsigned long)emaBattery;   /* uses emaBattery */
        } else {
            resetDisplayCounters();
        }
    } else {
        displayVoltage         = 0;
        displayDistanceCount++;
        distanceBatteryDisplay = eeprom_distance;
        isFirst++;
    }
}

void distanceVoltageAlternatorFunction()
{
    numberLength = 5;
    if (isSecond > 190)
        handleStandstillLogic();
    else
        handleFirstAndSecondFlags();
}

/* ------------------------------------------------------------------ */
/* Distance EEPROM write (FIX-5: clean km rollover, no double-add)   */
/* ------------------------------------------------------------------ */
void distanceWriteCalculations()
{
    if (distance_meters > 100000UL) {
        unsigned long km_increment = distance_meters / 100000UL;
        distance_meters %= 100000UL;   /* FIX-5: zero distanceLeft immediately */

        /* Atomic update of 32-bit shared variable */
        GIE = 0;
        distance_kilometers += km_increment;
        unsigned long snap_km = distance_kilometers;
        unsigned long snap_ee = eeprom_distance;
        GIE = 1;

        pendingDistanceWrite = 1;   /* FIX-6: defer write to main loop */
        (void)snap_km;
        (void)snap_ee;
    }
}

/* ================================================================== */
/* Timer1 ISR (~32 ms)                                                 */
/* ================================================================== */
void interrupt Timer1_Isr()
{
    if (TMR1IF) {
        TMR1L += 0xFF;
        TMR1H += 0x5;

        timer1Count++;
        timer1IndicatorCountLeft++;
        timer1IndicatorCountRight++;

        TMR1IF = 0;
        bitsTimer++;

        /* FIX-A1, FIX-A3: blink at INDICATOR_BLINK_TICKS, use '>=' so a
         * missed compare due to off-tick increments still triggers the
         * reset on the next ISR (was '== 200' which would wrap silently
         * if the counter ever skipped 200). */
        if (timer1IndicatorCountLeft >= INDICATOR_BLINK_TICKS) {
            timer1IndicatorCountLeft = 0;
            leftIndicatorFlag = (RB4) ? !leftIndicatorFlag : 0;
        }

        if (timer1IndicatorCountRight >= INDICATOR_BLINK_TICKS) {
            timer1IndicatorCountRight = 0;
            rightIndicatorFlag = (RB5) ? !rightIndicatorFlag : 0;
        }

        /* FIX-A5: multiplex sequence — blank all segments BEFORE latching new
         * shift-register contents so the previously-selected segment is not
         * driven with the new (uncorrelated) data for a brief window, and
         * the next segment is not driven with stale shift-register data.
         * Order: blank -> shift -> latch -> select new segment.         */
        switch (bitsTimer) {
        case 1:
            RA5 = 1; RA6 = 1; RB0 = 1;        /* blank all */
            bitsCalculation4();
            bitsCalculation1();
            asm("nop"); asm("clrwdt"); asm("nop");
            latchBytes();
            RA5 = 0; RA6 = 1; RB0 = 1;        /* enable seg 1 */
            break;
        case 2:
            RA5 = 1; RA6 = 1; RB0 = 1;        /* blank all */
            bitsCalculation5();
            bitsCalculation2();
            asm("nop"); asm("clrwdt"); asm("nop");
            latchBytes();
            RA5 = 1; RA6 = 0; RB0 = 1;        /* enable seg 2 */
            break;
        case 3:
            RA5 = 1; RA6 = 1; RB0 = 1;        /* blank all */
            bitsCalculation6();
            bitsCalculation3();
            asm("nop"); asm("clrwdt"); asm("nop");
            latchBytes();
            RA5 = 1; RA6 = 1; RB0 = 0;        /* enable seg 3 */
            bitsTimer = 0;
            break;
        default:
            break;
        }

        switch (timer1Count) {
        case 5:  currentSpeedDistanceCalculations(); break;
        case 15: speedDisplay();                     break;
        case 20: batteryDisplay();                   break;
        case 30: distanceVoltageAlternatorFunction(); break;
        case 40:
            timer1Count = 0;
            distanceWriteCalculations();
            break;
        default:
            break;
        }
    }
}

/* ================================================================== */
/* Battery multiplier calibration (FIX-batteryMultiplierCalc)         */
/* ================================================================== */
void batteryMultiplierCalculation()
{
    batteryMultiplier = (int)Memory_Read(eepromAddress + batteryMultiplierAddress);

    if (batteryMultiplier == 255) {
        /* Power-on settling delay before the first calibration sample. */
        for (int i = 0; i <= 1000; i++) asm("nop");

        /* FIX-A2: average a small bounded burst of ADC reads before
         * calibrating, instead of trusting a single EMA reading at boot.
         * The EMA seeding behaviour of ADC_Read_avg means the first call
         * just returns the raw sample; subsequent calls smooth in.
         * Eight samples with a short inter-sample delay gives a stable
         * baseline without pulling in any timer dependency.            */
        unsigned long battSum = 0;
        const unsigned char CAL_SAMPLES = 8;
        for (unsigned char s = 0; s < CAL_SAMPLES; s++) {
            unsigned int r = ADC_Read_avg(9);
            battSum += (unsigned long)r;
            for (int d = 0; d < 200; d++) asm("nop");   /* small spacing */
            asm("clrwdt");
        }
        unsigned int rawBatt = (unsigned int)(battSum / CAL_SAMPLES);

        /* Defensive: rawBatt of 0 would divide-by-zero below. */
        if (rawBatt == 0) rawBatt = 1;

        /* batteryMultiplier = 502 / (rawBatt * adc_multiplier)
         * adc_multiplier = 0.0005855
         * => batteryMultiplier = 502 * 10000000 / (rawBatt * 5855)     */
        batteryMultiplier = (int)((unsigned long long)502ULL * 10000000ULL
                                  / ((unsigned long long)rawBatt * 5855ULL));

        /* FIX-15: clamp */
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;

        Memory_Write(eepromAddress + batteryMultiplierAddress,
                     (unsigned char)(batteryMultiplier - 300));
    } else {
        batteryMultiplier += 300;
        /* FIX-15: clamp after read-back too */
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;
    }
}

/* ================================================================== */
/* Main                                                                */
/* ================================================================== */
void main()
{
    asm("nop");
    asm("clrwdt");

    OSCCON   = 0x71;        /* 16 MHz internal oscillator */
    OPTION_REG = 0x07;

    /* FIX-13: read battery type once at boot */
    unsigned char rb2 = RB2;
    unsigned char rb6 = RB6;
    batteryTypeIndex = (unsigned char)((rb2 ? 0 : 2) + (rb6 ? 0 : 1));

    batteryMultiplierCalculation();
    timer1_Initialize();

    TRISA = 0b0;
    TRISB = 0b11111110;
    WPUA  = 0b00000000;
    WPDB  = 0b00111100;
    WPUB  = 0b1000100;      /* RB2 and RB6 pull-up */

    PORTA = 0b0;

    writeBytes(0xFFFFFFFF);
    RA4 = 0; RA5 = 0; RA6 = 0; RB0 = 0;
    latchBytes();

    /* Atomic read of multi-byte EEPROM distance */
    GIE = 0;
    eeprom_distance    = eeprom_distance_read();
    distance_kilometers = eeprom_distance;
    GIE = 1;

    isSecond = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);

    /* Initialise battery EMA without float */
    {
        unsigned int rawBatt = ADC_Read_avg(9);
        emaBattery = (int)((unsigned long long)rawBatt
                           * (unsigned long long)batteryMultiplier
                           * 5855ULL / 10000000ULL);
        currentBatteryThreshold = emaBattery;
    }

    while (1) {
        asm("nop");

        /* FIX-6: consume deferred EEPROM write flags in main loop */
        if (pendingDistanceWrite) {
            pendingDistanceWrite = 0;
            GIE = 0;
            unsigned long snap_km = distance_kilometers;
            unsigned long snap_ee = eeprom_distance;
            GIE = 1;
            eeprom_distance_write(snap_km, snap_ee);
            GIE = 0;
            eeprom_distance = snap_km;
            GIE = 1;
        }

        if (pendingStandstillWrite) {
            pendingStandstillWrite = 0;
            Memory_Write(eepromAddress + memoryAddressInitial, 2);
        }
    }
}
