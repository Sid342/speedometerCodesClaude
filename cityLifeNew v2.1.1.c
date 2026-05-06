/*
    City Life EV Speedometer Firmware v2.1.1
    PIC16F MCU, 16MHz, Timer1 ISR ~32ms
    4-type battery detection via RB6+RB2 (60V/48V Lead Acid and Lithium)
    Left indicator on RB4, Right indicator on RB5
    Max speed: 40 km/hr

    Fixed: Timer1 prescaler, EECON1 space bug, ADC void return, EEPROM flag init,
           distance double-add, ISR EEPROM deferral, fixed-point EMA, removed
           voltageStepFunction, volatile ISR-shared globals, unsigned char types,
           speedDisplay gate removal, battery table in flash, battery type read
           once at boot, dead code removal, batteryMultiplier bounds clamp,
           corrected speed formula, removed float arithmetic.
*/

#include <cms.h>

#define Data_EEP
#define memoryAddressInitial    4
#define eepromAddress           1
#define batteryMultiplierAddress 5
#define batterySamplingDown     3000    /* samples before lowering battery level  */
#define batterySamplingUp       100     /* samples before raising battery level   */
#define distanceMultiplier_NUM  15      /* numerator:   0.15 * 100                */
#define distanceMultiplier_DEN  100     /* denominator                            */
#define maxSpeed                40      /* km/hr                                  */
#define HYSTERESIS_BUFFER       1       /* ADC counts of hysteresis               */
#define WARM_UP_PERIOD          5       /* samples to discard on boot             */
#define NUM_CHANNELS            16      /* ADC channel count                      */
#define SPEED_CHANNEL           15      /* ADC channel for speed sense            */
#define BATTERY_CHANNEL         9       /* ADC channel for battery sense          */

/* Fixed-point EMA: alpha ~ 0.1  (26/256) */
#define ADC_ALPHA_FP            26

/* -----------------------------------------------------------------------
   ISR-deferral flags — written in ISR, consumed in main loop
   ----------------------------------------------------------------------- */
volatile unsigned char pendingDistanceWrite   = 0;
volatile unsigned char pendingStandstillWrite = 0;

/* -----------------------------------------------------------------------
   Battery lookup table — 4 types × 4 thresholds, stored in flash
   Index: batteryTypeIndex = (rb6 ? 0 : 2) + (rb2 ? 1 : 0)
     0 = 60V Lead Acid  (RB6=1, RB2=0)
     1 = 48V Lead Acid  (RB6=1, RB2=1)
     2 = 60V Lithium    (RB6=0, RB2=0)
     3 = 48V Lithium    (RB6=0, RB2=1)
   ----------------------------------------------------------------------- */
static const unsigned int BATTERY_TABLE[4][4] = {
    {618, 609, 600, 593},   /* 60V Lead Acid  RB6=1 RB2=0 */
    {498, 489, 480, 473},   /* 48V Lead Acid  RB6=1 RB2=1 */
    {623, 618, 610, 601},   /* 60V Lithium    RB6=0 RB2=0 */
    {503, 498, 490, 481},   /* 48V Lithium    RB6=0 RB2=1 */
};

/* Battery type index set once at boot */
unsigned char batteryTypeIndex = 0;

int batteryMultiplier = 380;
volatile int bitsTimer = 0;

/* isFirst / isSecond: unsigned char, underflow-guarded */
volatile unsigned char isFirst  = 1;
volatile unsigned char isSecond = 0;

/* Distance Variables */
volatile unsigned long int eeprom_distance    = 0;
volatile unsigned long int distance_kilometers = 0;
volatile long int          distance_meters    = 0;

/* Battery Variables */
volatile int currentBatteryInstant   = 0;
volatile int emaBattery              = 0;

/* Battery Display Variables */
volatile unsigned char batteryLevel = 4;

/* Speed Variables */
int initialSpeed      = 0;
volatile int currentSpeed = 0;

/* Speed Display Variables */
int  tempCurrentSpeed    = 0;

/* Timer Delay Variables */
volatile unsigned char timer1Count              = 0;
volatile unsigned char timer1IndicatorCountLeft  = 0;
volatile unsigned char timer1IndicatorCountRight = 0;

/* Indicator Flashing (driven by ISR, so volatile) */
volatile char leftIndicatorFlag  = 0;
volatile char rightIndicatorFlag = 0;

/* Voltage-Distance Alternator */
volatile int  displayVoltage       = 0;
int  distanceVoltageTimer   = 50;
int  displayVoltageCount    = 50;
volatile unsigned long int distanceBatteryDisplay = 0;   /* unsigned long — 32-bit is sufficient */
int  displayDistanceCount   = 0;

/* Warm-up and EMA state */
static int warmUpCounter    = 0;

/* Hysteresis timers */
static int upTimer          = 0;
static int downTimer        = 0;
static int upResetCounter   = 0;
static int downResetCounter = 0;

/* Fixed-point EMA accumulators for ADC */
static unsigned int adc_accum[NUM_CHANNELS] = {0};
static unsigned char adc_init[NUM_CHANNELS] = {0};

/* -----------------------------------------------------------------------
   Utility
   ----------------------------------------------------------------------- */
int calculate_abs(int value)
{
    return (value < 0) ? -value : value;
}

/* -----------------------------------------------------------------------
   Display shift-register helpers
   ----------------------------------------------------------------------- */
void writeBytes(unsigned int bitFinal)
{
    char counter;
    char shiftVal;

    for (counter = 0; counter < 16; counter++)
    {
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

unsigned char display_number(char num)
{
    unsigned char displayBinaryNum = 0;

    switch (num)
    {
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

/* -----------------------------------------------------------------------
   Display multiplexing — VCC1 group A
   ----------------------------------------------------------------------- */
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
    finalBit = finalBit | !RB3;     /* reverse */

    finalBit = finalBit << 1;       /* fault 1 blank */

    /* km indicator */
    finalBit = finalBit << 1;
    if (displayVoltage == 0)
        finalBit = finalBit | 1;

    /* voltage indicator */
    finalBit = finalBit << 1;
    if (displayVoltage == 1)
        finalBit = finalBit | 1;

    /* units distance digit — 0000x */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((distanceBatteryDisplay % 10));

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes(finalBit);   /* bits 17:16 intentionally discarded — 16-bit shift register */
}

/* -----------------------------------------------------------------------
   Display multiplexing — VCC1 group B
   ----------------------------------------------------------------------- */
void bitsCalculation4()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    /* speed tens digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed / 10));

    finalBit = finalBit << 1;       /* blank */

    /* distance 4th digit — 0x000 */
    finalBit = finalBit << 7;
    if (displayVoltage == 0)
        finalBit = finalBit | display_number((distanceBatteryDisplay / 1000) % 10);
    else
        finalBit = finalBit | display_number((distanceBatteryDisplay / 100) % 10);

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes(finalBit);   /* bits 17:16 intentionally discarded — 16-bit shift register */
}

/* -----------------------------------------------------------------------
   Display multiplexing — VCC2 group A
   ----------------------------------------------------------------------- */
void bitsCalculation2()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    /* speed units digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed % 10));

    finalBit = finalBit << 1;       /* blank */

    /* distance 2nd digit — 000x0 */
    finalBit = finalBit << 7;
    if (displayVoltage == 0)
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10) % 10);
    else
        finalBit = finalBit | 0b0001000;

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes(finalBit);   /* bits 17:16 intentionally discarded — 16-bit shift register */
}

/* -----------------------------------------------------------------------
   Display multiplexing — VCC2 group B
   ----------------------------------------------------------------------- */
void bitsCalculation5()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    /* speed tens digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed / 10));

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        /* company logo */

    /* distance 5th digit — x0000 */
    finalBit = finalBit << 7;
    if (displayVoltage == 0)
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10000) % 10);

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes(finalBit);   /* bits 17:16 intentionally discarded — 16-bit shift register */
}

/* -----------------------------------------------------------------------
   Display multiplexing — VCC3 group A
   ----------------------------------------------------------------------- */
void bitsCalculation3()
{
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    /* speed units digit */
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed % 10));

    finalBit = finalBit << 1;       /* blank */

    /* distance 3rd digit — 00x00 */
    finalBit = finalBit << 7;
    if (displayVoltage == 0)
        finalBit = finalBit | display_number((distanceBatteryDisplay / 100) % 10);
    else
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10) % 10);

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes(finalBit);   /* bits 17:16 intentionally discarded — 16-bit shift register */
}

/* -----------------------------------------------------------------------
   Display multiplexing — VCC3 group B (battery + indicators)
   ----------------------------------------------------------------------- */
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

    /* left indicator — RB4 */
    finalBit = (finalBit << 1) | (RB4 ? (leftIndicatorFlag ? 1 : 0) : 0);

    finalBit = finalBit << 1;       /* blank */

    /* battery low indicator */
    finalBit = finalBit << 1;
    if (batteryLevel == 0)
        finalBit = finalBit | 1;

    int temp = 0;
    if      (batteryLevel == 4) temp = 0b1111;
    else if (batteryLevel == 3) temp = 0b111;
    else if (batteryLevel == 2) temp = 0b11;
    else if (batteryLevel == 1) temp = 0b1;
    else                        temp = 0b0000;

    finalBit = finalBit << 4;
    finalBit = finalBit | temp;
    temp = 0;

    finalBit = finalBit << 1;       /* fault blank */

    writeBytes(finalBit);   /* bits 17:16 intentionally discarded — 16-bit shift register */
}

/* -----------------------------------------------------------------------
   Timer1 initialisation
   32ms period: prescaler 1:8, Fosc=16MHz, reload=0x05FF
   T1CON = 0b00110001 (prescaler bits [5:4] = 11 = 1:8)
   ----------------------------------------------------------------------- */
void timer1_Initialize()
{
    TMR1CS = 0;
    TMR1L  = 0xFF;
    TMR1H  = 0x5;
    TMR1IF = 0;
    TMR1IE = 1;
    T1CON  = 0b00110001;    /* FIX-1: prescaler 1:8 (was 0b00000001 = 1:1) */
    INTCON = 0xE0;
}

/* -----------------------------------------------------------------------
   Raw ADC read — returns 0 on timeout (FIX-3)
   ----------------------------------------------------------------------- */
long int ADC_Read(unsigned char channel)
{
    long int data;

    ADCON1 = 0;
    if (channel & 0x10)
        ADCON1 |= 0x40;

    ADCON1 = ADCON1 | 0b100;   /* internal 2.4V reference */

    ADCON0 = 0;
    channel &= 0x0f;
    ADCON0 = ADCON0 | (1 << 7);
    ADCON0 |= channel << 2;
    ADCON0 |= 0x01;             /* ADON */

    asm("nop");
    asm("nop");
    GODONE = 1;

    volatile unsigned char i = 0;
    while (GODONE)
    {
        asm("nop");
        asm("nop");
        if ((--i) == 0)
            return 0;           /* FIX-3: was bare return (void mismatch) */
    }

    data  = (unsigned int)(ADRESH << 4);
    data |= (unsigned int)(ADRESL >> 4);

    return data;
}

/* -----------------------------------------------------------------------
   Fixed-point EMA ADC average (FIX-7: replaces float ADC_Read_avg)
   alpha ~ 0.1 implemented as 26/256
   ----------------------------------------------------------------------- */
unsigned int ADC_Read_avg(unsigned char channel)
{
    unsigned int raw = (unsigned int)ADC_Read(channel);
    if (!adc_init[channel])
    {
        adc_accum[channel] = raw;
        adc_init[channel]  = 1;
    }
    else
    {
        adc_accum[channel] = (unsigned int)(((unsigned long)ADC_ALPHA_FP * (unsigned long)raw + (unsigned long)(256U - ADC_ALPHA_FP) * (unsigned long)adc_accum[channel]) >> 8);
    }
    return adc_accum[channel];
}

/* -----------------------------------------------------------------------
   EEPROM helpers
   ----------------------------------------------------------------------- */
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
    EECON1 |= 0x10;             /* FIX-2: was "EECON1 | = 0x10" (space bug) */
    asm("clrwdt");

    WREN = 1;

    GIE = 0;
    GIE = 0;
    GIE = 0;
    while (GIE)
    {
        GIE = 0;
        if (0 == --i)
        {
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

/* -----------------------------------------------------------------------
   EEPROM distance read / write
   ----------------------------------------------------------------------- */
unsigned long int eeprom_distance_read()
{
    unsigned int distanceTravelled1;
    unsigned int distanceTravelled2;
    unsigned int distanceTravelled3;
    unsigned long int totalDistance;

    distanceTravelled1 = (int)Memory_Read(eepromAddress);
    distanceTravelled2 = (int)Memory_Read(eepromAddress + 1);
    distanceTravelled3 = (int)Memory_Read(eepromAddress + 2);

    if ((distanceTravelled1 == 255) && (distanceTravelled2 == 255) && (distanceTravelled3 == 255))
    {
        totalDistance = 0;
        Memory_Write(eepromAddress,     0);
        Memory_Write(eepromAddress + 1, 0);
        Memory_Write(eepromAddress + 2, 0);
        return 0;
    }

    totalDistance = (unsigned long)distanceTravelled3 * 10000UL
                  + (unsigned long)distanceTravelled2 * 100UL
                  + (unsigned long)distanceTravelled1;
    return totalDistance;
}

int eeprom_distance_write(unsigned long distance_write_value, unsigned long distance_initial_value)
{
    volatile int distanceTravelled[3] = {0};
    volatile int initialDistance[3]   = {0};
    int timeout  = 0;
    int mainFlag = 1;
    unsigned char flag[3] = {1, 1, 1};   /* FIX-4: was {0}, must start as 1 */

    for (int i = 0; i < 3; i++)
    {
        distanceTravelled[i]  = distance_write_value   % 100;
        distance_write_value /= 100;
        initialDistance[i]    = distance_initial_value % 100;
        distance_initial_value /= 100;
    }

    for (int i = 0; i < 3; i++)
    {
        if (distanceTravelled[i] != initialDistance[i])
        {
            timeout  = 0;
            flag[i]  = 0;
            while (flag[i] != 1 && timeout <= 10)
            {
                flag[i] = Memory_Write(eepromAddress + i, distanceTravelled[i]);
                timeout++;
            }
        }
    }

    if (flag[0] == 1 && flag[1] == 1 && flag[2] == 1)
        mainFlag = 1;
    else
        mainFlag = 0;

    return mainFlag;
}

/* -----------------------------------------------------------------------
   Speed + distance calculation (FIX-8 / FIX-Speed: replaces voltageStepFunction)
   Linear mapping: raw ADC → scaledVoltage → speed 0-40 km/hr
   scaledVoltage = raw * 21361 / 100000  (integer approximation)
   speed = (scaledVoltage - 14) * 40 / 204  clamped to [0, 40]
   ----------------------------------------------------------------------- */
void currentSpeedDistanceCalculations()
{
    unsigned int raw           = ADC_Read_avg(SPEED_CHANNEL);
    unsigned int scaledVoltage = (unsigned int)((unsigned long)raw * 21361UL / 100000UL);

    if (scaledVoltage > 218) scaledVoltage = 218;

    if (scaledVoltage < 14)
    {
        currentSpeed = 0;
    }
    else
    {
        currentSpeed = (unsigned int)((unsigned long)(scaledVoltage - 14) * 40UL / 204UL);
        if (currentSpeed > maxSpeed) currentSpeed = maxSpeed;
    }

    eeprom_distance = distance_kilometers;

    /* Distance accumulation — trapezoidal rule, integer arithmetic */
    /* distanceMultiplier = 0.15, period factor = 13.9 (500/18/2)   */
    /* Combined: 0.15 * 13.9 * (v1+v2) ≈ (v1+v2) * 2085 / 1000    */
    distance_meters += (long)((unsigned long)(currentSpeed + initialSpeed) * 2085UL / 1000UL);
    initialSpeed     = currentSpeed;
}

/* -----------------------------------------------------------------------
   Speed display — update every call (FIX-11: removed 8-call gate)
   ----------------------------------------------------------------------- */
void speedDisplay()
{
    /* Integer EMA: new = (4*old + 6*current) / 10 */
    tempCurrentSpeed  = (4 * tempCurrentSpeed + 6 * currentSpeed) / 10;
}

/* -----------------------------------------------------------------------
   Battery display (FIX-12/13: BATTERY_TABLE + batteryTypeIndex)
   ----------------------------------------------------------------------- */
void batteryDisplay()
{
    /* batteryMultiplier * ADC / 502 scaled to battery voltage integer       */
    /* No float: currentBatteryInstant = batteryMultiplier * raw * 5855/1e7  */
    /* Approximation: (batteryMultiplier * raw * 5855) / 10000000UL          */
    unsigned int rawBatt = ADC_Read_avg(BATTERY_CHANNEL);
    currentBatteryInstant = (int)((unsigned long long)batteryMultiplier *
                                  (unsigned long long)rawBatt * 5855ULL / 10000000ULL);

    const unsigned int *BATTERY_THRESHOLDS = BATTERY_TABLE[batteryTypeIndex];

    if (warmUpCounter < WARM_UP_PERIOD)
    {
        warmUpCounter++;
    }
    else if (warmUpCounter == WARM_UP_PERIOD)
    {
        warmUpCounter++;
        emaBattery = currentBatteryInstant;

        batteryLevel = 0;
        for (int i = 0; i < 4; i++)
        {
            if (emaBattery >= (int)BATTERY_THRESHOLDS[i])
            {
                batteryLevel = (unsigned char)(4 - i);
                break;
            }
        }
    }
    else
    {
        /* Integer EMA: alpha = 26/256 ~ 0.1 */
        emaBattery = (int)(((unsigned long)26UL * (unsigned long)(unsigned int)currentBatteryInstant +
                            (unsigned long)(256U - ADC_ALPHA_FP) * (unsigned long)(unsigned int)emaBattery) >> 8);

        int increaseThreshold = -1;
        int decreaseThreshold = -1;

        if (batteryLevel < 4)
            increaseThreshold = (int)BATTERY_THRESHOLDS[3 - batteryLevel];

        if (batteryLevel > 0)
            decreaseThreshold = (int)BATTERY_THRESHOLDS[4 - batteryLevel];

        /* --- Increase timer --- */
        if (batteryLevel < 4)
        {
            if (emaBattery >= increaseThreshold + HYSTERESIS_BUFFER)
            {
                upTimer++;
                upResetCounter = 0;
                downTimer      = 0;
                downResetCounter = 0;
            }
            else
            {
                if (upTimer > 0)
                {
                    upResetCounter++;
                    if (upResetCounter >= 20)
                    {
                        upTimer        = 0;
                        upResetCounter = 0;
                    }
                }
            }
        }
        else
        {
            upTimer        = 0;
            upResetCounter = 0;
        }

        /* --- Decrease timer --- */
        if (batteryLevel > 0)
        {
            if (emaBattery < decreaseThreshold)
            {
                downTimer++;
                downResetCounter = 0;
                upTimer          = 0;
                upResetCounter   = 0;
            }
            else
            {
                if (downTimer > 0)
                {
                    downResetCounter++;
                    if (downResetCounter >= 20)
                    {
                        downTimer        = 0;
                        downResetCounter = 0;
                    }
                }
            }
        }
        else
        {
            downTimer        = 0;
            downResetCounter = 0;
        }

        /* --- Level updates --- */
        if (upTimer >= batterySamplingUp)
        {
            batteryLevel++;
            if (batteryLevel > 4) batteryLevel = 4;
            upTimer = 0; upResetCounter = 0;
            downTimer = 0; downResetCounter = 0;
        }
        if (downTimer >= batterySamplingDown)
        {
            if (batteryLevel > 0) batteryLevel--;
            downTimer = 0; downResetCounter = 0;
            upTimer   = 0; upResetCounter   = 0;
        }
    }
}

/* -----------------------------------------------------------------------
   Display / voltage alternator helpers
   ----------------------------------------------------------------------- */
void setDisplayAndTimer(int timerValue, int distanceCount, int voltageCount)
{
    distanceVoltageTimer = timerValue;
    displayDistanceCount = distanceCount;
    displayVoltageCount  = voltageCount;
}

void resetDisplayCounters()
{
    displayVoltageCount  = distanceVoltageTimer;
    displayDistanceCount = 0;
}

void handleStandstillLogic()
{
    if (isSecond == 200)
        pendingStandstillWrite = 1;

    /* FIX-10: underflow guard */
    if (isSecond > 0) isSecond--;

    if (isSecond < 225)
    {
        displayVoltage          = 1;
        distanceBatteryDisplay  = (unsigned long)currentBatteryInstant;
    }
}

void handleFirstAndSecondFlags()
{
    if (isFirst == 1 || isFirst == 21)
    {
        int timerValue = (isFirst == 1) ? 20 : 50;
        setDisplayAndTimer(timerValue, timerValue, 20);
        isFirst++;
        return;
    }
    else if (displayDistanceCount == distanceVoltageTimer)
    {
        if (displayVoltageCount >= 0)
        {
            displayVoltageCount--;
            displayVoltage         = 1;
            distanceBatteryDisplay = (unsigned long)emaBattery;
        }
        else
        {
            resetDisplayCounters();
        }
    }
    else
    {
        displayVoltage         = 0;
        displayDistanceCount++;
        distanceBatteryDisplay = eeprom_distance;
        /* FIX-Audit-C: cap isFirst so unsigned char wrap (255 -> 0 -> 1)
           doesn't re-trigger the boot-time alternator setup branch. */
        if (isFirst < 200) isFirst++;
    }
}

void distanceVoltageAlternatorFunction()
{
    if (isSecond > 190)
        handleStandstillLogic();
    else
        handleFirstAndSecondFlags();
}

/* -----------------------------------------------------------------------
   Distance write calculations (FIX-5: no double-add after km rollover)
   Called from main loop via pendingDistanceWrite flag (FIX-6)
   ----------------------------------------------------------------------- */
void distanceWriteCalculations()
{
    unsigned long snapshot_meters;
    unsigned long snapshot_eeprom;

    GIE = 0;
    snapshot_meters = (unsigned long)distance_meters;
    snapshot_eeprom = eeprom_distance;
    GIE = 1;

    if (snapshot_meters > 100000)
    {
        unsigned long km_gained = snapshot_meters / 100000UL;
        unsigned long meters_rem = snapshot_meters % 100000UL;
        unsigned long new_km = snapshot_eeprom + km_gained;

        GIE = 0;
        distance_meters     = (long)meters_rem;
        distance_kilometers = new_km;
        eeprom_distance     = new_km;
        GIE = 1;

        eeprom_distance_write(new_km, snapshot_eeprom);
        /* distanceBatteryDisplay updated in alternator function, not here */
    }
}

/* -----------------------------------------------------------------------
   Battery multiplier calibration (FIX-batteryMultiplierCalc: no float)
   FIX-15: clamp to [300, 554]
   ----------------------------------------------------------------------- */
void batteryMultiplierCalculation()
{
    batteryMultiplier = (int)Memory_Read(eepromAddress + batteryMultiplierAddress);

    if (batteryMultiplier == 255)
    {
        for (int i = 0; i <= 1000; i++) asm("nop");

        unsigned int rawBatt = ADC_Read_avg(BATTERY_CHANNEL);
        /* batteryMultiplier = 502 / (rawBatt * adc_multiplier)
           adc_multiplier = 0.0005855 = 5855/10000000
           => batteryMultiplier = 502 * 10000000 / (rawBatt * 5855)          */
        /* FIX-Audit-D: if ADC returned 0 (timeout / no battery connected),
           skip the calibration write entirely. Previous behavior used
           rawBatt=1 which clamps to 554 and persists a wrong multiplier. */
        if (rawBatt == 0)
        {
            batteryMultiplier = 380;        /* sane default for this run */
            return;                         /* do NOT persist sentinel  */
        }
        batteryMultiplier = (int)((unsigned long long)502ULL * 10000000ULL /
                                  ((unsigned long long)rawBatt * 5855ULL));

        /* FIX-15: clamp [300, 554] */
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;

        Memory_Write(eepromAddress + batteryMultiplierAddress,
                     (unsigned char)(batteryMultiplier - 300));
    }
    else
    {
        batteryMultiplier += 300;

        /* FIX-15: clamp after restore */
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;
    }
}

/* -----------------------------------------------------------------------
   Timer1 ISR — ~32ms period
   EEPROM writes deferred via flags (FIX-6)
   ----------------------------------------------------------------------- */
void interrupt Timer1_Isr()
{
    if (TMR1IF)
    {
        TMR1L += 0xFF;
        TMR1H += 0x5;

        timer1Count++;
        timer1IndicatorCountLeft++;
        timer1IndicatorCountRight++;

        TMR1IF = 0;
        bitsTimer++;

        /* Indicator blink — ~480ms half-period (15 * 32ms) (FIX-Audit-A) */
        if (timer1IndicatorCountLeft >= 15)
        {
            timer1IndicatorCountLeft = 0;
            leftIndicatorFlag = (RB4) ? !leftIndicatorFlag : 0;
        }

        if (timer1IndicatorCountRight >= 15)
        {
            timer1IndicatorCountRight = 0;
            rightIndicatorFlag = (RB5) ? !rightIndicatorFlag : 0;
        }

        /* Display multiplexing — 3 VCC groups */
        switch (bitsTimer)
        {
        case 1:
            bitsCalculation4();
            bitsCalculation1();
            RA5 = 0; RA6 = 1; RB0 = 1;
            asm("nop"); asm("clrwdt"); asm("nop");
            latchBytes();
            break;
        case 2:
            bitsCalculation5();
            bitsCalculation2();
            RA5 = 1; RA6 = 0; RB0 = 1;
            asm("nop"); asm("clrwdt"); asm("nop");
            latchBytes();
            break;
        case 3:
            bitsCalculation6();
            bitsCalculation3();
            RA5 = 1; RA6 = 1; RB0 = 0;
            asm("nop"); asm("clrwdt"); asm("nop");
            latchBytes();
            bitsTimer = 0;
            break;
        default:
            break;
        }

        /* Task scheduler */
        switch (timer1Count)
        {
        case 5:
            currentSpeedDistanceCalculations();
            break;
        case 15:
            speedDisplay();
            break;
        case 20:
            batteryDisplay();
            break;
        case 30:
            distanceVoltageAlternatorFunction();
            break;
        case 40:
            timer1Count = 0;
            /* FIX-6: defer EEPROM write out of ISR.
               FIX-Audit-B: do NOT set pendingStandstillWrite here. It was
               firing every 1.28s unconditionally, writing "2" to EEPROM
               byte 5 ~2800 times/hr — would exhaust the byte's 100k write
               endurance in roughly 36 hours of operation. The standstill
               flag is properly set from handleStandstillLogic when
               isSecond hits the trigger value. */
            pendingDistanceWrite   = 1;
            break;
        default:
            break;
        }
    }
}

/* -----------------------------------------------------------------------
   Entry point
   ----------------------------------------------------------------------- */
void main()
{
    asm("nop");
    asm("clrwdt");

    OSCCON = 0x71;          /* 16MHz internal oscillator */
    OPTION_REG = 0x07;

    /* FIX-Audit-E: configure I/O direction BEFORE enabling Timer1 ISR.
       Previous order enabled the ISR (which writes RA1..RA6/RB0 for
       display mux and reads RB2..RB6 for status) before TRIS/WPU were
       set, so the first ~32 ms of operation drove indeterminate states
       and pull-ups were not yet active when battery-type pins were read. */
    TRISA = 0b0;            /* RA1-RA6 all outputs */
    TRISB = 0b11111110;     /* RB1-RB7 inputs, RB0 output */
    WPUA  = 0b00000000;
    WPDB  = 0b00111100;     /* pull-down */
    WPUB  = 0b1000100;      /* RB2 and RB6 pull-up */

    PORTA = 0b0;

    /* Brief settle for pull-ups before sampling type pins / battery */
    {
        unsigned int s;
        for (s = 0; s < 2000; s++) asm("nop");
    }

    batteryMultiplierCalculation();

    /* Boot display: all segments on */
    writeBytes(0xFFFFFFFF);
    RA4 = 0; RA5 = 0; RA6 = 0; RB0 = 0;
    latchBytes();

    /* FIX-13: read battery type pins once at boot (after pull-ups stable) */
    {
        unsigned char rb6 = RB6;
        unsigned char rb2 = RB2;
        batteryTypeIndex = (rb6 ? 0 : 2) + (rb2 ? 1 : 0);
    }

    {
        unsigned long dist_init = eeprom_distance_read();
        eeprom_distance     = dist_init;
        distance_kilometers = dist_init;
    }
    isSecond           = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);

    /* Now safe to start the ISR — all pin state and globals are valid. */
    timer1_Initialize();
    /* Main loop — ISR does the work; main consumes deferred flags */
    while (1)
    {
        /* FIX-6: consume deferred EEPROM write flags */
        if (pendingDistanceWrite)
        {
            pendingDistanceWrite = 0;
            distanceWriteCalculations();
        }
        if (pendingStandstillWrite)
        {
            pendingStandstillWrite = 0;
            Memory_Write(eepromAddress + memoryAddressInitial, 2);
        }
        asm("nop");
    }
}
