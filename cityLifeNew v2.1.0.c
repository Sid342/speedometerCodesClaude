/*
    City Life Final Code — v2.1.0 (fixed)
        Lead Acid only: 48V or 60V (selected via RB2 pull-up jumper)
        Max speed: 40 km/h
        Software indicator blink (no hardware pass-through)
        Reverse: inverted logic — 0V = reverse ON, 12V = reverse OFF (!RB3)
        LEFT INDICATOR: RB6 (PCB wiring difference — do not change)
        Display alternates between odometer distance and battery voltage
        Voltage displayed to first decimal point
        Battery level hysteresis: ~2 min to rise, ~27 min to fall (asymmetric)
*/

#include <cms.h>

// ============================================================
// CUSTOMER CONFIGURATION
// ============================================================
#define DISTANCE_CAL_NUM    10      // Odometer calibration numerator
#define DISTANCE_CAL_DEN    10      // Odometer calibration denominator
#define maxSpeed            40      // Vehicle top speed (km/h)
#define batterySamplingUp   100     // Samples above threshold before bar rises (~2 min at 640ms/sample)
#define batterySamplingDown 3000    // Samples below threshold before bar drops (~27 min at 640ms/sample)
// ============================================================

#define memoryAddressInitial    4
#define eepromAddress           1
#define batteryMultiplierAddress 5

#define HYSTERESIS_BUFFER   1   // Voltage must exceed threshold by this much to count as rising
#define WARM_UP_PERIOD      5   // Discard first N battery readings at boot for stability

// Fixed-point EMA alpha values (scaled /256): alpha = alpha_fp / 256
#define EMA_SPEED_ALPHA_FP      77  // ≈ 0.30 (speed EMA)
#define EMA_BATTERY_ALPHA_FP    51  // ≈ 0.20 (battery EMA)

// ============================================================
// ISR-SHARED GLOBALS (all volatile)
// ============================================================
volatile int batteryMultiplier = 380;
volatile int bitsTimer = 0;

volatile unsigned char isFirst = 1;
volatile unsigned char isSecond = 0;

// Distance
volatile unsigned long int eeprom_distance = 0;
volatile unsigned long int distance_kilometers = 0;
volatile long int distance_mm = 0;     // accumulator; 100000 units = 1 km

// Battery
volatile int currentBatteryInstant = 0;
volatile int emaBattery = 0;
volatile char batteryLevel = 4;

// Speed
volatile int initialSpeed = 0;
volatile int currentSpeed = 0;
volatile int currentSpeedDisplay = 0;

// Timer counters
volatile char timer1Count = 0;
volatile unsigned char timer1IndicatorCountLeft = 0;
volatile unsigned char timer1IndicatorCountRight = 0;

// Indicator flags
volatile char leftIndicatorFlag = 0;
volatile char rightIndicatorFlag = 0;

// Display alternator state
volatile int displayVoltage = 0;
volatile int distanceVoltageTimer = 50;
volatile int displayVoltageCount = 50;
volatile unsigned long int distanceBatteryDisplay = 0;
volatile int displayDistanceCount = 0;

// Deferred EEPROM write flags (set in ISR/task, consumed in main loop)
volatile unsigned char pendingDistanceWrite = 0;
volatile unsigned char pendingStandstillWrite = 0;
volatile unsigned char pendingStandstillValue = 0;

// Battery type: read once at boot (0 = 60V, 1 = 48V)
static unsigned char batteryTypeIndex = 0;

// Fixed-point EMA accumulators
static unsigned int emaSpeedRaw = 0;
static unsigned int emaBatteryRaw = 0;

// upTimer/downTimer hysteresis (batteryDisplay)
static int warmUpCounter = 0;
static int upTimer = 0;
static int downTimer = 0;
static int upResetCounter = 0;
static int downResetCounter = 0;

// Battery threshold table [type][level]: type 0=60V, type 1=48V
// FIX-12: static const in flash instead of stack-allocated per call
static const unsigned int BATTERY_TABLE[2][4] = {
    {618, 609, 600, 593},   // RB2=0: 60V Lead Acid
    {498, 489, 480, 473},   // RB2=1: 48V Lead Acid
};

// ============================================================
// SHIFT REGISTER / DISPLAY PRIMITIVES
// ============================================================

void writeBytes(unsigned int bitFinal) {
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

void latchBytes() {
    RA3 = 1;
    asm("nop");
    asm("nop");
    RA3 = 0;
}

unsigned char display_number(char num) {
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

// ============================================================
// DISPLAY BIT CALCULATIONS (32-bit shift register chain)
// ============================================================

void bitsCalculation1() {
    // VCC1 low word: km/hr LED, headlight (RB2), blank, right indicator (RB5+flag),
    //                reverse (!RB3 — inverted: 0V = ON), fault blank, km label, voltage label,
    //                units distance digit (0000x), fault blank
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        // km/hr light

    finalBit = finalBit << 1;
    finalBit = finalBit | RB2;      // headlight

    finalBit = finalBit << 1;       // blank

    finalBit = (finalBit << 1) | (RB5 ? (rightIndicatorFlag ? 1 : 0) : 0);  // right indicator

    finalBit = finalBit << 1;
    finalBit = finalBit | !RB3;     // reverse — City Life inverted: 0V = reverse ON

    finalBit = finalBit << 1;       // fault blank

    // km label
    finalBit = finalBit << 1;
    if (displayVoltage == 0) finalBit = finalBit | 1;

    // voltage label
    finalBit = finalBit << 1;
    if (displayVoltage == 1) finalBit = finalBit | 1;

    // units distance digit — 0000x
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((distanceBatteryDisplay % 10));

    finalBit = finalBit << 1;       // fault blank

    writeBytes(finalBit);
}

void bitsCalculation4() {
    // VCC1 high word: speed tens digit, blank, distance 4th digit (distance) or
    //                 voltage hundreds digit (voltage mode), fault blank
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    // speed tens digit
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeedDisplay / 10));

    finalBit = finalBit << 1;       // blank

    // distance 4th digit — 0x000
    finalBit = finalBit << 7;
    if (displayVoltage == 0) {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 1000) % 10);
    } else {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 100) % 10);
    }

    finalBit = finalBit << 1;       // fault blank

    writeBytes(finalBit);
}

void bitsCalculation2() {
    // VCC2 low word: speed units digit, blank, distance 2nd digit (distance) or dash (voltage), fault blank
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    // speed units digit
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeedDisplay % 10));

    finalBit = finalBit << 1;       // blank

    // distance 2nd digit — 000x0
    finalBit = finalBit << 7;
    if (displayVoltage == 0) {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10) % 10);
    } else {
        finalBit = finalBit | 0b0001000;    // dash segment in voltage mode
    }

    finalBit = finalBit << 1;       // fault blank

    writeBytes(finalBit);
}

void bitsCalculation5() {
    // VCC2 high word: speed tens digit, company logo, distance 5th digit (distance only)
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    // speed tens digit
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeedDisplay / 10));

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        // company logo

    // distance 5th digit — x0000 (blank in voltage mode)
    finalBit = finalBit << 7;
    if (displayVoltage == 0) {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10000) % 10);
    }

    finalBit = finalBit << 1;       // fault blank

    writeBytes(finalBit);
}

void bitsCalculation3() {
    // VCC3 low word: speed units digit, blank, distance 3rd digit (distance) or
    //                voltage tens digit (voltage mode), fault blank
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    // speed units digit
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeedDisplay % 10));

    finalBit = finalBit << 1;       // blank

    // distance 3rd digit — 00x00
    finalBit = finalBit << 7;
    if (displayVoltage == 0) {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 100) % 10);
    } else {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10) % 10);
    }

    finalBit = finalBit << 1;       // fault blank

    writeBytes(finalBit);
}

void bitsCalculation6() {
    // VCC3 high word: ready x2, logo x2, fault blanks x4,
    //                 LEFT INDICATOR on RB6 (PCB hardware wiring — do not change to RB4),
    //                 blank, low battery LED, battery bars [4:1], fault blank
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        // ready

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        // company logo

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        // ready

    finalBit = finalBit << 1;
    finalBit = finalBit | 1;        // company logo

    finalBit = finalBit << 1;       // fault blank
    finalBit = finalBit << 1;       // fault blank
    finalBit = finalBit << 1;       // fault blank
    finalBit = finalBit << 1;       // fault blank

    // LEFT INDICATOR — RB6 is the left indicator input on this PCB (hardware variant, not a bug)
    finalBit = (finalBit << 1) | (RB6 ? (leftIndicatorFlag ? 1 : 0) : 0);

    finalBit = finalBit << 1;       // blank

    // low battery LED
    finalBit = finalBit << 1;
    if (batteryLevel == 0) finalBit = finalBit | 1;

    // battery bar bits [4:1]
    // FIX-19: dropped `volatile` on automatic local — forced memory access on every read in ISR
    int temp = 0;
    if      (batteryLevel == 4) temp = 0b1111;
    else if (batteryLevel == 3) temp = 0b0111;
    else if (batteryLevel == 2) temp = 0b0011;
    else if (batteryLevel == 1) temp = 0b0001;
    else                        temp = 0b0000;

    finalBit = finalBit << 4;
    finalBit = finalBit | temp;

    finalBit = finalBit << 1;       // fault blank

    writeBytes(finalBit);
}

// ============================================================
// TIMER1 INITIALIZATION
// FIX-1: T1CON 0b00110001 (prescaler 1:8 for 32ms period)
// FIX-2: INTCON 0xC0 (GIE + PEIE only, no spurious TMR0IE)
// ============================================================
void timer1_Initialize() {
    /*
        Timer period: T = {1 / (Fosc/4 / prescaler)} × (65536 - [TMR1H:TMR1L])
        Target: 32ms → prescaler 1:8, TMR1H:TMR1L = 0x05FF
    */
    TMR1CS = 0;
    TMR1L = 0xFF;
    TMR1H = 0x5;
    TMR1IF = 0;
    TMR1IE = 1;
    T1CON = 0b00110001;     // FIX-1: prescaler 1:8 (was 0b00000001 = 1:1 → 4ms, wrong)
    INTCON = 0xC0;          // FIX-2: GIE + PEIE only (was 0xE0 which also set TMR0IE — no handler)
}

// ============================================================
// ADC
// FIX-3: return 0 on timeout (was bare return → undefined behavior)
// ============================================================
long int ADC_Read(unsigned char channel) {
    long int data;
    ADCON1 = 0;
    if (channel & 0x10)
        ADCON1 |= 0x40;

    ADCON1 = ADCON1 | 0b100;   // internal 2.4V reference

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
            return 0;   // FIX-3: return defined value on timeout (was bare return)
    }

    data = (unsigned int)(ADRESH << 4);
    data |= (unsigned int)(ADRESL >> 4);
    return data;
}

// ============================================================
// FIX-7: Fixed-point EMA ADC read (replaces float ADC_Read_avg)
// alpha_fp/256 ≈ alpha; accumulator is the running average × 1
// ============================================================
unsigned int ADC_Read_avg_fp(unsigned char channel, unsigned int *accumulator, unsigned char alpha_fp) {
    unsigned int new_sample = (unsigned int)ADC_Read(channel);
    *accumulator = (unsigned int)(
        ((unsigned long)alpha_fp * new_sample
         + (unsigned long)(256 - alpha_fp) * (*accumulator)) >> 8);
    return *accumulator;
}

// ============================================================
// EEPROM
// ============================================================
unsigned int Memory_Read(unsigned int Addr) {
    EEADR = Addr;
    EEPGD = 0;
    RD = 1;
    asm("nop");
    asm("nop");
    return (EEDAT);
}

unsigned char Memory_Write(unsigned int Addr, unsigned char Value) {
    volatile unsigned char i = 0;
    // FIX-21: poll WR before starting next write. The previous Memory_Write returned
    // immediately after setting WR=1 (without waiting for completion). On rapid
    // back-to-back writes (e.g. 3 distance bytes), loading EEADR/EEDAT for the new
    // write while the previous EEPROM write was still in progress could corrupt the
    // in-flight write. WR self-clears in hardware when the write completes (~2-5ms).
    volatile unsigned int wr_timeout = 0;
    while (WR) {
        asm("clrwdt");
        if (++wr_timeout > 60000) break;   // safety bail (~> max EEPROM write time)
    }
    EEADR = Addr;
    EEDAT = Value;
    EECON1 = 0;
    EEPGD = 0;
    EECON1 |= 0x10;     // FIX-2b: was "EECON1 | = 0x10" (space = no-op, unlock never set)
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
    WR = 1;
    asm("nop");
    asm("nop");
    asm("clrwdt");
    WREN = 0;
    GIE = 1;

    if (WRERR) return 0;
    else return 1;
}

unsigned long int eeprom_distance_read() {
    unsigned int d1 = (unsigned int)Memory_Read(eepromAddress);
    unsigned int d2 = (unsigned int)Memory_Read(eepromAddress + 1);
    unsigned int d3 = (unsigned int)Memory_Read(eepromAddress + 2);

    // FIX-20: was `&` (bitwise) — works for 0/1 booleans but no short-circuit and
    // misleading; use `&&` (logical AND) for clarity and to allow short-circuit evaluation
    if ((d1 == 255) && (d2 == 255) && (d3 == 255)) {
        Memory_Write(eepromAddress, 0);
        Memory_Write(eepromAddress + 1, 0);
        Memory_Write(eepromAddress + 2, 0);
        return 0;
    }
    return (unsigned long int)(d3 * 10000UL + d2 * 100UL + d1);
}

// FIX-4: flag[3]={1,1,1}; set flag[i]=0 just before each write so unchanged bytes keep flag=1
// FIX-16b: parameter type changed to unsigned long int (was long long int — 64-bit on 8-bit PIC)
int eeprom_distance_write(unsigned long int distance_write_value, unsigned long int distance_initial_value) {
    volatile int distanceTravelled[3] = {0};
    volatile int initialDistance[3] = {0};
    int timeout = 0;
    int mainFlag = 1;
    int flag[3] = {1, 1, 1};   // FIX-4: start all success; set 0 only before a write attempt

    for (int i = 0; i < 3; i++) {
        distanceTravelled[i] = (int)(distance_write_value % 100);
        distance_write_value /= 100;
        initialDistance[i] = (int)(distance_initial_value % 100);
        distance_initial_value /= 100;
    }

    for (int i = 0; i < 3; i++) {
        if (distanceTravelled[i] != initialDistance[i]) {
            timeout = 0;
            flag[i] = 0;    // FIX-4: mark as not-yet-written before the attempt
            while (flag[i] != 1 && timeout <= 10) {
                flag[i] = Memory_Write(eepromAddress + i, (unsigned char)distanceTravelled[i]);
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

// ============================================================
// SPEED AND DISTANCE
// FIX-8: Remove voltageStepFunction; integer formula maps full 10-bit ADC to 0..maxSpeed
// FIX-12: Remove double ADC read (speedVoltage global was written but never read)
// ============================================================

void currentSpeedDistanceCalculations() {
    // Scale raw ADC → scaledVoltage: raw × speedMultiplier × adc_multiplier_speed
    //   = raw × 350 × 0.0006103 = raw × 0.21361
    //   Integer: raw × 21361 / 100000
    // At ADC max (1023): 1023 × 21361 / 100000 = 218
    // Deadband below 14; linear from 14→218 maps to 0→maxSpeed
    unsigned int raw = ADC_Read_avg_fp(15, &emaSpeedRaw, EMA_SPEED_ALPHA_FP);
    unsigned int scaledVoltage = (unsigned int)((unsigned long)raw * 21361UL / 100000UL);

    if (scaledVoltage >= 218) {
        currentSpeed = maxSpeed;
    } else if (scaledVoltage > 14) {
        currentSpeed = (unsigned int)((unsigned long)(scaledVoltage - 14) * (unsigned long)maxSpeed / 204UL);
    } else {
        currentSpeed = 0;
    }

    // Distance accumulation: integer, no float
    // 0.15 (distanceMultiplier) × 13.9 (speed→m/s) = 2.085 ≈ 15/10 × DISTANCE_CAL_NUM/DEN
    distance_mm += (long int)((unsigned long)(currentSpeed + initialSpeed)
                               * 15UL * (unsigned long)DISTANCE_CAL_NUM
                               / (10UL * (unsigned long)DISTANCE_CAL_DEN));

    eeprom_distance = distance_kilometers;  // keep display copy in sync
    initialSpeed = currentSpeed;
}

// FIX-11: Remove 8-call gate (was 1.92s lag); average on every call (480ms cycle)
void speedDisplay() {
    currentSpeedDisplay = (currentSpeedDisplay + currentSpeed) / 2;
}

// ============================================================
// BATTERY
// FIX-12: BATTERY_TABLE in flash (static const), not stack-allocated per call
// FIX-13: batteryTypeIndex read once at boot
// FIX-7b: fixed-point EMA for battery voltage
// ============================================================
void batteryDisplay() {
    // Fixed-point scaled: raw × batteryMultiplier × 5855 / 10000000
    // (adc_multiplier = 0.0005855; result in tenths-of-volt × 10 for display)
    unsigned int rawBatt = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_BATTERY_ALPHA_FP);
    currentBatteryInstant = (int)((unsigned long)rawBatt
                                  * (unsigned long)batteryMultiplier
                                  * 5855UL / 10000000UL);
    emaBattery = currentBatteryInstant;     // emaBattery carries the EMA-filtered voltage value

    // Threshold table: [type][level-index], level-index 0 = highest threshold
    const unsigned int *thresholds = BATTERY_TABLE[batteryTypeIndex];

    if (warmUpCounter < WARM_UP_PERIOD) {
        warmUpCounter++;
        return;
    } else if (warmUpCounter == WARM_UP_PERIOD) {
        warmUpCounter++;
        emaBattery = currentBatteryInstant;
        batteryLevel = 0;
        for (int i = 0; i < 4; i++) {
            if (emaBattery >= (int)thresholds[i]) {
                batteryLevel = 4 - i;
                break;
            }
        }
        return;
    }

    // EMA already updated above via ADC_Read_avg_fp; emaBattery = currentBatteryInstant

    int increaseThreshold = -1;
    int decreaseThreshold = -1;

    if (batteryLevel < 4)
        increaseThreshold = (int)thresholds[3 - batteryLevel];
    if (batteryLevel > 0)
        decreaseThreshold = (int)thresholds[4 - batteryLevel];

    // --- Increase timer ---
    if (batteryLevel < 4) {
        if (emaBattery >= increaseThreshold + HYSTERESIS_BUFFER) {
            upTimer++;
            upResetCounter = 0;
            downTimer = 0;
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

    // --- Decrease timer ---
    if (batteryLevel > 0) {
        if (emaBattery < decreaseThreshold) {
            downTimer++;
            downResetCounter = 0;
            upTimer = 0;
            upResetCounter = 0;
        } else {
            if (downTimer > 0) {
                downResetCounter++;
                if (downResetCounter >= 20) {
                    downTimer = 0;
                    downResetCounter = 0;
                }
            }
        }
    } else {
        downTimer = 0;
        downResetCounter = 0;
    }

    // --- Level update ---
    if (upTimer >= batterySamplingUp) {
        batteryLevel++;
        if (batteryLevel > 4) batteryLevel = 4;
        upTimer = 0; upResetCounter = 0; downTimer = 0; downResetCounter = 0;
    }
    if (downTimer >= batterySamplingDown) {
        batteryLevel--;
        if (batteryLevel < 0) batteryLevel = 0;
        upTimer = 0; upResetCounter = 0; downTimer = 0; downResetCounter = 0;
    }
}

// ============================================================
// DISPLAY ALTERNATOR HELPERS
// ============================================================

void setDisplayAndTimer(int timerValue, int distanceCount, int voltageCount) {
    distanceVoltageTimer = timerValue;
    displayDistanceCount = distanceCount;
    displayVoltageCount = voltageCount;
}

void resetDisplayCounters() {
    displayVoltageCount = distanceVoltageTimer;
    displayDistanceCount = 0;
}

// FIX-6: No EEPROM write inside ISR path; set deferred flag instead
// FIX-10b: underflow guard on isSecond
void handleStandstillLogic() {
    if (isSecond == 200) {
        // FIX-6: defer EEPROM write to main loop
        pendingStandstillValue = 2;
        pendingStandstillWrite = 1;
    }

    // FIX-10b: guard against underflow (isSecond is unsigned char)
    if (isSecond > 0) isSecond--;

    if (isSecond < 225) {
        displayVoltage = 1;
        distanceBatteryDisplay = currentBatteryInstant;
    }
}

void handleFirstAndSecondFlags() {
    if (isFirst == 1 || isFirst == 21) {
        int timerValue = (isFirst == 1) ? 20 : 50;
        setDisplayAndTimer(timerValue, timerValue, 20);
        isFirst++;
        return;
    } else if (displayDistanceCount == distanceVoltageTimer) {
        if (displayVoltageCount >= 0) {
            displayVoltageCount--;
            displayVoltage = 1;
            distanceBatteryDisplay = emaBattery;
        } else {
            resetDisplayCounters();
        }
    } else {
        displayVoltage = 0;
        displayDistanceCount++;
        distanceBatteryDisplay = eeprom_distance;
        isFirst++;
    }
}

// FIX (dead branch): collapse redundant RB6 branch — both paths were identical
// FIX-18: removed dead numberLength assignment (variable was set here, never read)
void distanceVoltageAlternatorFunction() {
    if (isSecond > 190)
        handleStandstillLogic();
    else
        handleFirstAndSecondFlags();
}

// FIX-5: Remove double-add; rename to distanceRolloverCheck
// FIX-6: defer EEPROM write via pendingDistanceWrite flag
void distanceRolloverCheck() {
    if (distance_mm > 100000) {
        distance_kilometers = distance_mm / 100000;
        distance_mm %= 100000;
        distance_kilometers += eeprom_distance;
        // FIX-6: defer to main loop
        pendingDistanceWrite = 1;
        // FIX-5: removed double-add (was adding dead currentSpeedDecimal/initialSpeedDecimal, always 0)
    }
}

// ============================================================
// ISR — Timer1 every 32ms
// Display mux (bitsTimer 1→3) + task scheduler (timer1Count 5/15/20/30/40)
// Note: leftIndicatorFlag toggled from RB4 in ISR; displayed via RB6 in bitsCalculation6
//       — both correct for this hardware variant
// ============================================================
void interrupt Timer1_Isr() {
    if (TMR1IF) {
        TMR1L += 0xFF;
        TMR1H += 0x5;

        timer1Count += 1;
        timer1IndicatorCountLeft += 1;
        timer1IndicatorCountRight += 1;

        TMR1IF = 0;
        bitsTimer += 1;

        // Indicator blink: count=200 → 200×32ms = 6.4s half-period
        if (timer1IndicatorCountLeft == 200) {
            timer1IndicatorCountLeft = 0;
            leftIndicatorFlag = (RB4) ? !leftIndicatorFlag : 0;
        }
        if (timer1IndicatorCountRight == 200) {
            timer1IndicatorCountRight = 0;
            rightIndicatorFlag = (RB5) ? !rightIndicatorFlag : 0;
        }

        // Display multiplexer
        switch (bitsTimer) {
            case 1:
                bitsCalculation4();
                bitsCalculation1();
                RA5 = 0; RA6 = 1; RB0 = 1;     // VCC1 on
                asm("nop"); asm("clrwdt"); asm("nop");
                latchBytes();
                break;
            case 2:
                bitsCalculation5();
                bitsCalculation2();
                RA5 = 1; RA6 = 0; RB0 = 1;     // VCC2 on
                asm("nop"); asm("clrwdt"); asm("nop");
                latchBytes();
                break;
            case 3:
                bitsCalculation6();
                bitsCalculation3();
                RA5 = 1; RA6 = 1; RB0 = 0;     // VCC3 on
                asm("nop"); asm("clrwdt"); asm("nop");
                latchBytes();
                bitsTimer = 0;
                break;
            default:
                break;
        }

        // Task scheduler
        switch (timer1Count) {
            case 5:  currentSpeedDistanceCalculations(); break;
            case 15: speedDisplay();                     break;
            case 20: batteryDisplay();                   break;
            case 30: distanceVoltageAlternatorFunction(); break;
            case 40:
                timer1Count = 0;
                distanceRolloverCheck();
                break;
            default: break;
        }
    }
}

// ============================================================
// BATTERY MULTIPLIER AUTO-CALIBRATION
// FIX-16: clamp to 300–554 before storing (554≠0xFF avoids uncalibrated sentinel)
// FIX-7c: fixed-point calculation replaces float
// ============================================================
void batteryMultiplierCalculation() {
    batteryMultiplier = Memory_Read(eepromAddress + batteryMultiplierAddress);

    if (batteryMultiplier == 255) {
        // First boot: compute multiplier from raw ADC
        for (int i = 0; i <= 1000; i++) asm("nop");    // settling delay

        unsigned int rawBatt = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_BATTERY_ALPHA_FP);
        // batteryZero = rawBatt × adc_multiplier = rawBatt × 0.0005855 = rawBatt × 5855 / 10000000
        // batteryMultiplier = 502 / batteryZero = 502 × 10000000 / (rawBatt × 5855)
        batteryMultiplier = (int)((unsigned long long)502ULL * 10000000ULL
                                  / ((unsigned long long)rawBatt * 5855ULL));

        // FIX-16: clamp before store. Upper bound 554 (not 555) — 555-300=255=0xFF sentinel
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;

        Memory_Write(eepromAddress + batteryMultiplierAddress,
                     (unsigned char)(batteryMultiplier - 300));
    } else {
        batteryMultiplier += 300;
    }
}

// ============================================================
// MAIN
// ============================================================
void main() {
    asm("nop");
    asm("clrwdt");

    OSCCON = 0x71;          // 16MHz internal oscillator
    OPTION_REG = 0x07;

    // FIX-23: configure GPIO direction and pull resistors BEFORE any peripheral I/O.
    // The original code called batteryMultiplierCalculation() (ADC + EEPROM) and
    // timer1_Initialize() (which enables GIE — ISR can fire driving the shift
    // register on RA1/RA2/RA3) while TRISA/TRISB/WPDB/WPUB were still at their
    // power-on defaults. Pin levels were undefined during early-boot ADC sample
    // and the first few ISR ticks could write to pins that had not yet been
    // declared as outputs.
    TRISA = 0b0;            // RA1–RA6 all outputs
    TRISB = 0b11111110;     // RB0 output; RB1–RB7 inputs
    WPUA = 0b00000000;
    // FIX-22: RB2 had BOTH pull-down (WPDB bit 2) AND pull-up (WPUB bit 2) enabled —
    // resistor short / wasted current. RB2 is the battery-type jumper-to-GND, so
    // a pull-up is correct (open jumper = 1, closed jumper = 0). Removed RB2 from
    // WPDB. Also rewrote WPUB literal as full 8 bits to avoid ambiguity (was
    // 7 digits `0b1000100` which is harder to read but resolves to the same value).
    WPDB = 0b00111000;      // pull-down on RB3, RB4, RB5 (was 0b00111100 — RB2 conflict)
    WPUB = 0b01000100;      // pull-up on RB2 (battery-type jumper) and RB6 (left indicator gate)
    PORTA = 0b0;

    // FIX-23: battery multiplier (which uses ADC + EEPROM) now runs after GPIO setup
    batteryMultiplierCalculation();

    // Boot display: all segments on briefly
    writeBytes(0xFFFFFFFF);
    RA4 = 0; RA5 = 0; RA6 = 0; RB0 = 0;
    latchBytes();

    // FIX-12/13: Read battery type once at boot (RB2 jumper: 0=60V, 1=48V)
    batteryTypeIndex = (RB2 == 0) ? 0 : 1;

    eeprom_distance = eeprom_distance_read();

    // FIX-10: isSecond is unsigned char; cast from Memory_Read is safe (0–255)
    isSecond = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);
    distance_kilometers = eeprom_distance;

    // FIX-23: Timer1 (which enables GIE) is now initialized last so the ISR cannot
    // fire while configuration is still in progress. Boot battery sample (formerly
    // stored in dead `currentBattery`) was removed — it was never read by any
    // display function; battery EMA accumulator `emaBatteryRaw` was already
    // primed by batteryMultiplierCalculation.
    timer1_Initialize();

    // FIX-6: Main loop handles all deferred EEPROM writes
    while (1) {
        if (pendingDistanceWrite) {
            pendingDistanceWrite = 0;
            eeprom_distance_write(distance_kilometers, eeprom_distance);
            eeprom_distance = distance_kilometers;
        }
        if (pendingStandstillWrite) {
            pendingStandstillWrite = 0;
            Memory_Write(eepromAddress + memoryAddressInitial, pendingStandstillValue);
        }
        asm("nop");
    }
}
