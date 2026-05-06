/*
    Allfine Final Code
        max speed is around 30 km/hr
        blinking of indicators is through the code
        no reverse option is present
        trip distance is shown that resets post 100 km. Simultaneously, the voltage is also shown (VV_DD - xxxxx)
        Total kilometers are shown at the start and then the trip distance is shown
        48V and 60V - grey wire, lead/lithium - purple wire
*/

#include <cms.h>

// ============================================================
// CUSTOMER CONFIGURATION — edit only this section per vehicle
// ============================================================
#define DISTANCE_CAL_NUM    10    // Odometer calibration numerator
#define DISTANCE_CAL_DEN    10    // Odometer calibration denominator
#define maxSpeed            30    // Vehicle top speed (km/h)
#define batterySamplingDelayStill  10  // Samples before battery level update
// ============================================================

#define memoryAddressInitial 4
#define eepromAddress 1
#define batteryMultiplierAddress 5

#define HYSTERESIS_BUFFER 4
#define WARM_UP_PERIOD 5

// Fixed-point EMA constants
#define EMA_SPEED_ALPHA_FP    77   // ≈ 0.30  (77/256)
#define EMA_BATTERY_ALPHA_FP  51   // ≈ 0.20  (51/256)

// Distance accumulation: 0.173 * 13.9 ≈ 2.4047 per (km/h sum) per ISR tick
// Integer: (currentSpeed + initialSpeed) * 24 / 10  (units where 100000 = 1 km)
#define DIST_K_NUM  24
#define DIST_K_DEN  10

// ---- ISR-write-deferred flags ----
volatile unsigned char pendingDistanceWrite  = 0;
volatile unsigned char pendingStandstillWrite = 0;
volatile unsigned char pendingStandstillValue = 0;

// ---- Battery type (read once at boot) ----
volatile unsigned char batteryVoltageType = 48;  // 48 or 60

int batteryMultiplier = 380;
volatile int bitsTimer = 0;
volatile int batterySampling = 0;

volatile unsigned char isSecond = 0;

volatile unsigned long int eeprom_distance    = 0;
volatile unsigned long int distance_kilometers = 0;
volatile unsigned long int distance_mm         = 0;   // accumulator; 100000 units = 1 km
volatile unsigned long int trip_distance       = 0;
volatile unsigned char distance_shown = 0;

volatile int currentBattery          = 0;
volatile int currentBatteryThreshold = 0;
volatile int currentBatteryInstant   = 0;

volatile unsigned char initialBatteryLevel = 4;
volatile unsigned char currentBatteryLevel = 4;
volatile unsigned char batteryLevel        = 4;

volatile int initialSpeed = 0;
volatile int currentSpeed = 0;

// AUDIT-FIX: timer1Count compared to values up to 40; safer as unsigned.
// AUDIT-FIX: indicator counts compared to 150 — exceeds signed-char range (-128..127);
//            on a compiler defaulting to signed char this would never match → no blink.
volatile unsigned char timer1Count              = 0;
volatile unsigned char timer1IndicatorCountLeft  = 0;
volatile unsigned char timer1IndicatorCountRight = 0;

volatile unsigned char leftIndicatorFlag  = 0;
volatile unsigned char rightIndicatorFlag = 0;

volatile int displayVoltage  = 0;
volatile unsigned long int distanceBatteryDisplay = 0;  // 5-digit display value, fits in 32-bit
volatile unsigned char numberLength        = 0;

static unsigned int emaSpeedRaw    = 0;
static unsigned int emaBatteryRaw  = 0;
static int emaBattery    = 0;
static int warmUpCounter = 0;

// ---- Utility ----

int roundBatteryValue(int batteryValue) {
    int pointVal = batteryValue % 10;
    return (batteryValue / 10) + (pointVal >= 5 ? 1 : 0);
}

// ---- Shift register ----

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

// ---- 7-segment encoding ----

// AUDIT-FIX: param is unsigned to avoid signed-char promotion issues when callers
// pass intermediate results (e.g. distanceBatteryDisplay / 10000 % 10). All cases
// are 0..9 so the cast is benign, but the contract is now explicit.
unsigned char display_number(unsigned char num) {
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

// ---- Display bit builders ----

void bitsCalculation1() {
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;
    finalBit = finalBit << 1;
    finalBit = finalBit | 1;  // km/hr light
    finalBit = finalBit << 1;
    finalBit = finalBit << 1;  // blank
    finalBit = (finalBit << 1) | (RB5 ? (rightIndicatorFlag ? 1 : 0) : 0);
    finalBit = finalBit << 1;
    finalBit = finalBit | RB3;  // no reverse — pass through
    finalBit = finalBit << 1;   // fault 1 blank
    // km label
    finalBit = finalBit << 1;
    if (displayVoltage == 0) finalBit = finalBit | 1;
    // voltage label
    finalBit = finalBit << 1;
    if (displayVoltage == 1) finalBit = finalBit | 1;
    // units distance digit
    finalBit = finalBit << 7;
    if (numberLength == 1) {
        finalBit = finalBit | display_number((distanceBatteryDisplay % 10));
    } else {
        finalBit = finalBit | display_number((trip_distance % 10));
    }
    finalBit = finalBit << 1;
    writeBytes(finalBit);
}

void bitsCalculation4() {
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;
    // speed tens digit
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed / 10));
    finalBit = finalBit << 1;  // blank
    // distance 4th digit
    finalBit = finalBit << 7;
    if (numberLength == 1) {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 1000) % 10);
    } else {
        finalBit = finalBit | display_number((roundBatteryValue(currentBattery)) % 10);
    }
    finalBit = finalBit << 1;
    writeBytes(finalBit);
}

void bitsCalculation2() {
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;
    // speed units digit
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed % 10));
    finalBit = finalBit << 1;  // blank
    // distance 2nd digit
    finalBit = finalBit << 7;
    if (numberLength == 1) {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10) % 10);
    } else {
        finalBit = finalBit | display_number((trip_distance / 10) % 10);
    }
    finalBit = finalBit << 1;
    writeBytes(finalBit);
}

void bitsCalculation5() {
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;
    // speed tens digit
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed / 10));
    finalBit = finalBit << 1;
    finalBit = finalBit | 1;  // company logo
    // distance 5th digit
    finalBit = finalBit << 7;
    if (numberLength == 1) {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 10000) % 10);
    } else {
        finalBit = finalBit | display_number((roundBatteryValue(currentBattery) / 10) % 10);
    }
    finalBit = finalBit << 1;
    writeBytes(finalBit);
}

void bitsCalculation3() {
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;
    // speed units digit
    finalBit = finalBit << 7;
    finalBit = finalBit | display_number((currentSpeed % 10));
    finalBit = finalBit << 1;
    // distance 3rd digit
    finalBit = finalBit << 7;
    if (numberLength == 1) {
        finalBit = finalBit | display_number((distanceBatteryDisplay / 100) % 10);
    } else {
        finalBit = finalBit | 0b0001000;  // dash
    }
    finalBit = finalBit << 1;
    writeBytes(finalBit);
}

void bitsCalculation6() {
    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit << 1;
    finalBit = finalBit << 1;
    finalBit = finalBit | 1;  // ready
    finalBit = finalBit << 1;
    finalBit = finalBit | 1;  // company logo
    finalBit = finalBit << 1;
    finalBit = finalBit | 1;  // ready
    finalBit = finalBit << 1;
    finalBit = finalBit | 1;  // company logo
    finalBit = finalBit << 1;  // fault
    finalBit = finalBit << 1;  // fault
    finalBit = finalBit << 1;  // fault
    finalBit = finalBit << 1;  // fault
    finalBit = (finalBit << 1) | (RB4 ? (leftIndicatorFlag ? 1 : 0) : 0);  // left indicator
    finalBit = finalBit << 1;  // blank
    // battery low LED
    finalBit = finalBit << 1;
    if (batteryLevel == 0) finalBit = finalBit | 1;
    // battery level bars (0–4)
    // AUDIT-FIX: dropped `volatile` from local — function-local has no concurrent writer
    // (this code runs inside the ISR), so volatile only inhibits register allocation.
    unsigned char temp = 0;
    if      (batteryLevel == 4) temp = 0b1111;
    else if (batteryLevel == 3) temp = 0b111;
    else if (batteryLevel == 2) temp = 0b11;
    else if (batteryLevel == 1) temp = 0b1;
    else                        temp = 0b0000;
    finalBit = finalBit << 4;
    finalBit = finalBit | temp;
    temp = 0;
    finalBit = finalBit << 1;
    writeBytes(finalBit);
}

// ---- Timer1 init ----

void timer1_Initialize() {
    TMR1CS = 0;
    TMR1L  = 0xFF;
    TMR1H  = 0x5;
    TMR1IF = 0;
    TMR1IE = 1;
    T1CON  = 0b00110001;   // FIX-1: prescaler 1:8 → 32ms period (was 0b00000001)
    INTCON = 0xC0;          // FIX-1: GIE + PEIE only, no TMR0IE (was 0xE0)
}

// ---- ADC ----

long int ADC_Read(unsigned char channel) {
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
            return 0;   // FIX-3: return 0 on timeout (was bare return — undefined behavior)
    }
    data = (unsigned int)(ADRESH << 4);
    data |= (unsigned int)(ADRESL >> 4);
    return data;
}

// FIX-7: Fixed-point EMA — replaces float ADC_Read_avg
// alpha_fp/256 is the filter weight for the new sample
unsigned int ADC_Read_avg_fp(unsigned char channel, unsigned int *accumulator, unsigned char alpha_fp) {
    unsigned int new_sample = (unsigned int)ADC_Read(channel);
    *accumulator = (unsigned int)(((unsigned long)alpha_fp * new_sample
                   + (unsigned long)(256 - alpha_fp) * (*accumulator)) >> 8);
    return *accumulator;
}

// ---- EEPROM ----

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
    EEADR  = Addr;
    EEDAT  = Value;
    EECON1 = 0;
    EEPGD  = 0;
    EECON1 |= 0x10;   // FIX-2: was "EECON1 | = 0x10" (space made it a no-op)
    asm("clrwdt");
    WREN = 1;
    GIE  = 0;
    GIE  = 0;
    GIE  = 0;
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
    GIE  = 1;
    if (WRERR) return 0;
    else       return 1;
}

unsigned long int eeprom_distance_read() {
    unsigned int distanceTravelled1;
    unsigned int distanceTravelled2;
    unsigned int distanceTravelled3;
    unsigned long int totalDistance;
    distanceTravelled1 = (int)Memory_Read(eepromAddress);
    distanceTravelled2 = (int)Memory_Read(eepromAddress + 1);
    distanceTravelled3 = (int)Memory_Read(eepromAddress + 2);
    if ((distanceTravelled1 == 255) & (distanceTravelled2 == 255) & (distanceTravelled3 == 255)) {
        Memory_Write(eepromAddress,     0);
        Memory_Write(eepromAddress + 1, 0);
        Memory_Write(eepromAddress + 2, 0);
        return 0;
    }
    totalDistance = distanceTravelled3 * 10000
                  + distanceTravelled2 * 100
                  + distanceTravelled1 * 1;
    return totalDistance;
}

int eeprom_distance_write(unsigned long int distance_write_value, unsigned long int distance_initial_value) {
    // FIX-5 (param type): was long long int — 64-bit waste on PIC
    // AUDIT-FIX: dropped `volatile` on locals — they are not shared with the ISR;
    // volatile only forces memory traffic and inhibits common-subexpression elimination.
    int distanceTravelled[3] = {0};
    int initialDistance[3]   = {0};
    int timeout = 0;
    int mainFlag = 1;
    int flag[3] = {1, 1, 1};  // FIX-4: was {0} — unchanged bytes left flags at 0 (false failure)

    for (int i = 0; i < 3; i++) {
        distanceTravelled[i]   = distance_write_value   % 100;
        distance_write_value  /= 100;
        initialDistance[i]     = distance_initial_value % 100;
        distance_initial_value /= 100;
    }

    for (int i = 0; i < 3; i++) {
        if (distanceTravelled[i] != initialDistance[i]) {
            timeout  = 0;
            flag[i]  = 0;   // mark as pending
            while (flag[i] != 1 && timeout <= 10) {
                flag[i] = Memory_Write(eepromAddress + i, distanceTravelled[i]);
                timeout++;
            }
        }
        // if byte unchanged, flag[i] stays 1 (success)
    }

    if (flag[0] == 1 && flag[1] == 1 && flag[2] == 1) {
        mainFlag = 1;
    } else {
        mainFlag = 0;
    }
    return mainFlag;
}

// ---- Speed and distance ----

void currentSpeedDistanceCalculations() {
    // FIX-7+FIX-8+FIX-SPEED: Fixed-point EMA replaces float ADC_Read_avg + voltageStepFunction
    // The original speedMultiplier (239) and maxSpeedMultiplier (0.148) constants were calibrated
    // for a voltage range that exceeds 10-bit ADC (max raw=1023 → scaledVoltage≈149, not 300).
    // Formula now maps the actual 10-bit ADC range directly to 0..maxSpeed km/h.
    // adc_multiplier_speed * speedMultiplier = 0.0006103 * 239 = 0.14586
    // Integer: raw * 14586 / 100000  (max result at raw=1023: ~149)
    unsigned int speedVoltageEMA = ADC_Read_avg_fp(15, &emaSpeedRaw, EMA_SPEED_ALPHA_FP);
    unsigned int scaledVoltage = (unsigned long)speedVoltageEMA * 14586UL / 100000UL;

    if (scaledVoltage >= 149) {
        currentSpeed = maxSpeed;
    } else if (scaledVoltage > 14) {
        // Map deadband..149 → 0..maxSpeed (linear)
        // At scaledVoltage=149: (149-14)*30/135 = 30 km/h ✓
        currentSpeed = (unsigned int)((unsigned long)(scaledVoltage - 14) * maxSpeed / 135UL);
    } else {
        currentSpeed = 0;
    }

    // FIX-8: Integer distance accumulation (no float)
    // Original: distance_meters += 0.173 * (currentSpeed + initialSpeed) * 13.9
    // 0.173 * 13.9 = 2.4047 → use DIST_K_NUM/DEN = 24/10
    // Apply customer calibration ratio DISTANCE_CAL_NUM/DISTANCE_CAL_DEN
    distance_mm += (unsigned long)(currentSpeed + initialSpeed)
                   * DIST_K_NUM * DISTANCE_CAL_NUM
                   / (DIST_K_DEN * DISTANCE_CAL_DEN);

    initialSpeed = currentSpeed;
}

// AUDIT-FIX: speedDisplay() body removed — currentSpeedDisplay was never read by any
// other function. The display bits read currentSpeed directly. Keep the function as a
// no-op so the ISR scheduler entry (case 15) remains a valid call site for future
// re-introduction without disturbing timing slots.
void speedDisplay() {
}

// ---- Battery ----

void batteryMapping(int voltageType, int isMovingBin) {
    int offset = 2;
    int baseThreshold[4];

    if (RB2 == 0) {  // RB2=0 → lithium, RB2=1 → lead acid
        if (voltageType == 60) {
            baseThreshold[0] = 632; baseThreshold[1] = 625;
            baseThreshold[2] = 615; baseThreshold[3] = 600;
        } else {
            baseThreshold[0] = 512; baseThreshold[1] = 505;
            baseThreshold[2] = 495; baseThreshold[3] = 480;
        }
    } else {
        if (voltageType == 60) {
            baseThreshold[0] = 585; baseThreshold[1] = 565;
            baseThreshold[2] = 545; baseThreshold[3] = 525;
        } else {
            baseThreshold[0] = 463; baseThreshold[1] = 450;
            baseThreshold[2] = 435; baseThreshold[3] = 420;
        }
    }

    for (int i = 0; i < 4; i++) baseThreshold[i] = baseThreshold[i] - offset;

    // Base quantisation
    if      (currentBatteryThreshold >= baseThreshold[0]) currentBatteryLevel = 4;
    else if (currentBatteryThreshold >= baseThreshold[1]) currentBatteryLevel = 3;
    else if (currentBatteryThreshold >= baseThreshold[2]) currentBatteryLevel = 2;
    else if (currentBatteryThreshold >= baseThreshold[3]) currentBatteryLevel = 1;
    else                                                   currentBatteryLevel = 0;

    // Hysteresis: only promote level if clearly above threshold
    for (int i = 0; i < 4; i++) {
        if (currentBatteryThreshold >= baseThreshold[i] + HYSTERESIS_BUFFER) {
            currentBatteryLevel = 4 - i;
            break;
        }
    }
}

void updateBatteryLevels() {
    if ((initialBatteryLevel - currentBatteryLevel) > 1) {
        batteryLevel = --initialBatteryLevel;
        currentBatteryLevel = batteryLevel;
    } else if ((currentBatteryLevel - initialBatteryLevel) > 1) {
        batteryLevel = ++initialBatteryLevel;
        currentBatteryLevel = batteryLevel;
    } else {
        initialBatteryLevel = currentBatteryLevel;
        batteryLevel        = currentBatteryLevel;
    }
}

void batteryDisplay() {
    // FIX-7: Fixed-point EMA replaces float computation
    // adc_multiplier = 0.0005855 → raw * batteryMultiplier * 5855 / 10000000
    unsigned int rawBatt = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_BATTERY_ALPHA_FP);
    currentBatteryInstant = (unsigned long)rawBatt * (unsigned int)batteryMultiplier * 5855UL / 10000000UL;
    // emaBattery follows the same EMA-smoothed raw reading
    emaBattery = currentBatteryInstant;

    if (warmUpCounter < WARM_UP_PERIOD) {
        warmUpCounter++;
    } else if (warmUpCounter == WARM_UP_PERIOD) {
        warmUpCounter++;
        currentBattery = currentBatteryThreshold = emaBattery;
        // FIX-13: use batteryVoltageType (read once at boot, not RB6 every call)
        batteryMapping(batteryVoltageType, 0);
        initialBatteryLevel = currentBatteryLevel;
        batteryLevel        = currentBatteryLevel;
        currentBattery      = emaBattery;
    } else {
        if (batterySampling == batterySamplingDelayStill) {
            currentBatteryThreshold = emaBattery;
            batterySampling = 0;
            batteryMapping(batteryVoltageType, 0);
            updateBatteryLevels();
            currentBattery = emaBattery;
        } else {
            batterySampling++;
            currentBattery = emaBattery;
        }
    }
}

// ---- Display alternator helpers ----

void handleStandstillLogic() {
    if (isSecond == 200) {
        // FIX-6: defer EEPROM write — was called directly in ISR path
        pendingStandstillValue = 2;
        pendingStandstillWrite = 1;
    }
    if (isSecond > 0) isSecond--;
    if (isSecond < 225) {
        displayVoltage         = 1;
        distanceBatteryDisplay = currentBatteryInstant;
    }
}

void handleFirstAndSecondFlags() {
    // AUDIT-FIX: bounded increment. Previous unconditional `+= 1` would wrap a
    // `char` counter (signed: 127→-128 → odometer re-shown; unsigned: 255→0)
    // after long uptime, falsely re-entering the boot odometer phase.
    if (distance_shown < 19) {
        numberLength           = 1;
        distanceBatteryDisplay = eeprom_distance;
        distance_shown        += 1;
    } else {
        // saturate so the counter never wraps; once past the boot phase, stay there
        if (distance_shown != 19) distance_shown = 19;
        numberLength           = 0;
        // AUDIT-FIX: force unsigned-long arithmetic. With 16-bit `int` on PIC,
        // (currentBattery/10)*1000 overflows once currentBattery ≥ 660 (66 * 1000 > 65535).
        // Production batteries can read up to ~70V → unsigned-long math is required.
        distanceBatteryDisplay = (unsigned long)(currentBattery / 10) * 1000UL
                               + (unsigned long)trip_distance;
    }
}

void distanceVoltageAlternatorFunction() {
    numberLength = 1;
    if (isSecond > 190) {
        handleStandstillLogic();
    } else {
        handleFirstAndSecondFlags();
    }
}

// FIX-5: renamed distanceWriteCalculations → distanceRolloverCheck; removed double-add
// AUDIT-FIX: previous code overwrote `distance_kilometers` with the per-tick quotient
// then added the (possibly-stale) `eeprom_distance`. If two rollovers occurred between
// main-loop services, the first km was lost. Accumulate to `distance_kilometers`
// directly so the running total is preserved regardless of EEPROM service latency.
void distanceRolloverCheck() {
    if (distance_mm >= 100000) {
        unsigned long int km_increment = distance_mm / 100000;
        distance_mm                   %= 100000;
        trip_distance                  = (trip_distance + km_increment) % 100;
        distance_kilometers           += km_increment;
        // FIX-6: defer EEPROM write out of ISR
        pendingDistanceWrite = 1;
        // FIX-5: removed redundant distance_mm += ... that caused double-add
    }
}

// ---- ISR ----

void interrupt Timer1_Isr() {
    if (TMR1IF) {
        TMR1L += 0xFF;
        TMR1H += 0x5;
        timer1Count++;
        timer1IndicatorCountLeft++;
        timer1IndicatorCountRight++;
        TMR1IF = 0;
        bitsTimer++;

        // Software indicator blink: 150 × 32ms = 4.8s half-period
        if (timer1IndicatorCountLeft == 150) {
            timer1IndicatorCountLeft = 0;
            leftIndicatorFlag = (RB4) ? !leftIndicatorFlag : 0;
        }
        if (timer1IndicatorCountRight == 150) {
            timer1IndicatorCountRight = 0;
            rightIndicatorFlag = (RB5) ? !rightIndicatorFlag : 0;
        }

        // Display multiplexer: 3 VCC groups at 32ms each → ~10 Hz frame
        switch (bitsTimer) {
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

        // Task scheduler (period = 40 × 32ms = 1280ms)
        switch (timer1Count) {
            case 5:  currentSpeedDistanceCalculations();  break;  // 160ms
            case 15: speedDisplay();                      break;  // 480ms
            case 20: batteryDisplay();                    break;  // 640ms
            case 30: distanceVoltageAlternatorFunction(); break;  // 960ms
            case 40: timer1Count = 0; distanceRolloverCheck(); break;  // 1280ms
            default: break;
        }
    }
}

// ---- Battery multiplier calibration ----

void batteryMultiplierCalculation() {
    batteryMultiplier = Memory_Read(eepromAddress + batteryMultiplierAddress);
    if (batteryMultiplier == 255) {
        for (int i = 0; i <= 1000; i++) asm("nop");
        // Eliminate float: batteryZero = raw * 0.0005855 = raw * 5855 / 10000000
        // batteryMultiplier = 502 / batteryZero = 502 * 10000000 / (raw * 5855)
        // 502 * 10000000 = 5,020,000,000 — overflows 32-bit; use 64-bit intermediate (boot-only, acceptable)
        unsigned int rawBatt = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_BATTERY_ALPHA_FP);
        batteryMultiplier = (int)((unsigned long long)502ULL * 10000000ULL / ((unsigned long long)rawBatt * 5855ULL));
        // FIX-16: clamp before storing to prevent unsigned char overflow
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;
        Memory_Write(eepromAddress + batteryMultiplierAddress, (unsigned char)(batteryMultiplier - 300));
    } else {
        batteryMultiplier += 300;
    }
}

// ---- Entry point ----

void main() {
    asm("nop");
    asm("clrwdt");
    OSCCON     = 0x71;  // 16MHz internal oscillator
    OPTION_REG = 0x07;

    batteryMultiplierCalculation();
    timer1_Initialize();

    TRISA = 0b0;
    TRISB = 0b11111110;
    WPUA  = 0b00000000;
    WPDB  = 0b00111100;
    WPUB  = 0b1000100;

    PORTA = 0b0;

    // FIX-13: Derive battery voltage type once at boot (RB6=0→60V, RB6=1→48V)
    batteryVoltageType = (RB6 == 0) ? 60 : 48;

    writeBytes(0xFFFFFFFF);
    RA4 = 0; RA5 = 0; RA6 = 0; RB0 = 0;
    latchBytes();

    eeprom_distance     = eeprom_distance_read();
    isSecond            = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);
    distance_kilometers = eeprom_distance;
    trip_distance       = 0;

    currentBattery = (unsigned long)ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_BATTERY_ALPHA_FP)
                     * (unsigned int)batteryMultiplier * 5855UL / 10000000UL;
    currentBatteryThreshold = currentBattery;

    // FIX-6: Main loop handles deferred EEPROM writes (never write inside ISR)
    while (1) {
        if (pendingDistanceWrite) {
            // AUDIT-FIX: snapshot the multi-byte odometer under a brief GIE-off so the
            // ISR cannot tear the value mid-read (32-bit, multiple 8-bit accesses on PIC).
            unsigned long int snapshot_km;
            unsigned long int snapshot_eeprom;
            GIE = 0;
            pendingDistanceWrite = 0;
            snapshot_km     = distance_kilometers;
            snapshot_eeprom = eeprom_distance;
            GIE = 1;
            eeprom_distance_write(snapshot_km, snapshot_eeprom);
            // AUDIT-FIX: write back under GIE-off to keep eeprom_distance consistent
            // with what was just persisted. Without the guard, a rollover ISR firing
            // between Memory_Write completion and this assignment can be lost.
            GIE = 0;
            eeprom_distance = snapshot_km;
            GIE = 1;
        }
        if (pendingStandstillWrite) {
            unsigned char standstill_snapshot;
            GIE = 0;
            pendingStandstillWrite = 0;
            standstill_snapshot    = pendingStandstillValue;
            GIE = 1;
            Memory_Write(eepromAddress + memoryAddressInitial, standstill_snapshot);
        }
    }
}
