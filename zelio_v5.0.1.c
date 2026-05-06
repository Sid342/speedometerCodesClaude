#include <cms.h>      // CMS79F133 microcontroller definitions
#define Data_EEP      // Enable EEPROM data storage

//--- Global Configuration Macros ---
#define tmrh 0xEB     // Timer1 high byte reload value
#define tmrl 0x10     // Timer1 low byte reload value (~333µs delay)
#define startByte 0x25
#define LATCH_SEQ()  { asm("clrwdt"); latchBytes();asm("clrwdt");  }

#define WARM_UP_PERIOD 0
#define batterySamplingDown 20 // 1200 // taking an average for these many times before changing the battery level
#define batterySamplingUp  1 //25 // taking an average for these many times before changing the battery level
#define eepromAddress 1
#define batteryMultiplierAddress 5
#define HYSTERESIS_BUFFER 1  // Hysteresis for battery level adjustment

// --- Conversion Factors ---
// #define distanceMultiplier  27 // For converting speed to distance
#define distanceMultiplier  46 // For converting speed to distance
#define adc_multiplier 0.0005855   // ADC conversion factor (2.5V ref, 12-bit left justified → 8-bit value)
#define EMA_ALPHA 0.5              // Weight for exponential moving average (EMA)


unsigned char frameBuffer[12]; // Buffer for received data frame; written and read only from main-loop edge decoder
volatile unsigned char frameCopy[12];  // Snapshot of frameBuffer taken with GIE disabled; read by Timer1 ISR (bitsCalculation1) and processFaultData
volatile unsigned char lastRB5 = 0;     // Last sampled RB5 level — written and read inside RBIF
unsigned int lastTick = 0;              // Decoder phase reference (main loop only)


volatile unsigned int tickCount = 0;    // Increments every Timer1 tick; sampled and reset in RBIF
volatile unsigned char bitPos = 0, bitIndex  = 0;  // Decoder phase counters

unsigned int tempBytes = 0;
unsigned char byte_position = 0,charLength = 0; // Position in the frame buffer for the next byte

unsigned char syncDetected = 0, skipEdge = 0; // Flag to indicate if sync has been detected

volatile unsigned char flag_currentSpeedDistance = 0,flag_processFaultData = 0,flag_distanceWrite = 0,flag_batteryDisplay = 0, flag_distanceVoltageAlt = 0;

volatile unsigned char displayVoltage = 0;  // 0 = high voltage, 1 = low voltage reference
volatile unsigned char currentSpeed = 0;  // Processed speed for display
volatile unsigned char numberLength = 1;  // Determines which digit extraction to use
volatile unsigned char batteryLevel = 0;  // Battery level indicator (0 = low, etc.)
volatile unsigned int batteryLowCount = 0; // Battery low count for display
volatile unsigned char batteryLowFlag = 0; // Battery low count for display
unsigned char batteryLevelLimit = 0;

int currentSpeedDisplay = 0;


// Timer/Indicator counters (used in Timer1 ISR)
volatile unsigned char bitsTimer = 0;         // For scheduling display update (cycles 1..6)
volatile int timer1Count = 0;                 // General counter for deferred functions

volatile unsigned int currentBatteryInstant = 0,emaBattery = 0;       // Processed battery voltage (scaled)
static unsigned int warmUpCounter = 0;            // Warm-up counter (ignore first few ADC reads)
static int upTimer = 0, downTimer = 0, upResetCounter = 0, downResetCounter = 0;

volatile unsigned char isParking = 0,reverse = 0,motor = 0, throttle = 0,cruise = 0,controller = 0,gear = 0,brake = 0;

unsigned char resetDistance = 0,resetDistanceCount = 0;


// Distance/trip variables
unsigned long int eeprom_distance = 0, distance_kilometers = 0, distance_meters = 0, trip_distance = 0;   // Distance stored in EEPROM

// Other variables
int batteryMultiplier = 385;   // Constant for battery ADC scaling
char isSecond = 0;             // Standstill/second counter flag

// Digit registers — read from inside the Timer1 ISR via bitsCalculationN, written by main-loop tasks
volatile unsigned char speed1stDigit = 0,speed2ndDigit = 0,distance1stDigit = 0,distance2ndDigit = 0,distance3rdDigit = 0,distance4thDigit = 0, distance5thDigit = 0;


static inline void latchBytes(void) {  // Latch data into LED driver
    RA3 = 1; asm("nop"); asm("nop"); RA3 = 0;
}

void writeBytes(unsigned int bitFinal) {  // Shift out 16 bits to LED driver
    unsigned char counter;
    for (counter = 0; counter < 16; counter++) {
        RA1 = bitFinal & 0x01;
        RA2 = 1;
        asm("nop");
        RA2 = 0;
        asm("nop");
        bitFinal >>= 1;
    }
}

static const unsigned char numberTable[10] = {
    0b1111110, // 0
    0b0110000, // 1
    0b1101101, // 2
    0b1111001, // 3
    0b0110011, // 4
    0b1011011, // 5
    0b1011111, // 6
    0b1110000, // 7
    0b1111111, // 8
    0b1111011  // 9
};

void bitsCalculation1(){
    /*
        VCC1 is on
        km/hr , headlight, blank, right indicator, reverse, fault 1 - F19, km, voltage, units distance digit, fault - H20, 
        speed 10's digit, blank, distance 4th digit, fault - H18
    */

    unsigned long int finalBit = 0;
    finalBit = 1;
    // finalBit = finalBit<<1;

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // km/hr light 

    finalBit = finalBit<<1;
    // finalBit = finalBit | RB2; // headlight

    finalBit = finalBit<<1; // blank

    finalBit = (finalBit << 1) | (RB6 ? 1: 0);

    finalBit = finalBit<<1;
    if(cruise && reverse){
        if(frameCopy[3] == frameCopy[5]){
            reverse = 1; // reverse
        }
        else{
            reverse = 0; // not reverse
        }
    }
    finalBit = finalBit | reverse; // reverse
    // finalBit = finalBit | RB3; // reverse

    finalBit = finalBit<<1; // fault 1 blank right now 

    //km
    finalBit = finalBit<<1;
    if (displayVoltage==0)
    {
        if(numberLength==2){
            finalBit = finalBit | 0; // km
        }
        else{
            finalBit = finalBit | 1;
        }
        
    }

    //voltage
    finalBit = finalBit<<1;
    if (displayVoltage==1)
    {
        finalBit = finalBit | 1;
    }

    // units distance digitmrlt - 0000x
    finalBit = finalBit<<7;
    if(numberLength==1 || numberLength == 0){
        finalBit = finalBit | numberTable[distance1stDigit];
    }
    else{
        finalBit = finalBit | 0b0111110;
    }
    // finalBit = finalBit | numberTable[distance1stDigit];

    finalBit = finalBit<<1; // fault 1 blank right now 
    finalBit = finalBit | isParking; // parking detection

    writeBytes (finalBit);

}

void bitsCalculation4(){
    /*
        VCC1 is on
        km/hr , headlight, blank, right indicator, reverse, fault 1 - F19, km, voltage, units distance digit, fault - H20, 
        speed 10's digit, blank, distance 4th digit, fault - H18
    */

    unsigned long int finalBit = 0;
    finalBit = 1;
    // finalBit = finalBit<<1;

    // speed 2nd digit - x0
    finalBit = finalBit<<7;
    if(isParking){
        finalBit = finalBit | 0;
    }
    else{
        finalBit = finalBit | numberTable[speed2ndDigit];
    }

    finalBit = finalBit<<1; // blank

    // distance 4th digit - 0x000
    finalBit = finalBit<<7;
    if(numberLength==2){
        finalBit = finalBit | 0;
    }
    else{
        finalBit = finalBit | numberTable[distance4thDigit];
    }
    

    finalBit = finalBit<<1; // fault 1 blank right now 
    finalBit = finalBit|controller;

    writeBytes (finalBit);

}

void bitsCalculation2(){
    /*
        VCC2 is on
        speed units digit, blank, distance 2nd digit, fault - H12, speed 2nd digit, company logo, distance 5th digit, fault - H10
    */
    
    unsigned long int finalBit = 0;
    finalBit = 1;
    // finalBit = finalBit<<1;

    // speed 1st digit - 0x
    finalBit = finalBit<<7;
    if(isParking){
        finalBit = finalBit | 0b1100111;
    }
    else{
        finalBit = finalBit | numberTable[speed1stDigit];
    }

    finalBit = finalBit<<1; // blank bit

    // distance 2nd digit - 000x0
    finalBit = finalBit<<7;
    finalBit = finalBit | numberTable[distance2ndDigit];

    finalBit = finalBit<<1; // fault bit blank
    finalBit = finalBit|cruise;

    writeBytes(finalBit);


}

void bitsCalculation5(){
    /*
        VCC2 is on
        speed units digit, blank, distance 2nd digit, fault - H12, speed 2nd digit, company logo, distance 5th digit, fault - H10
    */
    
    unsigned long int finalBit = 0;
    finalBit = 1;
    // finalBit = finalBit<<1;

    // speed 2nd digit - x0
    finalBit = finalBit<<7;
    if(isParking){
        finalBit = finalBit | 0;
    }
    else{
        finalBit = finalBit | numberTable[speed2ndDigit];
    }

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // company logo 

    // distance 5th digit - x0000
    finalBit = finalBit<<7;
    if(numberLength==2){
        finalBit = finalBit | 0;
    }
    else{
        finalBit = finalBit | numberTable[distance5thDigit];
    }
    
    finalBit = finalBit<<1; // fault bit blank
    finalBit = finalBit|throttle;

    writeBytes(finalBit);


}

void bitsCalculation3(){
    /*
        VCC3 is on
        speed 1st digit, blank, distance 3rd digit, fault - H4, ready, company logo, ready, company logo,fault - E1, F1, G1, H1, 
        left indicator, blank, low battery, 4th battery level, 3rd battery level, 2nd battery level, 1st battery level, fault - H2
    */
    
    unsigned long int finalBit = 0;
    finalBit = 1;
    // finalBit = finalBit<<1;

    // speed 1st digit - 0x
    finalBit = finalBit<<7;
    if(isParking){
        finalBit = finalBit | 0b1100111;
    }
    else{
        finalBit = finalBit | numberTable[speed1stDigit];
    }

    finalBit = finalBit<<1; // blank bit
        
    // distance 3rd digit - 00x00
    finalBit = finalBit<<7;
    if (numberLength ==1 || numberLength ==2)
    {
        finalBit = finalBit | numberTable[distance3rdDigit];
    }
    else {
        finalBit = finalBit | 0;
    }

    finalBit = finalBit<<1; // fault bit blank
    finalBit = finalBit|brake;
    writeBytes(finalBit);

}

void bitsCalculation6(){
    /*
        VCC3 is on
        speed 1st digit, blank, distance 3rd digit, fault - H4, ready, company logo, ready, company logo,fault - E1, F1, G1, H1, 
        left indicator, blank, low battery, 4th battery level, 3rd battery level, 2nd battery level, 1st battery level, fault - H2
    */
    
    unsigned long int finalBit = 0;
    finalBit = 1;
    // finalBit = finalBit<<1;

    finalBit = finalBit<<1;
    if(isParking){
        finalBit = finalBit | 0; // ready
    }
    else{
        finalBit = finalBit | 1; // ready
    }

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // company logo

    finalBit = finalBit<<1;
    if(isParking){
        finalBit = finalBit | 0; // ready
    }
    else{
        finalBit = finalBit | 1; // ready
    }

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // company logo

    finalBit = finalBit<<1; // fault bit blank
    if(gear == 1){
        finalBit = finalBit|1;
    }

    finalBit = finalBit<<1; // fault bit blank
    if(gear == 2){
        finalBit = finalBit|1;
    }

    finalBit = finalBit<<1; // fault bit blank
    if(gear == 3){
        finalBit = finalBit|1;
    }

    finalBit = finalBit<<1; // fault bit blank

    finalBit = (finalBit << 1) | (RB4 ? 1 : 0); // left indicator flag

    finalBit = finalBit<<1; // blank

    // battery low indicator 
    finalBit = finalBit<<1;
     if (batteryLevel ==0)
    {
        if(batteryLowFlag == 1){
            finalBit = finalBit | 0;
        }
        else{
            finalBit = finalBit | 1;
        }
    }

    unsigned char temp = 0;
    //battery levels -- 4 bits
    if(batteryLevel == 4){
        temp = 0b1111;
    }
    else if(batteryLevel == 3){
        temp = 0b111;
    }
    else if(batteryLevel == 2){
        temp = 0b11;
    }
    else if(batteryLevel == 1){
        temp = 0b1;
    }
    else{
        if(batteryLowFlag == 1){
            temp = 0b0000;
        }
        else{
            temp = 0b1;
        }
    }
    finalBit = finalBit<<4;
    finalBit = finalBit | temp;
    temp = 0;

    finalBit = finalBit<<1; // fault bit blank
    finalBit = finalBit|motor;
    writeBytes(finalBit);

}

// XOR check helper: caller supplies the seed (byte 0) AND the buffer to fold over,
// because the parser validates against frameBuffer[] (live, mid-decode buffer is fine —
// the call happens immediately after the byte-12 commit) and processFaultData
// re-validates the snapshot frameCopy[] (so the check covers the bytes actually being decoded).
// Previously this function always read frameBuffer[], even when called with frameCopy[0]
// as the seed — the second pass was a "is the snapshot consistent with the *current* live
// buffer" check, not a snapshot-integrity check.
unsigned char calculate_xor_buf(unsigned char xor_result, const volatile unsigned char *buf){
    xor_result ^= buf[1] ^ buf[2] ^ buf[3] ^ buf[4] ^
                  buf[5] ^ buf[6] ^ buf[7] ^ buf[8] ^ buf[9] ^ buf[10];
    return xor_result;
}

static inline void updateResetSequence(char reverse, char brake, char other) {
    // 1) detect an R or B that’s out of turn and treat it as “other”
    char expectR  = (resetDistanceCount ==  0 || resetDistanceCount ==  1
                  || resetDistanceCount == 10 || resetDistanceCount == 11);
    char expectB  = (resetDistanceCount ==  2 || resetDistanceCount ==  3
                  || resetDistanceCount ==  4 || resetDistanceCount ==  5
                  || resetDistanceCount ==  6 || resetDistanceCount ==  7
                  || resetDistanceCount ==  8 || resetDistanceCount ==  9
                  || resetDistanceCount == 12 || resetDistanceCount == 13
                  || resetDistanceCount == 14 || resetDistanceCount == 15);

    if ((reverse && !expectR) || (brake && !expectB))
        other = 1;

    // 2) if any “other” event, reset sequence
    if (other) {
        resetDistanceCount = 0;
        return;
    }

    // 3) now do the step‐by‐step progression
         if (resetDistanceCount ==  0 && reverse)  resetDistanceCount =  1;
    else if (resetDistanceCount ==  1 && !reverse) resetDistanceCount =  2;
    else if (resetDistanceCount ==  2 && brake)    resetDistanceCount =  3;
    else if (resetDistanceCount ==  3 && !brake)   resetDistanceCount =  4;
    else if (resetDistanceCount ==  4 && brake)    resetDistanceCount =  5;
    else if (resetDistanceCount ==  5 && !brake)   resetDistanceCount =  6;
    else if (resetDistanceCount ==  6 && brake)    resetDistanceCount =  7;
    else if (resetDistanceCount ==  7 && !brake)   resetDistanceCount =  8;
    else if (resetDistanceCount ==  8 && brake)    resetDistanceCount =  9;
    else if (resetDistanceCount ==  9 && !brake)   resetDistanceCount = 10;
    else if (resetDistanceCount == 10 && reverse)  resetDistanceCount = 11;
    else if (resetDistanceCount == 11 && !reverse) resetDistanceCount = 12;
    else if (resetDistanceCount == 12 && brake)    resetDistanceCount = 13;
    else if (resetDistanceCount == 13 && !brake)   resetDistanceCount = 14;
    else if (resetDistanceCount == 14 && brake)    resetDistanceCount = 15;
    else if (resetDistanceCount == 15 && !brake) {
        resetDistanceCount = 0;
        resetDistance = 1;
    }
}

void processFaultData(void) {

    if (calculate_xor_buf(frameCopy[0], frameCopy) != frameCopy[11]) {
        return;  // Abort — corrupted frame (snapshot integrity check)
    }
    if (frameCopy[11]==0xFF || frameCopy[11]==0x00) {
        return;  // Abort — corrupted frame
    }
    if (frameCopy[6]!=0) {
        return;  // Abort — corrupted frame
    }
    // —— 1) Reconstruct & debounce speed ————————————————————————————
    unsigned char b7 = frameCopy[7];
    unsigned char b8 = frameCopy[8];
    unsigned char b9 = frameCopy[9];

    // 5) Gear G: low two bits of (D54‐D53)
    gear      = ((frameCopy[4] - frameCopy[3]) & 0x03);

    int diff = (int)b8 - (int)b7;            // raw delta
    int diff2 = (int)b7 - (int)b9;          // raw delta
    if (diff < 0) diff += 256;               // wrap underflow
    if (diff2 < 0) diff2 += 256;             // wrap underflow — ensure non-negative before <<8
    // Use unsigned long for the shift to avoid signed-overflow / UB on a 16-bit int target.
    unsigned long speed = ((unsigned long)diff2 << 8) + (unsigned long)diff;

    speed = speed /14;
    if(speed!=0) speed+=1;
    if(speed>50){
        speed = 50; // cap speed at 50
    }
    if(gear==1){
        if(speed>25){
            speed = 25; // cap speed at 25 in gear 1
        }
    }
    if(gear==2){
        if(speed>35){
            speed = 35; // cap speed at 35 in gear 2
        }
    }
    if(gear==3){
        if(speed>50){
            speed = 50; // cap speed at 50 in gear 3
        }
    }

    currentSpeed = (unsigned char)speed;

    if(RB3==1){
        if(currentSpeed>25){
            currentSpeed = 25; // cap speed at 25 if RB3 is high (chassis-side override)
        }
    }

    // Parking: clamp speed to 0 so distance does not accumulate while parked.
    if (frameCopy[2] & 0b10) {
        currentSpeed = 0;
    }


    currentSpeedDisplay = currentSpeed;

    
    speed1stDigit = currentSpeedDisplay % 10;
    speed2ndDigit = (currentSpeedDisplay / 10)%10;

    unsigned char st = frameCopy[5] - frameCopy[3];

    //   Motor  M: bit7=1 & bit5=0
    motor     = ((st & 0x80) && !(st & 0x20)) ? 1 : 0;
    

    //   Throttle T: bit7=1 & bit5=1 & bit4=0
    throttle  = ((st & 0x80) && (st & 0x20) && !(st & 0x10)) ? 1 : 0;

    if(throttle){
        motor     = ((st & 0x80) && (st & 0x20) && !(st & 0x40)) ? 1 : 0;
    }

    // 4) Reverse R: use D43 difference’s bit2
    //    (frameCopy[3]‐frameCopy[5])&0x04 matches your previous logic
    reverse   = (((int)st) & 0x04) ? 1 : 0;

    // 5) Brake B: use D43 difference’s bit3
    //    (frameCopy[3]‐frameCopy[5])&0x02 matches your previous logic
    brake     = (((int)st) & 0x02) ? 1 : 0;

    //   Cruise  C: bit7=0 & bit5=1
    controller    = ((((int)frameCopy[4] - (int)frameCopy[3])& 0xF0) == 0xF0) ? 1 : 0;

    cruise    = ((int)frameCopy[4] - (int)frameCopy[3])&0b10000 ? 1 : 0;

    if(controller) cruise = 0;
    
    static unsigned char lastSpeed=0, lastGear=0;
    char other = (currentSpeed != lastSpeed)
                || (gear         != lastGear)
                ||  motor
                ||  throttle
                ||  cruise;
    lastSpeed = currentSpeed;
    lastGear  = gear;

    if(frameCopy[2]& 0b10){
        isParking = 1;
    }
    else{
        isParking = 0;
    }

    // update our 16-step R/NR/BR/NBR sequence
    updateResetSequence(reverse, brake, other);      
}

long int ADC_Read(unsigned char channel) {
    long int data;
    ADCON1 = ((channel & 0x10) ? 0x40 : 0) | 0x04;  
    channel &= 0x0F;  
    ADCON0 = (1 << 7) | (channel << 2) | 0x01;  
    asm("nop"); asm("nop");  // Short delay for setup
    GODONE = 1;              // Start ADC conversion

    volatile unsigned char timeout = 100;  // Set an appropriate timeout count
    while(GODONE) {
        asm("nop"); asm("nop");
        if ((--timeout) == 0) return 0; // Return 0 on timeout failure
    }
    // Combine the 12-bit left-justified result: ADRESH holds the high 8 bits, ADRESL the low 4 bits.
    data = ((unsigned int)ADRESH << 4) | ((unsigned int)ADRESL >> 4);
    return data;
}

long int ADC_Read_avg (unsigned char channel)
{
    // α = 0.5 EMA, expressed as a 1-bit shift to avoid pulling the float library in
    long int adc_value = ADC_Read(channel);
    for (int i = 0; i < 2; i++) {
        adc_value = (ADC_Read(channel) + adc_value) >> 1;
    }
    return adc_value;
}

unsigned int Memory_Read(unsigned int Addr) {
    EEADR = Addr; EEPGD = 0;       // Set EEPROM address, select EEPROM (not program memory)
    RD = 1;                        // Initiate read operation
    asm("nop"); asm("nop");        // Allow time for the data to stabilize
    return EEDAT;                  // Return the read data
}

unsigned char Memory_Write(unsigned int Addr, unsigned char Value) {
    volatile unsigned char timeout = 10; // Timeout counter
    EEADR = Addr; EEDAT = Value; EECON1 = 0; EEPGD = 0;  // Set address, data, select EEPROM
    EECON1 |= 0x10;                // Set programming time (customizable)
    asm("clrwdt");                 // Clear watchdog timer
    WREN = 1;                      // Enable write cycles
    GIE = 0;                       // Disable interrupts
    while(GIE) {                  // Ensure interrupts are disabled
        GIE = 0;
        if (--timeout == 0) { GIE = 1; return 0; }
    }
    asm("clrwdt");                 // Clear watchdog timer again
    EECON2 = 0x55; EECON2 = 0xAA;    // Required unlock sequence
    WR = 1;                        // Start write cycle
    asm("nop"); asm("nop"); asm("clrwdt");
    WREN = 0;                      // Disable write
    GIE = 1;                       // Re-enable interrupts
    return (WRERR ? 0 : 1);        // Return success (1) or failure (0)
}

unsigned long int eeprom_distance_read(void) {
    unsigned int d1 = Memory_Read(eepromAddress);      // Rightmost 2-digit value
    unsigned int d2 = Memory_Read(eepromAddress + 1);    // Middle 2-digit value
    unsigned int d3 = Memory_Read(eepromAddress + 2);    // Leftmost 2-digit value
    if (d1 == 255 && d2 == 255 && d3 == 255) {           // If all parts are 255, assume no valid data
        Memory_Write(eepromAddress, 0);                 // Clear EEPROM entries
        Memory_Write(eepromAddress + 1, 0);
        Memory_Write(eepromAddress + 2, 0);
        return 0;
    }
    return d3 * 10000UL + d2 * 100 + d1;                // Combine into total distance
}

int eeprom_distance_write(unsigned long distance_write_value, unsigned long distance_initial_value) {
    int distanceTravelled[3] = {0}, initialDistance[3] = {0};
    int timeout, mainFlag = 1, flag[3] = {0};
    // Extract three 2-digit groups from both new and current distance values.
    for (int i = 0; i < 3; i++) {
        distanceTravelled[i] = distance_write_value % 100;
        distance_write_value /= 100;
        initialDistance[i] = distance_initial_value % 100;
        distance_initial_value /= 100;
    }
    // Write new values to EEPROM if they differ.
    for (int i = 0; i < 3; i++) {
        if (distanceTravelled[i] != initialDistance[i]) {
            timeout = 0;
            while ((flag[i] != 1) && (timeout <= 10)) {
                flag[i] = Memory_Write(eepromAddress + i, distanceTravelled[i]);
                timeout++;
            }
        }
    }
    // All writes must succeed.
    if (!(flag[0] && flag[1] && flag[2])) mainFlag = 0;
    return mainFlag;
}

// Battery threshold tables: row 0 = 60V (RB2 low), row 1 = 48V (RB2 high, low reading),
// row 2 = 72V (RB2 high, high reading). Columns are L4/L3/L2/L1 ADC counts.
static const unsigned int BATTERY_TABLE[3][4] = {
    {605, 585, 555, 525},   // 60V
    {485, 465, 445, 425},   // 48V
    {725, 696, 665, 636}    //  72V
};

void batteryDisplay()
{
    currentBatteryInstant = adc_multiplier * batteryMultiplier * ADC_Read_avg(9);

    const unsigned int *BATTERY_THRESHOLDS;
    if (RB2 == 0) {
        BATTERY_THRESHOLDS = BATTERY_TABLE[0];
    } else if (currentBatteryInstant < 550) {
        BATTERY_THRESHOLDS = BATTERY_TABLE[1];
    } else {
        BATTERY_THRESHOLDS = BATTERY_TABLE[2];
    }
    
        
        
    if (warmUpCounter < WARM_UP_PERIOD) {
        // Neglect the first WARM_UP_PERIOD readings during warm-up
        warmUpCounter++;
    } 
    else if (warmUpCounter == WARM_UP_PERIOD) {
        // Establish baseline after warm-up
        warmUpCounter++;
        emaBattery = currentBatteryInstant;

        batteryLevel = 0;  // Initialize to 0
        for (int i = 0; i < 4; i++) {
            if (emaBattery >= BATTERY_THRESHOLDS[i]) {
                batteryLevel = 4 - i;
                break;
            }
        }
    } 
    else {
        emaBattery = (currentBatteryInstant + emaBattery) >> 1;   // α = 0.5 fixed-point EMA
        int increaseThreshold = -1;  // The reading required to eventually increase one level
        int decreaseThreshold = -1;  // The reading required to hold (or eventually decrease) the current level

        if (batteryLevel < 4) {
            increaseThreshold = BATTERY_THRESHOLDS[3 - batteryLevel];
        }
        
        if (batteryLevel > 0) {
            decreaseThreshold = BATTERY_THRESHOLDS[4 - batteryLevel];
        }
        
        // --- Handling Increase Timer ---
        if (batteryLevel < 4) {
            if (emaBattery >= increaseThreshold + HYSTERESIS_BUFFER) {
                // Battery reading is in the desired range for increasing.
                upTimer++;           // Increment the timer for increase.
                upResetCounter = 0;  // Reset the reversal counter.
                // Also, since we're clearly above the increase threshold, reset the decrease timers.
                downTimer = 0;
                downResetCounter = 0;
            } else {
                // Reading is not high enough for an increase.
                if (upTimer > 0) {
                    upResetCounter++;
                    if (upResetCounter >= 20) {
                        // If the battery goes the opposite way for 2 consecutive seconds, reset the increase timer.
                        upTimer = 0;
                        upResetCounter = 0;
                    }
                }
            }
        } else {
            // At max level; ensure increase counters are reset.
            upTimer = 0;
            upResetCounter = 0;
        }
        
        // --- Handling Decrease Timer ---
        if (batteryLevel > 0) {
            if (emaBattery < decreaseThreshold) {
                // Battery reading is in the desired range for decreasing.
                downTimer++;         // Increment the timer for decrease.
                downResetCounter = 0; // Reset the reversal counter.
                // Since we're clearly below the decrease threshold, reset the increase timers.
                upTimer = 0;
                upResetCounter = 0;
            } else {
                // Reading is not low enough for a decrease.
                if (downTimer > 0) {
                    downResetCounter++;
                    if (downResetCounter >= batterySamplingUp) {
                        // If the battery goes the other way for 2 consecutive seconds, reset the decrease timer.
                        downTimer = 0;
                        downResetCounter = 0;
                    }
                }
            }
        } else {
            // At min level; ensure decrease counters are reset.
            downTimer = 0;
            downResetCounter = 0;
        }
        
        // --- Update Battery Level if Timer Goals Are Met ---
        if (upTimer >= batterySamplingUp) { // 10 consecutive seconds above threshold for an increase
            batteryLevel++;
            if (batteryLevel > 4)
                batteryLevel = 4;  // Clamp to maximum level

            // Reset all timers after a level change.
            upTimer = 0;
            upResetCounter = 0;
            downTimer = 0;
            downResetCounter = 0;
        }
        if (downTimer >= batterySamplingDown) { // 20 consecutive seconds below threshold for a decrease
            // Guard before decrement: batteryLevel is unsigned, so the prior `if (batteryLevel < 0)`
            // was dead code and would have already wrapped to 255 by the time it ran.
            if (batteryLevel > 0) batteryLevel--;

            // Reset all timers after a level change.
            upTimer = 0;
            upResetCounter = 0;
            downTimer = 0;
            downResetCounter = 0;
        }
    }
}

static inline void distanceVoltageAlternatorFunction(void) {
    if(isSecond==0){
        numberLength = 2;
        distance2ndDigit = (batteryLevelLimit) % 10; // Get the tens digit
        distance3rdDigit = (batteryLevelLimit / 10) % 10; // Get the hundreds digit
        isSecond++;

    }
    else if(isSecond ==1) {            // Standstill condition: if isSecond is high,
        numberLength = 1;  // Force single-digit display for this function
        asm("clrwdt");
        distance1stDigit = eeprom_distance % 10; // Get the units digit
        distance2ndDigit = (eeprom_distance / 10) % 10; // Get the tens digit
        distance3rdDigit = (eeprom_distance / 100) % 10; // Get the hundreds digit
        distance4thDigit = (eeprom_distance / 1000) % 10; // Get the thousands digit
        distance5thDigit = (eeprom_distance / 10000) % 10; // Get the ten-thousands digit
        isSecond++;
    }
    else{
        asm("clrwdt");
        numberLength = 0;

        displayVoltage = 0;
        distance1stDigit = trip_distance % 10; // Get the units digit
        distance2ndDigit = (trip_distance / 10) % 10; // Get the tens digit
        distance4thDigit = (emaBattery / 10) % 10; // Get the thousands digit
        distance5thDigit = (emaBattery / 100) % 10; // Get the ten-thousands digi


    }

}

void distanceWriteCalculations(void) {
    if (distance_meters > 100000) {                           // Check if we have accumulated > 1 km (scaled value)
        unsigned long int km = distance_meters / 100000;      // Compute full kilometers
        distance_meters %= 100000;                            // Keep only the remaining meters

        // Update trip distance (using modulo 100, as per original logic)
        trip_distance = (trip_distance + km) % 100;

        // Update stored kilometers by adding the new kilometers to the EEPROM-stored value
        distance_kilometers = eeprom_distance + km;
        eeprom_distance_write(distance_kilometers, eeprom_distance); // Write updated kilometers to EEPROM
    }
}
  
void batteryMultiplierCalculation(void) {
    batteryMultiplier = Memory_Read(eepromAddress + batteryMultiplierAddress);  // Read stored battery multiplier

    if (batteryMultiplier == 255) {                   // Uninitialized?
        for (int i = 0; i <= 1000; i++) asm("nop");   // Delay loop: allow ADC to stabilize
        
        // Measure average ADC value on channel 9 and convert to voltage
        float batteryZero = ADC_Read_avg(9) * adc_multiplier;  
        // Calculate new multiplier by dividing 502 by the measured voltage
        batteryMultiplier = (int)(501 / batteryZero);  

        // Write the adjusted multiplier (subtract 300) into EEPROM and reset distance values
        Memory_Write(eepromAddress + batteryMultiplierAddress, batteryMultiplier - 300);
        // Memory_Write(eepromAddress, 0);               // Reset EEPROM distance (rightmost two digits)
        // Memory_Write(eepromAddress + 1, 0);           // Reset EEPROM distance (middle two digits)
        // Memory_Write(eepromAddress + 2, 0);           // Reset EEPROM distance (leftmost two digits)
    }
    else {
        batteryMultiplier += 300;                     // Adjust the retrieved multiplier by adding 300
    }
}

void resetDistanceEEPROM(){
    distance_kilometers = 0;
    eeprom_distance = 0;
    trip_distance = 0;
    // eeprom_distance_write(0,11111);
    Memory_Write(eepromAddress + 0, 0); // Reset EEPROM distance (rightmost two digits)
    Memory_Write(eepromAddress + 1, 0); // Reset EEPROM distance (middle two digits)
    Memory_Write(eepromAddress + 2, 0); // Reset EEPROM distance (leftmost two digits)
    resetDistance = 0;
}

void timer1_Initialize() {
    TMR1L = tmrl; // Assign initial value
    TMR1H = tmrh;
    TMR1IF = 0; // Clear the interrupt flag bit
    TMR1IE = 1; // Enable Timer1 interrupt
    T1CON = 0x01; // Turn on Timer1, use the internal clock source Fosc, and the prescaler ratio is 1:1
    PEIE = 1;  // Enable peripheral interrupts
    GIE = 1;   // Enable global interrupts
    TMR1ON = 1; // Turn on Timer1
}

// just three variables instead of a big buffer
volatile unsigned int lastDelta;
volatile unsigned char  lastLevel;
volatile unsigned char  edgePending = 0;  // 0 = none, 1 = new edge


void interrupt isr (){
    if (TMR1IF) {
        // Reload Timer1 registers and clear the timer interrupt flag.
        TMR1L += tmrl;
        TMR1H += tmrh;
        TMR1IF = 0;


		asm("clrwdt"); // Clear watchdog timer at the start of each interrupt
        tickCount++;

        if (batteryLevel == 0) {
            // only count while battery is actually low
            if (++batteryLowCount >= 1200) {
                batteryLowCount = 0;              // reset counter
                batteryLowFlag  = !batteryLowFlag; // toggle blink state
            }
        } else {
            // battery back to OK: reset everything and LED off
            batteryLowCount = 0;
            batteryLowFlag  = 0;
        }
		
        if (++timer1Count >= 5000) timer1Count = 0;
        switch (timer1Count) {
            case   10: flag_batteryDisplay       = 1; break;
            case  800: flag_distanceWrite        = 1; break;
            case 2000: flag_distanceVoltageAlt   = 1; break;
            case 3500: flag_currentSpeedDistance = 1; break;
        }
        
        bitsTimer++;
        switch (bitsTimer) {
            case 1:
                writeBytes(0);
                writeBytes(0);
                LATCH_SEQ();
                bitsCalculation4();
                RA5=1; RA6=1; RB0=1;
                break;
            case 2:
                bitsCalculation1();
                RA5=0; RA6=1; RB0=1;
                LATCH_SEQ();
                break;
            case 3:
                writeBytes(0);
                writeBytes(0);
                LATCH_SEQ();
                bitsCalculation5();
                RA5=1; RA6=1; RB0=1;
                break;
            case 4:
                bitsCalculation2();
                RA5=1; RA6=0; RB0=1;
                LATCH_SEQ();
                break;
            case 5:
                writeBytes(0);
                writeBytes(0);
                LATCH_SEQ();
                bitsCalculation6();
                RA5=1; RA6=1; RB0=1;
                break;
            case 6:
                bitsCalculation3();
                RA5=1; RA6=1; RB0=0;
                LATCH_SEQ();
                bitsTimer = 0; // Reset bitsTimer to avoid overflow
                break;
            }
        
    }

    if (RBIF) {
    RBIF = 0;
    unsigned char portb   = PORTB;                        
    unsigned char nowRB5  = (portb >> 5) & 1;

    if (tickCount >= 1 && nowRB5 != lastRB5) {
        // capture & clear tickCounter
        lastDelta   = tickCount;
        lastLevel   = nowRB5;
        edgePending = 1;
        tickCount   = 0;
    }

    lastRB5 = nowRB5;
}

}


void initialize(){
    asm("nop"); 
    asm("clrwdt");                          // Clear watchdog timer at start

    OSCCON = 0x71;                          // Set internal oscillator to 16MHz, Fosc/1 (4T system, 0.25us/instruction)
    OPTION_REG = 0x07;                      // Prescaler set to 1:256 (if that's desired)

    batteryMultiplierCalculation();         // Calibrate or adjust batteryMultiplier based on EEPROM/ADC
    timer1_Initialize();                    // Initialize Timer1 for periodic interrupts (~0.032 sec)

    // Configure I/O ports:
    TRISA = 0b00000000;                     // All PORTA pins as outputs
    TRISB = 0b11111110;                     // All PORTB pins as outputs except RB0 (assumed input), adjust as needed

    IOCB = 0b00100000;   // Enable interrupt-on-change for RB5, RB0, RB1
    RBIE = 1;            // Enable the RB port change interrupt
    RBIF = 0;

    WPUA = 0b00000000;                      // Disable weak pull-ups on PORTA
    WPDB = 0b01010000;                      // Enable pull-downs on specific PORTB pins
    WPUB = 0b00001100;                       // Enable pull-ups on selected PORTB pins
    
    PORTA = 0b00000000;                     // Clear all PORTA outputs

    // Initialize LED drivers: set all bits high, then latch
    writeBytes(0xffff);                 // Write all ones to LED driver
    writeBytes(0xffff);  

     
    RA4 = 0;  
    RA5 = 0;  
    RA6 = 0;   
    RB0 = 1;                // Clear specified output pins
    latchBytes();                           // Latch the output so that LEDs are all on at startup

    

    // Initialize distance and battery values from EEPROM/ADC:
    eeprom_distance   = eeprom_distance_read();                     // Read stored distance from EEPROM
    distance_kilometers = eeprom_distance;                           // Initialize kilometers with EEPROM data
    trip_distance     = 0;                                          // Reset trip distance
    emaBattery    = ADC_Read_avg(9);                            // Get an averaged ADC reading
    emaBattery    = adc_multiplier * batteryMultiplier * emaBattery; // Scale battery ADC reading

    if(RB2==0){ 
            batteryLevelLimit = 60;
        }
        else{
            if(emaBattery<550){
                batteryLevelLimit = 48;
            }
            else{
                batteryLevelLimit = 72;
            }
            
        }
    numberLength = 2;
    distance2ndDigit = (batteryLevelLimit) % 10; // Get the tens digit
    distance3rdDigit = (batteryLevelLimit / 10) % 10; // Get the hundreds digit
}

void main(void) {
    initialize();
    while(1){
        // ——— Main Loop: state-machine decoder —————————————————————
        asm("clrwdt"); // Clear watchdog timer at the start of each loop iterationa
        asm("nop"); // NOP to ensure proper timing
        asm("nop"); // NOP to ensure proper timing

        // immediately process *all* pending edges before doing anything else
        while (edgePending) {
            unsigned int delta = lastDelta;
            unsigned char  lvl   = lastLevel;
            edgePending = 0;

    // --- your existing decode logic here, using `delta` and `lvl` ---
            if (!syncDetected) {
                if (delta > 100) {
                    syncDetected   = 1;
                    skipEdge       = 1;
                    bitPos         = 0;
                    bitIndex       = 0;
                    byte_position  = 0;
                    charLength     = 0;
                    tempBytes      = 0;
                }
            } else {
                if (skipEdge) {
                    skipEdge = 0;
                } else {
                    if ((bitPos & 1) == 0) {
                        lastTick = delta;
                    } else {
                        unsigned char b = (delta > lastTick);
                        if (charLength == 0) tempBytes = 0;
                        tempBytes |= (b << (7 - charLength));
                        charLength++;
                        if (charLength == 8) {
                            if (byte_position < 12) {
                                frameBuffer[byte_position++] = tempBytes;
                            } else {
                                syncDetected = 0;
                            }
                            charLength = 0;
                        }
                        bitIndex++;
                        if (byte_position == 12) {
                            if (calculate_xor_buf(frameBuffer[0], frameBuffer) == frameBuffer[11]) {
                                GIE = 0;  // disable interrupts
                                for (int i = 0; i < 12; ++i) frameCopy[i] = frameBuffer[i];
                                GIE = 1;  // re-enable interrupts
                                flag_processFaultData = 1;
                            }

                            syncDetected = 0;
                        }
                        if (bitIndex >= 96) {
                            syncDetected = 0;
                        }
                    }
                    bitPos++;
                }
            }
        }

        if(resetDistance){
            resetDistanceEEPROM();
        }
        if(flag_processFaultData){
            flag_processFaultData = 0; // Clear flag once processed
            processFaultData ();
        }
        if (flag_currentSpeedDistance) {
                eeprom_distance = eeprom_distance_read(); // Read distance from EEPROM
                distance_meters += (unsigned long)distanceMultiplier * (unsigned long)currentSpeed; // Update distance with current speed
                flag_currentSpeedDistance = 0; // Clear flag once processed
            }
        if(!syncDetected){
             if (flag_batteryDisplay) {
                batteryDisplay();           // Process battery voltage and update level indicators
                flag_batteryDisplay = 0;
            } 
            else if (flag_distanceVoltageAlt) {
                distanceVoltageAlternatorFunction(); // Alternate distance/voltage display mode
                flag_distanceVoltageAlt = 0;
            } 
            else if (flag_distanceWrite) {
                distanceWriteCalculations();  // Perform EEPROM distance update
                flag_distanceWrite = 0;
            }
        }

        asm("nop");                   // Minimal idle delay
        asm("clrwdt");                // Clear watchdog timer periodically
    }
}
