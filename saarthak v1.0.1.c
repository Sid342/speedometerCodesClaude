/*
    integrated lead acid and lithium plus 48/60V in the same code.
    not using two different levels for moving and still here.
    INVERT THE RESVERSE LOGIC
    ADD THE BLINKING FOR THE INDICATORS

*/

#include <cms.h>

/*=============================================================================
  CUSTOMER CONFIGURATION — change these per vehicle/customer build
  All other constants below are internal and should not need adjustment
=============================================================================*/

// Distance calibration: corrects odometer if it reads high or low
// real_km_shown = raw_km * DISTANCE_CAL_NUM / DISTANCE_CAL_DEN
// Example: odometer shows 0.9 km per real km → NUM=10, DEN=9  (scales up by 1.11x)
// Example: odometer shows 0.8 km per real km → NUM=10, DEN=8  (scales up by 1.25x)
// Default (no correction): NUM=10, DEN=10
#define DISTANCE_CAL_NUM        10
#define DISTANCE_CAL_DEN        10

// Maximum speed cap (km/h) — set to vehicle's rated top speed
#define maxSpeed                45

// Battery hysteresis timers (number of batteryDisplay() calls = ~1.28s each)
// Increase bar after this many consecutive samples above threshold
#define batterySamplingUp       100   // ~2 min
// Decrease bar after this many consecutive samples below threshold
#define batterySamplingDown     1300  // ~27 min

/*=============================================================================
  INTERNAL CONSTANTS — do not change without engineering sign-off
=============================================================================*/

#define memoryAddressInitial        4
#define eepromAddress               1
#define batteryMultiplierAddress    5

// Distance accumulation constant. Internal unit: mm. 1 km = 1,000,000 mm.
// speed(km/h) * DIST_K = mm accumulated per sample interval (80ms)
// Derivation: (km/h) * (1000 m/km) / (3600 s/hr) * 0.08s * 1000 mm/m = speed * 22.2
// Integer approx: 22. Fine-tune if hardware shows systematic odometer drift.
#define DIST_K                      22

#define speedMultiplier             350
#define adc_multiplier              0.0005855
#define adc_multiplier_speed        0.0006103
#define maxSpeedThreshold           300   // speed voltage (scaled) above this clips to maxSpeed

// Battery level hysteresis buffers (in EMA units)
#define HYSTERESIS_BUFFER           2     // min rise above threshold to start increase timer
#define HYSTERESIS_BUFFER_DOWN      5     // min drop below threshold to start decrease timer (wider — prevents load-sag false decrease)

// Fixed-point EMA alpha values (alpha_fp / 256 = smoothing weight on new sample)
#define EMA_ALPHA_FP                51    // ≈ 0.20 — battery and general ADC
#define SPEED_EMA_ALPHA_FP          77    // ≈ 0.30 — speed (slightly more responsive)

// Speed zero deadband — km/h values below this are displayed as 0
#define SPEED_ZERO_DEADBAND         5

#define WARM_UP_PERIOD              5

int batteryMultiplier = 380;
volatile int bitsTimer = 0;

// Boot and standstill sequencing
unsigned char isFirst = 1;
volatile unsigned char isSecond = 0;       // unsigned char + > 0 guard before decrement; must hold EEPROM values up to 225

// Distance (unit: mm internally; 1 km = 1,000,000 mm)
volatile unsigned long int eeprom_distance = 0;
volatile unsigned long int distance_mm = 0;
volatile unsigned long int distance_kilometers = 0;

// Battery low indicator
volatile unsigned int batteryLowCount = 0;
volatile unsigned char batteryLowFlag = 0;

// Battery state
volatile int currentBatteryInstant = 0;
volatile int emaBattery = 0;
volatile int emaBatteryRaw = 0;   // fixed-point EMA accumulator for battery ADC (×256 internally)
volatile char batteryLevel = 4;

// Battery type index (derived once at boot from RB2/RB6 jumpers, never changes)
// 0=48V Lead Acid, 1=60V Lead Acid, 2=48V Lithium, 3=60V Lithium
unsigned char batteryTypeIndex = 0;

// Speed
volatile int currentSpeed = 0;
volatile int currentSpeedDisplay = 0;
volatile int initialSpeed = 0;
volatile int emaSpeedRaw = 0;     // fixed-point EMA accumulator for speed ADC (×256 internally)

// Speed display smoothing
volatile char timerCountSpeed = 0;
volatile int tempCurrentSpeed = 0;

// Timer / indicator counts
volatile char timer1Count = 0;
volatile char timer1IndicatorCountLeft = 0;
volatile char timer1IndicatorCountRight = 0;

// Display switching
volatile char displayVoltage = 0;
volatile char numberLength = 0;
volatile int distanceVoltageTimer = 50;
volatile int displayVoltageCount = 50;
volatile int displayDistanceCount = 0;
volatile unsigned long int distanceBatteryDisplay = 0;

// Battery EMA warm-up counter
static int warmUpCounter = 0;

// Battery level hysteresis timers (static globals, modified only by batteryDisplay)
static int upTimer = 0;
static int upResetCounter = 0;
static int downTimer = 0;
static int downResetCounter = 0;

// Deferred EEPROM write flags — set in ISR, cleared and acted on in main loop
volatile unsigned char pendingDistanceWrite = 0;
volatile unsigned char pendingStandstillWrite = 0;



int calculate_abs(int value){
    return (value < 0) ? -value : value;
}

void writeBytes (unsigned int bitFinal){
    char counter;
    char shiftVal;
    //finalBit = 0b1111;

    for ( counter = 0; counter < 16 ; counter++ )
        {
            shiftVal = ( bitFinal & 0x01 );
            RA1 = shiftVal;
            RA2 = 1;
            asm("nop");
            asm("nop");
            RA2 = 0;
            asm("nop");
            asm("nop");

            // shifting the bitFinal by one to input the next bit
            bitFinal = bitFinal >> 1;
        }
}

void latchBytes(){
    RA3=1;
    asm("nop");
    asm("nop");
    RA3 = 0;
}

unsigned char display_number(char num) {
    unsigned char displayBinaryNum = 0;

    switch(num)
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

void bitsCalculation1(){
    /*
        VCC1 is on
        km/hr , headlight, blank, right indicator, reverse, fault 1 - F19, km, voltage, units distance digit, fault - H20,
        speed 10's digit, blank, distance 4th digit, fault - H18
    */

    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit<<1;

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // km/hr light

    finalBit = finalBit<<1;
    finalBit = finalBit | RB2; // headlight

    finalBit = finalBit<<1; // blank

    finalBit = (finalBit << 1) | (RB5 ? 1 : 0);

    finalBit = finalBit<<1;
    finalBit = finalBit | RB3; // reverse
    // finalBit = finalBit | RB3; // reverse

    finalBit = finalBit<<1; // fault 1 blank right now

    //km
    finalBit = finalBit<<1;
    if (displayVoltage==0)
    {
        finalBit = finalBit | 1;
    }

    //voltage
    finalBit = finalBit<<1;
    if (displayVoltage==1)
    {
        finalBit = finalBit | 1;
    }

    // units distance digit - 0000x
    finalBit = finalBit<<7;
    finalBit = finalBit | display_number((distanceBatteryDisplay%10));

    finalBit = finalBit<<1; // fault 1 blank right now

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
    finalBit = finalBit<<1;

    // speed 2nd digit - x0
    finalBit = finalBit<<7;
    finalBit = finalBit | display_number((currentSpeed/10));

    finalBit = finalBit<<1; // blank

    // distance 4th digit - 0x000
    finalBit = finalBit<<7;
    if (displayVoltage == 0){
        finalBit = finalBit | display_number((distanceBatteryDisplay/1000)%10);
    }
    else{
        finalBit = finalBit | display_number((distanceBatteryDisplay/100)%10);
    }

    finalBit = finalBit<<1; // fault 1 blank right now

    writeBytes (finalBit);

}

void bitsCalculation2(){
    /*
        VCC2 is on
        speed units digit, blank, distance 2nd digit, fault - H12, speed 2nd digit, company logo, distance 5th digit, fault - H10
    */

    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit<<1;

    // speed 1st digit - 0x
    finalBit = finalBit<<7;
    finalBit = finalBit | display_number((currentSpeed%10));

    finalBit = finalBit<<1; // blank bit

    // distance 2nd digit - 000x0
    finalBit = finalBit<<7;
    if(displayVoltage==0){
        finalBit = finalBit | display_number((distanceBatteryDisplay/10)%10);
    }
    else{
        finalBit = finalBit | 0b0001000;
    }
    finalBit = finalBit<<1; // fault bit blank

    writeBytes(finalBit);


}

void bitsCalculation5(){
    /*
        VCC2 is on
        speed units digit, blank, distance 2nd digit, fault - H12, speed 2nd digit, company logo, distance 5th digit, fault - H10
    */

    unsigned long int finalBit = 0;
    finalBit = 1;
    finalBit = finalBit<<1;

    // speed 2nd digit - x0
    finalBit = finalBit<<7;
    finalBit = finalBit | display_number((currentSpeed/10));

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // company logo

    // distance 5th digit - x0000
    finalBit = finalBit<<7;
    if(displayVoltage==0){
        finalBit = finalBit | display_number((distanceBatteryDisplay/10000)%10);
    }

    finalBit = finalBit<<1; // fault bit blank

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
    finalBit = finalBit<<1;

    // speed 1st digit - 0x
    finalBit = finalBit<<7;
    finalBit = finalBit | display_number((currentSpeed%10));

    finalBit = finalBit<<1; // blank bit

    // distance 3rd digit - 00x00
    finalBit = finalBit<<7;
    if(displayVoltage==0){
        finalBit = finalBit | display_number((distanceBatteryDisplay/100)%10);
    }
    else{
        finalBit = finalBit | display_number((distanceBatteryDisplay/10)%10);
    }

    finalBit = finalBit<<1; // fault bit blank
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
    finalBit = finalBit<<1;

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // ready

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // company logo

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // ready

    finalBit = finalBit<<1;
    finalBit = finalBit | 1; // company logo

    finalBit = finalBit<<1; // fault bit blank

    finalBit = finalBit<<1; // fault bit blank

    finalBit = finalBit<<1; // fault bit blank

    finalBit = finalBit<<1; // fault bit blank

    finalBit = (finalBit << 1) | (RB4 ? 1 : 0); // left indicator flag

    finalBit = finalBit<<1; // blank

    // battery low indicator
    finalBit = finalBit<<1;
    if (batteryLevel ==0)
    {
        finalBit = finalBit | 1;
    }

    volatile int temp = 0;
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
        temp = 0b0000;
    }
    finalBit = finalBit<<4;
    finalBit = finalBit | temp;
    temp = 0;

    finalBit = finalBit<<1; // fault bit blank

    writeBytes(finalBit);

}

void timer1_Initialize()
{

    /*-------------------------------------------------
        Remarks: Timing time calculation method
          Timing time T = {1/[(Fosc)*prescaler ratio)]}*(65535-[TMR1H:TMR1L])
          Calculation example of this program:
          T = {1/[(16)*1]}*(65536 - 63536)
		    = 125us

        For us, T = 0.032s, prescalar = 8, TMR1H:TMR1L = 1 = 0x5FF

    --------------------------------------------------*/

    //------------------------------------------
    // Initializing the TIMER1 for the delay
    //Using Timer 1 to have a 100ms delay for distance calculations
    TMR1CS = 0;
	TMR1L = 0xFF; //Assign initial value
	TMR1H = 0x5;
	TMR1IF = 0; //Clear the interrupt flag bit
	TMR1IE = 1; //Allow Timer1 interrupt
	T1CON = 0b00110001;  // prescaler 1:8 → 32ms period. Was 0b00000001 (1:1 = 16ms — all timing was 2× too fast)
    INTCON = 0xC0; // GIE + PEIE only. Was 0xE0 which also set TMR0IE — no Timer0 handler exists, caused spurious ISR entries
    //------------------------------------------

}

long int  ADC_Read(unsigned char channel)
// ADC read takes around 250us, so we dont really need to worry about the time here
{
    long int data;
    // using left justified bits therefore ADCON1 = 0, because I want a higher resolution output of 12 bits
    ADCON1 = 0;
    if(channel & 0x10) // Set CHS4, this bit is in the ADCON1 register
		ADCON1 |= 0x40;

    ADCON1 = ADCON1 | 0b100; // setting as internal reference (2.4 V) since the last bit is also zero

    //using the 5 Volt as reference voltage since the 3rd bit of ADCON1 needs to be zero
    //ADCON1 |= 0x04; // using LDO as the internal reference // no particular reason for this tbh


    ADCON0 = 0;
	channel &= 0x0f; // selecting the right most 4 bits of the channel. not necessary as such but doing this just to be safe
    ADCON0 = ADCON0 | (1 << 7); // selecting the ADCS<0:1> as 10 and thereby implementing the single AD time to be Fsys/32. Since we take Fsys as 16Mhz,
                                // single AD conversion time becomes 16uS and total time for one conversion becomes 256uS (which we will take to find the distance)
    ADCON0 |= channel<<2; //Setting the channel which we are using to do the ADC conversion from
    ADCON0 |= 0x01; //Enable ADC  by setting ADON bit to 1

    asm("nop");
	asm("nop" );
	GODONE = 1; //Start conversion

    // this block has been copied directly from ADC demo code.
    volatile unsigned char i = 0;
    while(GODONE)
	{
		asm("nop");
		asm("nop");
		if((--i) == 0) //ad waits for a limited time to prevent an infinite loop, but it must be considered that the conversion time cannot be longer than this time
			return 0;   // timeout — return 0 rather than garbage
	}
    // till here

    data = (unsigned int)(ADRESH<<4);
	data |= (unsigned int)(ADRESL>>4);

    //data = (unsigned int)(ADRESH);

    //data = data>>4;

    return data;
}

unsigned int Memory_Read(unsigned int Addr)
{
	EEADR = Addr;
	EEPGD = 0; //Access the EEPROM memory (if the bit is 0, we use program memory but we cannot write in program memory)

	RD=1; //Read operation allowed
	asm("nop");
	asm("nop");
    return (EEDAT);
}

unsigned char Memory_Write(unsigned int Addr, unsigned char Value)
{

	volatile unsigned char i = 0;

									//Put the address to be written into the EEADDR register
	EEADR = Addr;
	EEDAT= Value; //Add the data to be written to the EEPROM data register
	EECON1 = 0;
	EEPGD = 0; //Access the EEPROM memory (if the bit is 0, we use program memory but we cannot write in program memory)
	EECON1 |= 0x10; // enable self-write; was: EECON1 | = 0x10 (space = bug — bit never set, EEPROM writes silently failed)
	asm("clrwdt");


    WREN = 1; //Write cycles allowed // Part of EECON register

	GIE =0; //Turn off interrupts
	GIE =0;
	GIE =0;
	while(GIE)
	{
		GIE =0; //Make sure interrupts are turned off
		if(0 == --i)
		{
			//Note: If the program uses interrupts, it needs to execute GIE = ​​?, otherwise this statement needs to be blocked.
			GIE =1; //General interrupt GIE is set to 1
			return 0;
		}
	}
	asm("clrwdt");

	EECON2 = 0x55; //Write 0x55 to EECON2
	EECON2 = 0xaa; //Write 0xaa to EECON2
	WR = 1; //Start write cycle
	asm("nop");
	asm("nop");
	asm("clrwdt");
	WREN = 0; //Disable writing
	//Note: If the program uses interrupts, it needs to execute GIE = ​​?, otherwise this statement needs to be blocked.
	GIE =1; //General interrupt GIE is set to 1

	if(WRERR) return 0; //Write operation error
	else return 1; //Complete writing
}

unsigned long int eeprom_distance_read(){
    unsigned int distanceTravelled1;
    unsigned int distanceTravelled2;
    unsigned int distanceTravelled3;
    unsigned long int totalDistance;

    distanceTravelled1 = (int)Memory_Read (eepromAddress); // reading the distance saved before switching off the device rightmost two digits
    distanceTravelled2 = (int)Memory_Read (eepromAddress+1); // reading the distance saved before switching off the device middle two digits
    distanceTravelled3 = (int)Memory_Read (eepromAddress+2); // reading the distance saved before switching off the device leftmost two digits
    if ((distanceTravelled1 ==255)&(distanceTravelled2 ==255)&(distanceTravelled3 ==255))
	{
        totalDistance = 0;
        Memory_Write(eepromAddress,0);
        Memory_Write(eepromAddress+1,0);
        Memory_Write(eepromAddress+2,0);
        return 0;
	}

	// Cast to unsigned long to avoid 16-bit int overflow (distanceTravelled3*10000 could exceed 65535).
	totalDistance = (unsigned long)distanceTravelled3 * 10000UL
	              + (unsigned long)distanceTravelled2 * 100UL
	              + (unsigned long)distanceTravelled1;
    return totalDistance;
}

int eeprom_distance_write(unsigned long int distance_write_value, unsigned long int distance_initial_value)
{
    unsigned char distanceTravelled[3] = {0};
    unsigned char initialDistance[3] = {0};
    int timeout = 0;
    int flag[3] = {1, 1, 1};   // default = success; only overwritten if a write is attempted and fails

    // Extract base-100 encoded bytes
    for (int i = 0; i < 3; i++) {
        distanceTravelled[i] = distance_write_value % 100;
        distance_write_value /= 100;
        initialDistance[i] = distance_initial_value % 100;
        distance_initial_value /= 100;
    }

    // Only write bytes that changed; retry up to 10x per byte
    for (int i = 0; i < 3; i++) {
        if (distanceTravelled[i] != initialDistance[i]) {
            timeout = 0;
            flag[i] = 0;
            while (flag[i] != 1 && timeout <= 10) {
                flag[i] = Memory_Write(eepromAddress + i, distanceTravelled[i]);
                timeout++;
            }
        }
        // if equal: no write needed, flag[i] stays 1 (success)
    }

    return (flag[0] == 1 && flag[1] == 1 && flag[2] == 1) ? 1 : 0;
}

// Fixed-point EMA. Accumulator is scaled ×256 to preserve fractional bits without float.
// alpha_fp/256 = weight on new sample. Returns current integer EMA value.
long int ADC_Read_avg_fp(unsigned char channel, int *accumulator, unsigned char alpha_fp)
{
    long int raw = ADC_Read(channel);
    *accumulator = ((long int)alpha_fp * raw + (long int)(256 - alpha_fp) * (*accumulator)) >> 8;
    return *accumulator;
}

void currentSpeedDistanceCalculations()
{
    // Single ADC read with fixed-point EMA — removes double-read and broken float EMA
    long int rawAdc = ADC_Read_avg_fp(15, &emaSpeedRaw, SPEED_EMA_ALPHA_FP);

    // Scale raw ADC to speed-voltage range using integer math.
    // Original: rawAdc * adc_multiplier_speed (0.0006103) * speedMultiplier (350) = rawAdc * 0.21361
    // Integer: scaled = (rawAdc * 21361) / 100000   — keeps full precision, no float library
    int speedVoltageScaled = (int)(((long int)rawAdc * 21361L) / 100000L);

    // Convert to km/h (was: (scaled - 30) * 0.165 — float multiply replaced with integer linear map).
    // Mapping: scaled=30 -> 0 km/h, scaled=maxSpeedThreshold (300) -> maxSpeed (45). Slope = 45/270 = 1/6.
    int newSpeed;
    if (speedVoltageScaled >= maxSpeedThreshold) {
        newSpeed = maxSpeed;
    } else if (speedVoltageScaled > 30) {
        newSpeed = ((speedVoltageScaled - 30) * maxSpeed) / (maxSpeedThreshold - 30);
    } else {
        newSpeed = 0;
    }

    // Zero deadband: suppress display flicker at rest
    if (newSpeed < SPEED_ZERO_DEADBAND) {
        newSpeed = 0;
    }

    initialSpeed = currentSpeed;
    currentSpeed = newSpeed;

    // Distance accumulation (integer, mm units). eeprom_distance tracks the last value written to
    // EEPROM and is only updated by the main loop after a successful write — never here.
    unsigned long int delta = ((unsigned long int)(currentSpeed + initialSpeed) * DIST_K) / 2;
    delta = (delta * DISTANCE_CAL_NUM) / DISTANCE_CAL_DEN;
    distance_mm += delta;
}

void speedDisplay()
{
    // Simple average for display smoothing — updates every call (was every 8 calls = 2s lag)
    tempCurrentSpeed = (tempCurrentSpeed + currentSpeed) >> 1;
    currentSpeedDisplay = tempCurrentSpeed;
    timerCountSpeed = 0;
}

// Battery thresholds by type. Row index = batteryTypeIndex (set at boot from RB2/RB6).
// Each row: [level4_min, level3_min, level2_min, level1_min]
// Values identical to production — do not change without hardware validation.
static const int BATTERY_TABLE[4][4] = {
    {498, 489, 480, 473},   // 0: 48V Lead Acid
    {618, 609, 600, 593},   // 1: 60V Lead Acid
    {525, 518, 509, 500},   // 2: 48V Lithium
    {623, 612, 602, 596},   // 3: 60V Lithium
};

void batteryDisplay()
{
    // Integer scaling: was adc_multiplier (0.0005855) * batteryMultiplier * raw — float library on PIC16F.
    // Replacement: (raw * batteryMultiplier * 5855) / 10000000  — equivalent magnitude, no float.
    // AUDIT FIX: rawBatt(<=4095) * batteryMultiplier(<=554) * 5855 = up to 1.328e10, exceeds 32-bit
    // signed long max (2.147e9). Compute in two stages to keep every intermediate inside long.
    //   stage1 = (raw * 5855) / 10000   → max 4095 * 5855 / 10000 = 2397, fits in long
    //   stage2 = (stage1 * batteryMultiplier) / 1000 → max 2397 * 554 / 1000 = 1327, fits in int
    // Equivalent to (raw * batteryMultiplier * 5855) / 10000000 with rounding within ~0.05%.
    long int rawBatt = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_ALPHA_FP);
    long int battStage1 = (rawBatt * 5855L) / 10000L;
    currentBatteryInstant = (int)((battStage1 * batteryMultiplier) / 1000L);

    const int *thresholds = BATTERY_TABLE[batteryTypeIndex];

    if (warmUpCounter < WARM_UP_PERIOD) {
        warmUpCounter++;
    }
    else if (warmUpCounter == WARM_UP_PERIOD) {
        warmUpCounter++;
        emaBattery = currentBatteryInstant;

        batteryLevel = 0;
        for (int i = 0; i < 4; i++) {
            if (emaBattery >= thresholds[i]) {
                batteryLevel = 4 - i;
                break;
            }
        }
    }
    else {
        // Fixed-point EMA: same alpha as before (EMA_ALPHA_FP/256 ≈ 0.2), correct integer math
        emaBattery = ((long int)EMA_ALPHA_FP * currentBatteryInstant +
                      (long int)(256 - EMA_ALPHA_FP) * emaBattery) >> 8;

        int increaseThreshold = -1;
        int decreaseThreshold = -1;

        if (batteryLevel < 4) {
            increaseThreshold = thresholds[3 - batteryLevel];
        }
        if (batteryLevel > 0) {
            decreaseThreshold = thresholds[4 - batteryLevel];
        }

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
            if (emaBattery < decreaseThreshold - HYSTERESIS_BUFFER_DOWN) {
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

        // --- Level updates ---
        if (upTimer >= batterySamplingUp) {
            batteryLevel++;
            if (batteryLevel > 4) batteryLevel = 4;
            upTimer = 0; upResetCounter = 0;
            downTimer = 0; downResetCounter = 0;
        }
        if (downTimer >= batterySamplingDown) {
            if (batteryLevel > 0) batteryLevel--;   // edge case: check before decrement (unsigned char)
            upTimer = 0; upResetCounter = 0;
            downTimer = 0; downResetCounter = 0;
        }
    }
}

// Using these functions to only show the distance when the vehicle is moving and shwoing both when the vehicle is at a standstill.
void setDisplayAndTimer(int timerValue, int distanceCount, int voltageCount)
{
    distanceVoltageTimer = timerValue;
    displayDistanceCount = distanceCount;
    displayVoltageCount = voltageCount;
}

void resetDisplayCounters()
{
    displayVoltageCount = distanceVoltageTimer;
    displayDistanceCount = 0;
}

void handleStandstillLogic()
{
    if (isSecond == 200)
    {
        pendingStandstillWrite = 1;    // deferred — main loop does the actual EEPROM write
    }

    if (isSecond > 0)                  // unsigned char wrap guard
    {
        isSecond--;
    }

    if (isSecond < 225)
    {
        displayVoltage = 1;
        distanceBatteryDisplay = currentBatteryInstant;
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
        //numberLength = 5;
        if (displayVoltageCount >= 0)
        {
            displayVoltageCount--;
            displayVoltage = 1;
            distanceBatteryDisplay = emaBattery;
        }
        else
        {
            resetDisplayCounters();
        }
    }
    else
    {
        displayVoltage = 0;
        displayDistanceCount++;
        distanceBatteryDisplay = eeprom_distance;
        isFirst++;
    }
}

void distanceVoltageAlternatorFunction()
{
    numberLength = 5;
    if (isSecond > 190)
    {
        handleStandstillLogic();
    }
    else
    {
        handleFirstAndSecondFlags();
    }
}

void distanceRolloverCheck()
{
    // 1 km = 1,000,000 mm
    if (distance_mm >= 1000000UL)
    {
        unsigned long int new_km = distance_mm / 1000000UL;
        distance_mm %= 1000000UL;       // keep sub-km remainder — no double-count
        distance_kilometers += new_km;
        pendingDistanceWrite = 1;       // signal main loop to write EEPROM (not here — EEPROM write blocks ISR)
    }
}

void interrupt Timer1_Isr()
{
	if(TMR1IF)
	{
	//------------------------------------------
		TMR1L += 0xFF;
		TMR1H += 0x5; //Reassign the initial value. Timer1 already counts before the assignment, so the initial value is added on this basis.
								//In fact, Time is always counting during the process of entering the interrupt and so on.
	//------------------------------------------
		timer1Count += 1;
        timer1IndicatorCountLeft+=1;
		timer1IndicatorCountRight+=1;

        // A blinking delay taking into account 0.032 seconds timer. When timerIndicatorOutputLeft is 15, we have 0.032*15 = 0.5 sec delay

		TMR1IF = 0; //Clear the interrupt flag bit
        bitsTimer+=1;


        switch (bitsTimer)
            {
            case 1:
                bitsCalculation4();
                bitsCalculation1();
                RA5 = 0; // VCC1
                RA6 = 1; // VCC2
                RB0 = 1; // VCC3
                asm("nop");
                asm("clrwdt");
                asm("nop");
                latchBytes();
                break;
            case 2:
                bitsCalculation5();
                bitsCalculation2();
                RA5 = 1; // VCC1
                RA6 = 0; // VCC2
                RB0 = 1; // VCC3
                asm("nop");
                asm("clrwdt");
                asm("nop");
                latchBytes();
                break;
            case 3:
                bitsCalculation6();
                bitsCalculation3();
                RA5 = 1; // VCC1
                RA6 = 1; // VCC2
                RB0 = 0; // VCC3
                asm("nop");
                asm("clrwdt");
                asm("nop");
                latchBytes();
                bitsTimer = 0;
                break;
            default:
                break;
            }


        switch (timer1Count)
        {
        case 5: currentSpeedDistanceCalculations();
            break;
        case 15: speedDisplay();
            break;
        case 20: batteryDisplay();
            break;
        case 30: distanceVoltageAlternatorFunction();
            break;
        case 40: timer1Count = 0;
            distanceRolloverCheck();
            break;
        default:;
            break;
        }
	}
}

void batteryMultiplierCalculation()
{
    batteryMultiplier = Memory_Read(eepromAddress + batteryMultiplierAddress);

    if (batteryMultiplier == 255)
    {
        // First boot — auto-calibrate from live ADC reading
        for (int i = 0; i <= 1000; i++) asm("nop");

        long int rawAdc = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_ALPHA_FP);
        float batteryZero = rawAdc * adc_multiplier;

        if (batteryZero < 0.01f) {
            // ADC read implausibly low — skip calibration, use safe default
            batteryMultiplier = 380;
            return;
        }

        batteryMultiplier = (int)(502.0f / batteryZero);

        // Clamp: stored value = batteryMultiplier - 300, must fit unsigned char (0-254; 255 = uncalibrated sentinel).
        // So batteryMultiplier must be in range 300-554.
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;

        Memory_Write(eepromAddress + batteryMultiplierAddress, (unsigned char)(batteryMultiplier - 300));
        Memory_Write(eepromAddress, 0);
        Memory_Write(eepromAddress + 1, 0);
        Memory_Write(eepromAddress + 2, 0);
    }
    else
    {
        batteryMultiplier = (int)batteryMultiplier + 300;
        // Clamp range [300, 554]: corrupt EEPROM would otherwise produce out-of-range scaling.
        if (batteryMultiplier < 300) batteryMultiplier = 300;
        if (batteryMultiplier > 554) batteryMultiplier = 554;
    }
}

void main()
{
    asm("nop");
    asm("clrwdt");

    OSCCON = 0x71;
    //16MHZ, internal oscillator is used as system clock, Fsoc/1, 4T system (one instruction cycle means 4 clock edges),each instruction is 0.25us
	OPTION_REG =0x07;

    batteryMultiplierCalculation();
    timer1_Initialize();
    // initializing the Timer 1 for getting a time delay of 0.032 sec per interrupt;

    TRISA = 0b0; // RA1-RA6 are all outputs
    TRISB = 0b11111110; // 1 means an input
    //RB0 and RB6 are all outputs
	WPUA = 0B00000000;
    // RA4 and RA5 are being pulled up to check if they have been attached to ground or not.
    //If they have been attached to the ground, i.e. their value is zero, we need to take the battery reference voltage to be 60V.
    //If not attached to ground, we need to take the battery level voltage as 48/72 depending on the first read


    WPDB = 0b00111100; // 1 means pull down
    WPUB = 0b1000100; // 1 means pull up
    // RB2 and RB6 are pull up here

    PORTA = 0b0; //setting all the PORTA outputs as 0;

    writeBytes(0xFFFFFFFF);
    RA4 = 0;
    RA5 = 0;
    RA6 = 0;
    RB0 = 0;
    latchBytes();
    // initially keeping ll the bits as high and switching on all the LED's

    // Derive battery type from hardware jumpers â must happen before batteryDisplay is called
    if      (RB2 == 1 && RB6 == 1) batteryTypeIndex = 0;   // 48V Lead Acid
    else if (RB2 == 0 && RB6 == 1) batteryTypeIndex = 1;   // 60V Lead Acid
    else if (RB2 == 1 && RB6 == 0) batteryTypeIndex = 2;   // 48V Lithium
    else                            batteryTypeIndex = 3;   // 60V Lithium

    // AUDIT FIX: read EEPROM into locals first (Memory_Read/Write internally toggle GIE so we
    // cannot wrap them inside an outer GIE guard), then commit to the volatile globals under
    // a critical section. distance_kilometers and eeprom_distance are 32-bit; without the guard
    // the four-byte stores can be torn against the ISR's bitsCalculation/handleFirstAndSecondFlags
    // which read eeprom_distance.
    unsigned long int eeprom_distance_init = eeprom_distance_read();
    unsigned char isSecond_init = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);
    GIE = 0;
    eeprom_distance = eeprom_distance_init;
    distance_kilometers = eeprom_distance_init;
    isSecond = isSecond_init;
    GIE = 1;

    // Initialize battery EMA from first ADC read using integer math (matches batteryDisplay scale).
    // AUDIT FIX: split into two stages so every intermediate stays inside 32-bit signed long
    // (raw * batteryMultiplier * 5855 = up to 1.328e10, exceeds long max).
    // AUDIT FIX: emaBatteryRaw and emaBattery are also touched by the ISR's batteryDisplay (case 20).
    // Disable interrupts during the seed so the ADC_Read_avg_fp read-modify-write on emaBatteryRaw
    // and the 16-bit store to emaBattery cannot race with an ISR update.
    GIE = 0;
    long int initBatt = ADC_Read_avg_fp(9, &emaBatteryRaw, EMA_ALPHA_FP);
    long int initStage1 = (initBatt * 5855L) / 10000L;
    emaBattery = (int)((initStage1 * batteryMultiplier) / 1000L);
    GIE = 1;

    while(1)
    {
        if (pendingDistanceWrite)
        {
            pendingDistanceWrite = 0;
            // Atomic snapshot of 32-bit volatiles shared with ISR — non-atomic reads on 8-bit MCU
            // could otherwise tear across an ISR-driven kilometre rollover.
            unsigned long int km_snap;
            unsigned long int eeprom_snap;
            GIE = 0;
            km_snap     = distance_kilometers;
            eeprom_snap = eeprom_distance;
            GIE = 1;
            // AUDIT FIX: only advance the "last saved" tracker when the write actually succeeded —
            // otherwise a stuck-EEPROM failure would silently lose the rollover instead of being
            // retried on the next ISR-driven flag set. eeprom_distance_write already returns 1 on
            // success / 0 on any per-byte timeout failure.
            if (eeprom_distance_write(km_snap, eeprom_snap))
            {
                GIE = 0;
                eeprom_distance = km_snap;
                GIE = 1;
            }
        }
        if (pendingStandstillWrite)
        {
            pendingStandstillWrite = 0;
            Memory_Write(eepromAddress + memoryAddressInitial, 2);
        }
        asm("nop");
        asm("clrwdt");
    }
}
