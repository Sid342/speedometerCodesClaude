/*
    Yatri Final Code
        max speed is around 30km/hr
        blinking of indicators is directly - not through the code. 
        do not have different levels for moving and still
        brightness control resistor is at 10k
        km's variance is 10%
        one level goes up and down at a time. the levels change in around 2-5 seconds
        reverse -- 12V is on and 0V is off
        display kilometers when the vehicle is moving and alternate between voltage and distance when the vehicle is at a standstill
        Voltage is displayed is whole numbers 
        lead acid and lithium -- purple wire, 48V and 60V - grey wire -- both options are present in the same code
*/

#include <cms.h>

# define Data_EEP
# define memoryAddressInitial 4
# define eepromAddress 1
#define batteryMultiplierAddress 5
# define batterySamplingDelayMoving 10 // 1200 // taking an average for these many times before changing the battery level
# define batterySamplingDelayStill  10 //25 // taking an average for these many times before changing the battery level
# define speedMultiplier 350 // ratio of resistances
# define maxSpeed 40  // max speed for Yatri
# define speedVoltageThreshold 10

#define HYSTERESIS_BUFFER 4 // min threshold that a voltage needs to rise to increase the battery level
#define ADC_ALPHA_FP 26  // fixed-point EMA alpha (~0.1 of 256)
#define BATTERY_MULT_MIN 300
#define BATTERY_MULT_MAX 554

// Define warm-up period (in number of samples)
#define WARM_UP_PERIOD 5

int batteryMultiplier = 380;
volatile int bitsTimer = 0;

// Battery type latched once at boot: index = (rb2 ? 0 : 2) + (rb6 ? 0 : 1)
// 0: 48V Lithium, 1: 48V Lead Acid, 2: 60V Lithium, 3: 60V Lead Acid
static unsigned char batteryTypeIndex = 0;

// ADC thresholds [type][level] (after -2 offset already applied)
static const unsigned int BATTERY_TABLE[4][4] = {
    {510, 503, 493, 478},  // 48V Lithium
    {461, 441, 421, 411},  // 48V Lead Acid
    {630, 623, 613, 598},  // 60V Lithium
    {583, 563, 543, 533}   // 60V Lead Acid
};


// Battery sampling delay of atlease 30 seconds (20 times) for a smoother and less irritating shift
//int batterySamplingDelay = 15;
// int batterySamplingStill = 0;
// int batterySamplingMoving = 0;
int batterySampling = 0;

//Having an input which makes it easier to test by switching the voltage and distance quickly the first time
volatile unsigned char isFirst = 1;
volatile unsigned char isSecond = 0;

//Distance Variables
volatile unsigned long int eeprom_distance=0; // storing the values that have been saved in the EEPROM of the controller
volatile unsigned long int distance_kilometers=0; // storing the total distance travelled (the total distance before saving in the EEPROM)
volatile unsigned long int distance_meters = 0;

// Deferred-write flags (set in ISR-dispatched fns, consumed in main())
volatile unsigned char pendingDistanceWrite = 0;
volatile unsigned char pendingStandstillWrite = 0;

//Battery Variables
int currentBattery = 0;
int currentBatteryThreshold = 0;
int currentBatteryInstant = 0;

// Battery Display Variables
char initialBatteryLevel = 4;
char currentBatteryLevel = 4;
volatile char batteryLevel = 4;

// Speed Variables
int initialSpeed = 0;
int initialSpeedVoltage = 0;
volatile int currentSpeed = 0;

// Speed Display Variables
int currentSpeedDisplay = 0;
int tempCurrentSpeed = 0;

// Timer Delay Variables
volatile char timer1Count = 0;  // for the basic functions
char timer1IndicatorCountLeft = 0; // for the indicators
char timer1IndicatorCountRight = 0; // for the indicators

// Indicator Flashing
char leftIndicatorFlag = 0; // Left indicator 
char rightIndicatorFlag = 0; // right indicator flag

// Battery Level Flag
char batteryLevelFlag = 0;
char batteryLevelFlag2 = 0;

// Voltage - Distance Flag
int displayVoltage = 0;
int distanceVoltageTimer = 50;
// Using this to set up a timer duration for displaying the ditance/voltage
int displayVoltageCount = 50;
unsigned long int distanceBatteryDisplay = 0;
int displayDistanceCount = 0;
char numberLength = 0;
int displayBatteryValue = 0;
// using displayBatteryValue as a point so that the display value does not change when being displayed

// Declare variables for warm-up and EMA
static int warmUpCounter = 0;
static volatile int emaBattery = 0;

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

    finalBit = finalBit<<1;
    if (RB5)
    {
        // if (rightIndicatorFlag == 1)
        // {
        //     finalBit = finalBit | 1;
        // }
        // else
        // {
        //     finalBit = finalBit | 0;
        // }
        finalBit = finalBit | 1;
    } // right indicator flag 

    finalBit = finalBit<<1;
    //finalBit = finalBit | !RB3; // reverse
    finalBit = finalBit | RB3; // reverse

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
    if (numberLength >=3)
    {
        finalBit = finalBit | display_number((distanceBatteryDisplay/1000)%10);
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
    finalBit = finalBit | display_number((distanceBatteryDisplay/10)%10);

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
    if (numberLength >=3)
    {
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
    if (numberLength >=3)
    {
        finalBit = finalBit | display_number((distanceBatteryDisplay/100)%10);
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

    finalBit = finalBit<<1; // left indicator flag 
    if (RB4)
    {
        // if (leftIndicatorFlag == 1)
        // {
        //     finalBit = finalBit | 1;
        // }
        // else
        // {
        //     finalBit = finalBit | 0;
        // }
        finalBit = finalBit | 1;
    } 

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
	T1CON = 0b00110001;  // Turn on Timer1, internal clock source Fosc, prescaler ratio 1:8
    INTCON = 0xE0; //Allow all unmasked interrupts and peripheral interrupts and timer0 interrupt 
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
		if((--i) == 0) //ad waits for a limited time to prevent an infinite loop
			return 0;
	}
    // till here 

    data = (unsigned int)(ADRESH<<4); 
	data |= (unsigned int)(ADRESL>>4); 

    //data = (unsigned int)(ADRESH);

    //data = data>>4;

    return data;

//   ADCON0 &= 0b01000011; //Clearing the Channel Selection Bits // shoud be 
//   ADCON0 |= channel<<2; //Setting the required Bits
//   __delay_ms(2); //Acquisition time to charge hold capacitor
//   GO_nDONE = 1; //Initializes A/D Conversion
//   while(GO_nDONE); //Wait for A/D Conversion to complete
//   return ((ADRESH<<8)+ADRESL); //Returns Result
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
	EECON1 |= 0x10; //The programming time is 2.5ms, the time is not fixed and accurate, and can be customized by the user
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
			//Note: If the program uses interrupts, it needs to execute GIE = ​�?, otherwise this statement needs to be blocked.									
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
	//Note: If the program uses interrupts, it needs to execute GIE = ​�?, otherwise this statement needs to be blocked.	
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

	totalDistance = (unsigned long)distanceTravelled3 * 10000UL
	                + (unsigned long)distanceTravelled2 * 100UL
	                + (unsigned long)distanceTravelled1; // combining all the bits
    return totalDistance;
}

int eeprom_distance_write(unsigned long distance_write_value, unsigned long distance_initial_value)
{
    volatile int distanceTravelled[3] = {0};
    volatile int initialDistance[3] = {0};
    int timeout = 0;
    int mainFlag = 1;
    // Init flags to 1 (success): a byte that doesn't need rewriting is already "done".
    int flag[3] = {1, 1, 1};

    // Extract distance travelled values
    for (int i = 0; i < 3; i++) {
        distanceTravelled[i] = distance_write_value % 100;
        distance_write_value /= 100;
        initialDistance[i] = distance_initial_value % 100;
        distance_initial_value /= 100;
    }

    // Write to memory and handle timeouts
    for (int i = 0; i < 3; i++) {
        if (distanceTravelled[i] != initialDistance[i]) {
            flag[i] = 0;  // clear before each attempt
            timeout = 0;
            while (flag[i] != 1 && timeout <= 10) {
                flag[i] = Memory_Write(eepromAddress + i, distanceTravelled[i]);
                timeout++;
            }
        }
    }

    // Check if all writes were successful
    if (flag[0] == 1 && flag[1] == 1 && flag[2] == 1) {
        mainFlag = 1;
    } else {
        mainFlag = 0;
    }

    return mainFlag;
}

long int ADC_Read_avg (unsigned char channel)
{
    // Fixed-point EMA: acc = (26 * raw + 230 * acc) >> 8  (alpha ~0.1)
    long int acc = ADC_Read(channel);
    for (int i = 0; i < 2; i++)
    {
        long int raw = ADC_Read(channel);
        acc = (ADC_ALPHA_FP * raw + (256 - ADC_ALPHA_FP) * acc) >> 8;
    }
    return acc;
}

void currentSpeedDistanceCalculations()
{
    long int currentSpeedVoltage;
    // Read raw smoothed ADC and scale to voltage units (integer math).
    // Original float chain: adc_multiplier_speed (0.0006103) * speedMultiplier (350) * raw
    //                    ~= raw * 21361 / 100000.
    long int raw = ADC_Read_avg(15);
    currentSpeedVoltage = (raw * 21361L) / 100000L;
    // NOTE: do NOT write `eeprom_distance = distance_kilometers` here.
    // After a km rollover (distanceWriteCalculations) sets pendingDistanceWrite,
    // the main loop snapshots `distance_kilometers` and `eeprom_distance` and
    // calls eeprom_distance_write which only writes the bytes that differ.
    // Overwriting eeprom_distance here would erase the "previous" reference
    // before main can persist it -> rollover km never reaches EEPROM.
    // eeprom_distance is updated only by main after a successful EEPROM write.

    // Hysteresis: only update if the new reading differs by 7 or more counts.
    if (calculate_abs((int)(currentSpeedVoltage - initialSpeedVoltage)) < 7) {
        currentSpeedVoltage = initialSpeedVoltage;
    }
    initialSpeedVoltage = (int)currentSpeedVoltage;

    // Continuous integer mapping: 30..240 -> 0..maxSpeed (40 km/hr)
    // currentSpeed = (v - 30) * 40 / 210
    if (currentSpeedVoltage >= 240) {
        currentSpeed = maxSpeed;
    } else if (currentSpeedVoltage > 30) {
        currentSpeed = (int)(((currentSpeedVoltage - 30) * (long)maxSpeed) / 210);
        if (currentSpeed > maxSpeed) currentSpeed = maxSpeed;
    } else {
        currentSpeed = 0;
    }

    // Distance accumulator (integer): distance_meters += (cs + is) * 21545 / 10000
    // 21545 = 0.173 (distanceMultiplier) * 13.9 (km/hr -> m/s factor /2 for trapezoid) * 1000 * 100 / 10
    distance_meters += ((unsigned long)(currentSpeed + initialSpeed) * 21545UL) / 10000UL;
    initialSpeed = currentSpeed;
}

void speedDisplay()
{
    // Fixed-point EMA: 0.4*temp + 0.6*current  ->  (4*temp + 6*current) / 10
    tempCurrentSpeed = (4 * tempCurrentSpeed + 6 * currentSpeed) / 10;
    currentSpeedDisplay = tempCurrentSpeed;  // update every call (no 8-call gate lag)
}

void batteryMapping(int voltageType, int isMovingBin)
{
    // Thresholds come from the static const BATTERY_TABLE indexed by
    // batteryTypeIndex (latched once at boot from RB2 and RB6).
    // t[0] = level-4 threshold (highest), t[3] = level-1 threshold (lowest).
    const unsigned int *t = BATTERY_TABLE[batteryTypeIndex];

    // Asymmetric hysteresis: moving DOWN uses the bare threshold; moving UP
    // requires threshold + HYSTERESIS_BUFFER so a battery hovering near a
    // threshold cannot hunt between bars.
    char prev = initialBatteryLevel;
    char target;

    if (currentBatteryThreshold >= (int)t[0])      target = 4;
    else if (currentBatteryThreshold >= (int)t[1]) target = 3;
    else if (currentBatteryThreshold >= (int)t[2]) target = 2;
    else if (currentBatteryThreshold >= (int)t[3]) target = 1;
    else                                            target = 0;

    if (target > prev) {
        // Going UP: require the upper threshold + buffer to actually move.
        // For each band higher than prev, check threshold + BUFFER.
        char up = prev;
        for (char i = 0; i < 4; i++) {
            char level = (char)(4 - i);
            if (level <= prev) break;
            if (currentBatteryThreshold >= (int)t[i] + HYSTERESIS_BUFFER) {
                up = level;
                break;
            }
        }
        currentBatteryLevel = up;
    } else {
        // Going DOWN or unchanged: use the bare-threshold mapping.
        currentBatteryLevel = target;
    }
}

void updateBatteryLevels()
{
    if ((initialBatteryLevel - currentBatteryLevel) > 1) {
        batteryLevel = --initialBatteryLevel;
        currentBatteryLevel = batteryLevel;
    } else if((currentBatteryLevel - initialBatteryLevel) > 1){
        batteryLevel = ++initialBatteryLevel;
        currentBatteryLevel = batteryLevel;
    } else {
        initialBatteryLevel = currentBatteryLevel;
        batteryLevel = currentBatteryLevel;
    }
}

void batteryDisplay()
{
    // Battery instantaneous reading: raw * batteryMultiplier * 5855 / 10000000 (was float adc_multiplier 0.0005855)
    long int rawBattery = ADC_Read_avg(9);
    currentBatteryInstant = (int)((rawBattery * (long)batteryMultiplier * 5855L) / 10000000L);

    if (warmUpCounter < WARM_UP_PERIOD) {
        // Neglect the first WARM_UP_PERIOD readings during warm-up
        warmUpCounter++;
    }
    else if (warmUpCounter == WARM_UP_PERIOD) {
        // Establish baseline after warm-up
        warmUpCounter++;
        emaBattery = rawBattery;  // EMA tracks raw ADC counts (used by batteryMapping)
        currentBattery = currentBatteryThreshold = currentBatteryInstant;

        // Initial battery level setup
        batteryMapping(0, 0);

        initialBatteryLevel = currentBatteryLevel;
        batteryLevel = currentBatteryLevel;
    }
    else {
        // Fixed-point EMA: emaBattery = (26*raw + 230*emaBattery) >> 8
        emaBattery = (ADC_ALPHA_FP * rawBattery + (256 - ADC_ALPHA_FP) * (long)emaBattery) >> 8;
        if (batterySampling == batterySamplingDelayStill) {
            currentBatteryThreshold = emaBattery;
            batterySampling = 0;
            batteryMapping(0, 0);

            updateBatteryLevels();
            currentBattery = currentBatteryInstant;
        } else {
            batterySampling++;
            currentBattery = currentBatteryInstant;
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

int roundBatteryValue(int batteryValue)
{
    int pointVal = batteryValue % 10;
    return (batteryValue / 10) + (pointVal >= 5 ? 1 : 0);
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
        // Defer the EEPROM write to main loop so the ISR-driven display doesn't stall.
        pendingStandstillWrite = 1;
    }

    if (isSecond > 0) isSecond--;  // unsigned char + guard prevents wrap-around to 255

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
        numberLength = 2;
        if (displayVoltageCount >= 0)
        {
            displayVoltageCount--;
            displayVoltage = 1;
            if (calculate_abs(displayBatteryValue - currentBattery) > 15)
            {
                displayBatteryValue = currentBattery;
            }
            distanceBatteryDisplay = roundBatteryValue(displayBatteryValue);
        }
        else
        {
            resetDisplayCounters();
        }
    }
    else
    {
        displayBatteryValue = currentBattery;
        displayVoltage = 0;
        displayDistanceCount++;
        distanceBatteryDisplay = eeprom_distance;
        // Saturate isFirst past the boot sequence so the unsigned-char counter
        // cannot wrap from 255 back to 0/1/21 and re-enter boot display.
        if (isFirst < 100) isFirst++;
    }
}

void distanceVoltageAlternatorFunction()
{
    numberLength = 5;

    if (currentSpeed > 0) // Vehicle is moving
    {
        displayBatteryValue = currentBattery;
        displayVoltage = 0;
        distanceBatteryDisplay = eeprom_distance;
    }
    else // Vehicle is at a standstill
    {
        if (isSecond > 190)
        {
            handleStandstillLogic();
        }
        else
        {
            handleFirstAndSecondFlags();
        }
    }
}

void distanceWriteCalculations()
{
    if (distance_meters > 100000UL) // Check if distance exceeds 1km
    {
        unsigned long km = distance_meters / 100000UL; // whole km accumulated
        distance_meters %= 100000UL;                   // remainder is the new meters

        distance_kilometers = eeprom_distance + km;    // add to the stored odometer
        // Defer the EEPROM write to main loop (Memory_Write would stall the ISR for ~2.5 ms).
        pendingDistanceWrite = 1;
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

        if (timer1IndicatorCountLeft == 100)
        {
            timer1IndicatorCountLeft = 0;
            leftIndicatorFlag = (RB4) ? !leftIndicatorFlag : 0;
        }
		
        if (timer1IndicatorCountRight == 100)
        {
            timer1IndicatorCountRight = 0;
            rightIndicatorFlag = (RB5) ? !rightIndicatorFlag : 0;
        }

        // distanceBatteryDisplay = currentBatteryThreshold;
        // numberLength = 5;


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
            distanceWriteCalculations();
            break;
        default:;
            break;
        }
	}
}

void batteryMultiplierCalculation(){

    batteryMultiplier = Memory_Read(eepromAddress + batteryMultiplierAddress);
    if (batteryMultiplier == 255)
    {
        // Delay using a loop of NOPs (no operation)
        for (int i = 0; i <= 1000; i++) asm("nop");

        // Live calibration. Float divide replaced with integer 64-bit divide:
        //  batteryMultiplier = 502 / (raw * 0.0005855) = 502 * 10000000 / (raw * 5855)
        long int raw = ADC_Read_avg(9);
        long long denom = (long long)raw * 5855LL;
        if (denom > 0) {
            batteryMultiplier = (int)(5020000000LL / denom);
        } else {
            batteryMultiplier = BATTERY_MULT_MIN;
        }

        // Clamp to safe range before persisting.
        if (batteryMultiplier < BATTERY_MULT_MIN) batteryMultiplier = BATTERY_MULT_MIN;
        if (batteryMultiplier > BATTERY_MULT_MAX) batteryMultiplier = BATTERY_MULT_MAX;

        Memory_Write(eepromAddress + batteryMultiplierAddress, batteryMultiplier - 300);
    }
    else
    {
        batteryMultiplier += 300; // Adjust the read batteryMultiplier value
        if (batteryMultiplier < BATTERY_MULT_MIN) batteryMultiplier = BATTERY_MULT_MIN;
        if (batteryMultiplier > BATTERY_MULT_MAX) batteryMultiplier = BATTERY_MULT_MAX;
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

    eeprom_distance = eeprom_distance_read();
    isSecond = (unsigned char)Memory_Read(memoryAddressInitial + eepromAddress);
    distance_kilometers = eeprom_distance;

    // Latch battery type from RB2/RB6 once at boot.
    // RB2: 0 -> 60V, 1 -> 48V; RB6: 0 -> Lithium, 1 -> Lead Acid.
    // batteryTypeIndex: 0 = 48V Li, 1 = 48V Lead, 2 = 60V Li, 3 = 60V Lead.
    {
        unsigned char rb2 = (RB2) ? 1 : 0;
        unsigned char rb6 = (RB6) ? 1 : 0;
        batteryTypeIndex = (rb2 ? 0 : 2) + (rb6 ? 1 : 0);
    }

    {
        long int rawBoot = ADC_Read_avg(9);
        currentBattery = (int)((rawBoot * (long)batteryMultiplier * 5855L) / 10000000L);
    }
    currentBatteryThreshold = currentBattery;

    while(1)
    {
        asm("clrwdt");

        // Consume deferred EEPROM writes set by ISR-dispatched tasks.
        if (pendingDistanceWrite)
        {
            unsigned long snapshotKm;
            unsigned long snapshotPrev;
            // Atomic snapshot: 32-bit reads need protection from ISR.
            GIE = 0;
            snapshotKm = distance_kilometers;
            snapshotPrev = eeprom_distance;
            GIE = 1;

            eeprom_distance_write(snapshotKm, snapshotPrev);

            GIE = 0;
            eeprom_distance = distance_kilometers;
            pendingDistanceWrite = 0;
            GIE = 1;
        }

        if (pendingStandstillWrite)
        {
            Memory_Write(eepromAddress + memoryAddressInitial, 2);
            pendingStandstillWrite = 0;
        }
    }
}

