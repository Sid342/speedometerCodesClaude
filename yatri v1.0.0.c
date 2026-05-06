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
# define distanceMultiplier  0.173 // using this to multiply with the speed for distance calculations
# define speedMultiplier 350 // ratio of resistances
# define adc_multiplier 0.0005855 //0.009765; // converting the value read in the ADC to the actual value read at the controller (2.5V reference and converting it into 8 bits)
// 2.5/2^8
# define adc_multiplier_speed 0.0006103 //0.009765; // converting the value read in the ADC to the actual value read at the controller (2.5V reference and converting it into 8 bits)
// 2.5/2^8
# define maxSpeedMultiplier 0.148  //0.166
# define maxSpeed 40  // 35
// For Yatri, max speed is 30km/hr. Between 30V and 240V, the speed rises to 30km/hr. 
//30/210 = 0.142
//35/210 = 0.166 -- City Life
# define speedVoltageThreshold 10

#define HYSTERESIS_BUFFER 4 // min threshold that a voltage needs to rise to increase the battery level 
                            // i.e. if the threshold for battery is 50V, and at 49.9V we have three bars, we will have the next bar not at 50.1 but at 50.6V                      
#define EMA_ALPHA 0.2 // using this value for exponential mopving average in battery and ADC_reads

// Define warm-up period (in number of samples)
#define WARM_UP_PERIOD 5
# define batteryDecreaseVoltageValue 1
#define DELAY_THRESHOLD 5

int batteryMultiplier = 380;
int bitsTimer = 0;


// Battery sampling delay of atlease 30 seconds (20 times) for a smoother and less irritating shift
//int batterySamplingDelay = 15;
// int batterySamplingStill = 0;
// int batterySamplingMoving = 0;
int batterySampling = 0;

//Having an input which makes it easier to test by switching the voltage and distance quickly the first time
char isFirst = 1;
char isSecond = 0;

//Distance Variables
unsigned long int eeprom_distance=0; // storing the values that have been saved in the EEPROM of the controller
unsigned long int distance_kilometers=0; // storing the total distance travelled (the total distance before saving in the EEPROM)
unsigned long int distance_meters = 0;

//Battery Variables
//int initialBattery=0; // storing the initial battery (need it so that we do not suddenly drop the battery level)
int currentBattery = 0;
int currentBatteryThreshold = 0;
int currentBatteryInstant = 0;

//int batteryMultiplier = 364;

// Battery Display Variables
char initialBatteryLevel = 4;
char currentBatteryLevel = 4;
char batteryLevel = 4;
// Static variable to store the maximum battery level when not moving

// Speed Variables
int initialSpeed = 0;
int initialSpeedVoltage = 0;
int speedVoltage = 0;  // using this to check for any load on the battery
int currentSpeed = 0;

// Speed Display Variables
char timerCountSpeed = 0;
int currentSpeedDisplay = 0;
int tempCurrentSpeed = 0;

// Timer Delay Variables
char timer1Count = 0;  // for the basic funtions 
char timer1IndicatorCountLeft = 0; // for the indicators
char timer1IndicatorCountRight = 0; // for the indicators

// Indicator Flashing
char leftIndicatorFlag = 0; // Left indicator 
char rightIndicatorFlag = 0; // right indicator flag

// Battery Level Flag
char batteryLevelFlag = 0;
char batteryLevelFlag2 = 0;
char batteryDecreaseVoltageFlag = batteryDecreaseVoltageValue;
// Using this to decrease a large sudden battery decrease  

// Voltage - Distance Flag
int displayVoltage = 0;
int distanceVoltageTimer = 50;
// Using this to set up a timer duration for displaying the ditance/voltage
int displayVoltageCount = 50;
unsigned long long int distanceBatteryDisplay = 0;
int displayDistanceCount = 0;
char numberLength = 0;
int displayBatteryValue = 0;
// using displayBatteryValue as a point so that the display value does not change when being displayed

// Declare variables for warm-up and EMA
static int warmUpCounter = 0;
// static int emaBatteryStill = 0;
// static int emaBatteryMoving = 0;
static int emaBattery = 0;
static int delayCounter = DELAY_THRESHOLD;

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
	T1CON = 0b00000001;  //0b00110001; //Turn on Timer1, use the internal clock source Fosc, and the prescaler ratio is 1:8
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
		if((--i) == 0) //ad waits for a limited time to prevent an infinite loop, but it must be considered that the conversion time cannot be longer than this time 
			return; 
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
	EECON1 | = 0x10; //The programming time is 2.5ms, the time is not fixed and accurate, and can be customized by the user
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

	totalDistance = distanceTravelled3*10000 + distanceTravelled2*100 + distanceTravelled1*1; // combining all the bits
    return totalDistance;
}

int eeprom_distance_write(long long int distance_write_value, long long int distance_initial_value)
{
    volatile int distanceTravelled[3] = {0};
    volatile int initialDistance[3] = {0};
    int timeout = 0;
    int mainFlag = 1;
    int flag[3] = {0};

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

int voltageStepFunction(int adc_speed)
{
    int step = 5;          // The step size is 5
    int min_adc = 25;      // Minimum adc_speed value to have a non-zero voltage
    int max_adc = 240;     // Maximum adc_speed value for the step range

    if (adc_speed < min_adc) {
        return 0; // If adc_speed is below the minimum threshold, return 0
    } else if (adc_speed > max_adc) {
        return max_adc; // If adc_speed is above the maximum threshold, return the maximum threshold
    } else {
        int steps = (adc_speed - min_adc) / step; // Calculate the number of steps
        return min_adc + steps * step; // Calculate and return the corresponding speedVoltage
    }
}

long int ADC_Read_avg (unsigned char channel)
{
    long long int adc_value = 0;
    adc_value = ADC_Read(channel);
    for (int i = 0; i<2;i++)
    {
        adc_value = (EMA_ALPHA*ADC_Read(channel)+((1 - EMA_ALPHA))*adc_value);
    }
    return adc_value;
}

void currentSpeedDistanceCalculations()
{
    int currentSpeedVoltage;
    // Read and calculate the current speed voltage
    currentSpeedVoltage = ADC_Read_avg(15);
    speedVoltage = ADC_Read_avg(15);
    currentSpeedVoltage = adc_multiplier_speed * speedMultiplier * currentSpeedVoltage;
    eeprom_distance = distance_kilometers;

    // Adjust the current speed voltage if the difference is less than 7
    currentSpeedVoltage = (calculate_abs(currentSpeedVoltage - initialSpeedVoltage) >= 7) ? voltageStepFunction(currentSpeedVoltage) : initialSpeedVoltage;
    initialSpeedVoltage = currentSpeedVoltage;


    // Calculate the current speed based on the voltage
    currentSpeed = (currentSpeedVoltage >= 300) ? maxSpeed : (currentSpeedVoltage > 30) ? (currentSpeedVoltage - 30) * maxSpeedMultiplier : 0;

    // Distance calculations
    distance_meters += distanceMultiplier * (currentSpeed + initialSpeed) * 13.9; // -- (500/18)/2 = 13.9 
    // converting speed in km/hrs to m/s
    initialSpeed = currentSpeed;
}

void speedDisplay()
{
    tempCurrentSpeed = (((0.4)*tempCurrentSpeed) + (0.6*currentSpeed));
    timerCountSpeed +=1;
    if (timerCountSpeed==8)
    {
        timerCountSpeed = 0;
        currentSpeedDisplay = tempCurrentSpeed;
    }
}

void batteryMapping(int voltageType, int isMovingBin)
{
    // int offset = (voltageType == 60) ? 125 : 0; // Offset for 60V calculations
    int offset = 2; // Offset for battery Level Corrections
    int baseThreshold[4];

    // Calculate thresholds with common offset and moving adjustments
    if(RB6==0){
        if(voltageType == 60){
            baseThreshold[0] = 632;
            baseThreshold[1] = 625;
            baseThreshold[2] = 615;
            baseThreshold[3] = 600;
        }
        else{
            baseThreshold[0] = 512;
            baseThreshold[1] = 505;
            baseThreshold[2] = 495;
            baseThreshold[3] = 480;
        }
    }
    else{
        if(voltageType == 60){
            baseThreshold[0] = 585;
            baseThreshold[1] = 565;
            baseThreshold[2] = 545;
            baseThreshold[3] = 535;
        }
        else{
            baseThreshold[0] = 463;
            baseThreshold[1] = 443;
            baseThreshold[2] = 423;
            baseThreshold[3] = 413;
        }
    }
    
    // int threshold[4];
    
    for (int i = 0; i < 4; i++) {
        baseThreshold[i] = baseThreshold[i] - offset;
    }

    // Map battery level based on thresholds
    if (currentBatteryThreshold >= baseThreshold[0])
        currentBatteryLevel = 4;
    else if (currentBatteryThreshold >= baseThreshold[1])
        currentBatteryLevel = 3;
    else if (currentBatteryThreshold >= baseThreshold[2])
        currentBatteryLevel = 2;
    else if (currentBatteryThreshold >= baseThreshold[3])
        currentBatteryLevel = 1;
    else
        currentBatteryLevel = 0;

    // Apply hysteresis for battery level adjustments
    for (int i = 0; i < 4; i++) {
        if (currentBatteryThreshold >= baseThreshold[i] + HYSTERESIS_BUFFER) {
            currentBatteryLevel = 4 - i;
            break;
        }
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
    currentBatteryInstant = adc_multiplier * batteryMultiplier * ADC_Read_avg(9);

    if (warmUpCounter < WARM_UP_PERIOD) {
        // Neglect the first WARM_UP_PERIOD readings during warm-up
        warmUpCounter++;
    } 
    else if (warmUpCounter == WARM_UP_PERIOD) {
        // Establish baseline after warm-up
        warmUpCounter++;
        // emaBatteryMoving = currentBatteryInstant;
        // emaBatteryStill = currentBatteryInstant;
        emaBattery = currentBatteryInstant;
        currentBattery = currentBatteryThreshold = emaBattery;

        // Initial battery level setup based on speed and battery mapping
        batteryMapping((RB2 ==0) ? 60 : 48, (speedVoltage > speedVoltageThreshold) ? 1 : 0);

        initialBatteryLevel = currentBatteryLevel;
        batteryLevel = currentBatteryLevel;
        currentBattery = emaBattery;  // Use EMA value instead of the instantaneous value
    } 
    else {
        emaBattery = EMA_ALPHA * currentBatteryInstant + (1 - EMA_ALPHA) * emaBattery;
        if(batterySampling == batterySamplingDelayStill){
            currentBatteryThreshold = emaBattery;
            batterySampling = 0;
            batteryMapping((RB2 ==0) ? 60 : 48, 0);
        
        updateBatteryLevels();
        currentBattery = emaBattery;  // Use EMA value instead of the instantaneous value
        } else {
            // if (speedVoltage < speedVoltageThreshold) {
            //     batterySamplingStill++;
            //     currentBattery = emaBattery;  // Use EMA value instead of the instantaneous value
            // } else {
            //     batterySamplingMoving++;
            // }
            batterySampling++;
            currentBattery = emaBattery;  // Use EMA value instead of the instantaneous value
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
        Memory_Write(eepromAddress + memoryAddressInitial, 2);
    }

    isSecond--;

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
        isFirst++;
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
    if (distance_meters > 100000) // Check if distance exceeds 1km
    {
        distance_kilometers = distance_meters / 100000; // Calculate the number of kilometers
        distance_meters %= 100000; // Use modulus to get the remaining meters

        distance_kilometers += eeprom_distance; // Add the new kilometers to the stored value
        eeprom_distance_write(distance_kilometers, eeprom_distance); // Write the updated value to EEPROM

        // Update distance_meters with the new distance covered
        distance_meters += distanceMultiplier * (currentSpeed + initialSpeed) * 13.9; // Convert speed to m/s and update distance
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

        float batteryZero = ADC_Read_avg(9) * adc_multiplier;
        batteryMultiplier = (int)(502 / batteryZero);

        // Write adjusted batteryMultiplier to memory
        Memory_Write(eepromAddress + batteryMultiplierAddress, batteryMultiplier - 300);
        // Memory_Write(eepromAddress,0);
        // Memory_Write(eepromAddress+1,0);
        // Memory_Write(eepromAddress+2,0);
    }
    else
    {
        batteryMultiplier += 300; // Adjust the read batteryMultiplier value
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
    isSecond = (char)Memory_Read (memoryAddressInitial+eepromAddress);
	distance_kilometers = eeprom_distance;
    currentBattery = ADC_Read_avg(9);
    currentBattery = adc_multiplier * batteryMultiplier * currentBattery;
    currentBatteryThreshold =  currentBattery;	

    while(1)
    {
        asm("nop");
    }
}

