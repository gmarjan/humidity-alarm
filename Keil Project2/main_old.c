#include "stm32f10x.h"
#include <math.h>

// !!system clock value is 8 MHz, to make it equal to 8 MHz system files was commented in system_stm32f10x.c  /* #define SYSCLK_FREQ_72MHz  72000000 */



#define ADC_MAX  4095.0f      // 12-bit resolution

#define R1_RESISTOR 9.64f //10.0f     // ~10 kOhm fixed resistor - arm from HR202 divider ALWAYS MEASURE THIS VALUE!!
																				// Also ALWAYS MEASURE EXCITATION VOLTAGE at PA0!!!
#define T0 	298.15f		// ambient temperature in Kelvin (25 C)
#define B_CONSTANT 	3380.0f		// for NCP03XH103 NTC 10 kOhm, B-constant is 3380 K from datasheet
#define R20_RESISTOR 10.0f     // 10k fixed resistor arm for NTC resistor at 25C (ambient temperature) - R20

#define HUMID_THRESH 70.0f


#define DISPLAY_ON_MS 5000U          // 5 seconds in milliseconds for display ON time after button was pressed
#define ALARM_TIMEOUT_MS 60000U     // 1 minute in milliseconds


uint32_t my_clock;

uint8_t alarm_muted = 0;  // 1 = alarm muted by button
uint8_t display_mode = 0;   // 0 = humidity, 1 = temperature
uint8_t alarm_active = 0;           // 1 = alarm has been armed this cycle
volatile uint32_t alarm_timer = 0;  // counts down in TIM2 ISR, ms ticks

volatile uint16_t ADCdataH, ADCdataT;

volatile uint8_t  adc_step = 0; // 0 = Humidity, 1 = Temperature

/* * HR202L Resistance Matrix (kOhms)
 * Rows: 20% to 90% RH (Step 5%)
 * Cols: 10, 15, 20, 25, 30, 35, 40, 45, 50  C (Step 5 C)
 */
const float hr202l_table[15][9] = {
//   10C,   15C,   20C,   25C,   30C,   35C,   40C,   45C,   50C   only 10C to 50C as in flat temperature never exceed these thresholds
    {0,     10000, 6700,  5000,  3900,  3000,  2400,  1750,  1450}, // 20%
    {7000,  5000,  3400,  2600,  1900,  1500,  1100,  880,   700},  // 25%
    {3200,  2300,  1750,  1300,  970,   740,   570,   420,   340},  // 30%
    {1500,  1100,  850,   630,   460,   380,   280,   210,   170},  // 35%
    {750,   540,   420,   310,   235,   190,   140,   110,   88},   // 40%
    {380,   280,   210,   160,   125,   100,   78,    64,    50},   // 45%
    {200,   150,   115,   87,    69,    56,    45,    38,    31},   // 50%
    {110,   84,    64,    49,    39,    33,    27,    24,    19.5}, // 55%
    {62,    50,    39,    31,    25,    20,    17.5,  15,    13},   // 60%
    {37,    30,    24,    19.5,  16,    13,    11.5,  10,    8.6},  // 65%
    {24,    19,    15.5,  13,    10.5,  9.0,   8.0,   7.0,   6.0},  // 70%
    {15,    12,    10,    8.4,   7.2,   6.2,   5.6,   4.9,   4.2},  // 75%
    {10,    8,     7,     5.7,   5.0,   4.3,   3.9,   3.4,   3.0},  // 80%
    {6.8,   5.5,   4.8,   4.0,   3.5,   3.1,   2.8,   2.4,   2.1},  // 85%
    {4.7,   4.0,   3.3,   2.8,   2.5,   2.2,   2.0,   1.8,   1.55}  // 90%
};

// The 15 Humidity Percentages (Rows) in hr202l_table matrix
const float H_Axis[15] = {20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0};

// The 9 Temperatures (Columns) in hr202l_table matrix
const float T_Axis[9] = {10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0};

/* Display ON, alarm OFF button variables*/
uint8_t button_state = 1; // button is pressed = 1, no - 0
uint32_t button_count = 0;  // count time during which button is pressed
uint8_t result = 0;			// debouncer result
uint8_t previous_result = 0; 	// debouncer previous result

	/* 7- segment display map:
PB0 - c1
PB1 - e1
PB2 - d1
PB3 - Anode1
PB4 - Anode2
PB5 - d2
PB6 - e2
PB7 - c2
PB8 - g2
PB9 - a2
PB10 - f2
PB11 - b2
PB12 - b1
PB13 - f1
PB14 - a1
PB15 - g1

0 - a, b, c, d, e, f
1 - b, c
2 - a, b, d, e, g
3 - a, b, c, d, g
4- b,c, f, g
5 - a, c,d, f, g
6 - a, c, d, e, f
7 -a, b, c
8 - a, b, c, d, e, f, g
9 - a, b, c, d, f, g
*/
/* * Map for Tens Digit (DIG.1)
 * Segments: a1=PB14, b1=PB12, c1=PB0, d1=PB2, e1=PB1, f1=PB13, g1=PB15
 * Includes Anode power (PB3, PB4) as HIGH (1)
 */

const uint16_t segment_map_tens[10] = { // 16 bits - 16 PB port pins (anodes not included), active LOW, without 
    0x8FF8, // 0: a, b, c, d, e, f
    0xEFFE, // 1: b, c
    0x2FF9, // 2: a, b, d, e, g
    0x2FFA, // 3: a, b, c, d, g
    0x4FFE, // 4: b, c, f, g
    0x1FFA, // 5: a, c, d, f, g
    0x1FF8, // 6: a, c, d, e, f, g
    0xAFFE, // 7: a, b, c
    0x0FF8, // 8: a, b, c, d, e, f, g
    0x0FFA  // 9: a, b, c, d, f, g
};

/* * Map for Units Digit (DIG.2)
 * Segments: a2=PB9, b2=PB11, c2=PB7, d2=PB5, e2=PB6, f2=PB10, g2=PB8
 */
const uint16_t segment_map_units[10] = { // 16 bits - 16 PB port pins (anodes not included), active LOW, 
    0xF11F, // 0: a, b, c, d, e, f
    0xF77F, // 1: b, c
    0xF49F, // 2: a, b, d, e, g
    0xF45F, // 3: a, b, c, d, g
    0xF27F, // 4: b, c, f, g
    0xF85F, // 5: a, c, d, f, g
    0xF81F, // 6: a, c, d, e, f, g
    0xF57F, // 7: a, b, c
    0xF01F, // 8: a, b, c, d, e, f, g
    0xF05F  // 9: a, b, c, d, f, g
};
volatile uint32_t display_timer = 0;  // counts down in ms, display ON when > 0
float last_displayed_humidity = -1.0f; // for hysteresis of display


void PORTA_Init(void);
void PORTB_Init(void);
void ADC_Init(void);
void TIM2_Init(void);
void TIM3_Init(void);
float calculate_RH(uint16_t raw_adc);
float calculate_NTC(uint16_t adc_val);
float linear_interpolation(float T_fact, float T1, float T2, float R1, float R2);
float get_Temperature_Celsius(float r_ntc);
float get_Final_RH(float T_fact, float RH_fact);
uint8_t debouncer (uint8_t button_state);
void update_static_digits(uint8_t value);

int main(void){
	/* check my clock*/
	SystemCoreClockUpdate();     // Update the global variable
  my_clock = SystemCoreClock;  // This should be equal to 8000000

	PORTA_Init();
	PORTB_Init();
	ADC_Init();
	TIM2_Init();
	TIM3_Init();
		while(1){
		
			float RH_fact = calculate_RH(ADCdataH);
			float RT_fact = calculate_NTC(ADCdataT);	
			float T_fact = get_Temperature_Celsius(RT_fact);		
			
			float current_humidity = get_Final_RH(T_fact, RH_fact);
			
			button_state = (GPIOA->IDR & GPIO_IDR_IDR7)? 0:1 ;  // 1 if button pressed and 0 if not
			result = debouncer (button_state); 									// 0 - button definitely pressed, 1 - button definitely released

			//release detection
			if (previous_result == 0 && result == 1){
				if (display_timer == 0){
					display_mode = 0; // Display was OFF — first press always starts with humidity
					last_displayed_humidity = -1.0f; // force immediate redraw
				}
				else{
										// Display was ON — toggle mode, reset timer
					display_mode ^= 1;                 // 0?1, 1?0
					last_displayed_humidity = -1.0f;   // force redraw if switching back to humidity
				}
				display_timer = DISPLAY_ON_MS; // start 5 s countdown after button was pressed, to save energy

				if (current_humidity >  HUMID_THRESH) {     //  only mute if alarm is actually sounding
					alarm_muted = 1;
					TIM3->CR1 &= ~TIM_CR1_CEN;     //  stop buzzer immediately
					GPIOA->CRL &= ~GPIO_CRL_CNF6_1;     // CNF6: 10 (AF PP) -> 00 (GP PP)
					GPIOA->BRR = GPIO_BRR_BR6;     //  force PA6 low immediately
				}
			}
				
			previous_result = result;   // save current state
			
			if (display_timer > 0){
				if (display_mode == 0){
						// --- Humidity display ---
						if (current_humidity == -1.0f){    // Sensor hardware error   ADC reading out of valid range	
								update_static_digits(0);        // Show "00" to indicate bad sensor connection (not a valid reading)
								last_displayed_humidity = -1.0f;  // reset hysteresis tracker to force display update when sensor recovers
						} else {
												// Only update display if reading changed by more than 1% (hysteresis),  fabsf() remove sign from float values 
								if (fabsf(current_humidity - last_displayed_humidity) >= 1.5f || last_displayed_humidity < 0){ //Only refresh the display if:
																																																					// a) reading has changed by >= 1.5% from last displayed value, OR
																																																					// b) last_displayed_humidity < 0 meaning first reading after startup
									last_displayed_humidity = current_humidity;  							// Save current reading as the new reference point for hysteresis
									update_static_digits((uint8_t)current_humidity); 					// Update the 7-segment display with the new humidity value
								}
						}
				}
			else {
					// --- Temperature display ---
					if (T_fact <= -99.0f){
						update_static_digits(0);        // NTC sensor error — show "00"
					}
					else {
						uint8_t t_display = (T_fact < 0.0f) ? 0 : (uint8_t)T_fact;
						update_static_digits(t_display);
					}
				}
			}					
			else{
				GPIOB->ODR = 0xFFFF;   // blank   all cathodes HIGH, no current flows
			}						
						// alarm logic
			if (current_humidity > HUMID_THRESH) {
				if (alarm_muted == 0) { // only sound if not muted
						if (!alarm_active) {                 // first entry — arm the timer once
								alarm_timer = ALARM_TIMEOUT_MS;
								alarm_active = 1;
						}
						if (alarm_timer > 0) {               // still within 1 minute — sound buzzer
								GPIOA->CRL |= GPIO_CRL_CNF6_1;  // CNF6 back to 10: AF push-pull
								TIM3->CR1 |= TIM_CR1_CEN;    // start timer 3
						}
						else {                             // timeout reached — shut off silently
								TIM3->CR1 &= ~TIM_CR1_CEN;
								GPIOA->CRL &= ~GPIO_CRL_CNF6_1;
								GPIOA->BRR = GPIO_BRR_BR6;
						}
					}
			}
			else{			
				TIM3->CR1 &= ~TIM_CR1_CEN;  // stop timer 3 (PWM)	   
				GPIOA->CRL &= ~GPIO_CRL_CNF6_1;     // CNF6: AF PP -> GP PP, so BRR can control it
				GPIOA->BRR = GPIO_BRR_BR6;  // Force PA6 Low   ensures Q3 OFF
				alarm_muted = 0;            // auto-clear mute when humidity drops
				alarm_timer = 0;
				alarm_active = 0;    // reset so next alarm cycle arms fresh
			}
	}	
}
void PORTA_Init(void){			// ADC1 input pin, PWM output pins for timer 0, 2, and 6
	RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;		// Enable the clock of port A of the GPIO
	RCC->APB2ENR |= RCC_APB2ENR_AFIOEN;		// Alternate Function I/O clock enable only for STM32F1 (Cortex-M3)
	
	/*set pin 1 as "00: Input mode" and "00: analog" for ADC input*/
	GPIOA->CRL &= ~GPIO_CRL_MODE1;
	GPIOA->CRL &= ~GPIO_CRL_CNF1;
	
	/*set pin 3 as "00: Input mode" and "00: analog" for ADC input*/
	GPIOA->CRL &= ~GPIO_CRL_MODE3;
	GPIOA->CRL &= ~GPIO_CRL_CNF3;
	
		/*set pin 0 as "10: Output mode, max speed 2 MHz" for humidity sensor PWM IN*/
	GPIOA->CRL &= ~GPIO_CRL_MODE0_0;		// set OUT mode
	GPIOA->CRL |= GPIO_CRL_MODE0_1;
		
			/*set pin 2 as "10: Output mode, max speed 2 MHz" for humidity sensor inverted PWM IN*/
	GPIOA->CRL &= ~GPIO_CRL_MODE2_0;		// set OUT mode
	GPIOA->CRL |= GPIO_CRL_MODE2_1;
	
			/*set pin 6 as AF push-pull output for TIM3 CH1 - 4kHz piezo PWM*/
	GPIOA->CRL &= ~GPIO_CRL_MODE6_0;		// set OUT mode
	GPIOA->CRL |= GPIO_CRL_MODE6_1;
		
				/*set pin 7 as "10: Input with pull-up / pull-down */
	GPIOA->CRL &= ~GPIO_CRL_MODE7; // set PA7 register to 00: Input mode (reset state)
	GPIOA->CRL &= ~GPIO_CRL_CNF7; // clear register
	GPIOA->CRL |= GPIO_CRL_CNF7_1; // Input with pull-up / pull-down
	
	/* Enable the PULL-UP by setting ODR7 to 1 */
/* (If you set this to 0, it would be a pull-down) */
	GPIOA->ODR &= ~GPIO_ODR_ODR7;	// clear register before set value
	GPIOA->ODR |= GPIO_ODR_ODR7;	
	
			//As a timer's out is a pin alternate function set 10: Alternate function output Push-pull
	GPIOA->CRL &= ~GPIO_CRL_CNF0_0;    // pin 0
	GPIOA->CRL |= GPIO_CRL_CNF0_1;
	
	GPIOA->CRL &= ~GPIO_CRL_CNF2_0;     // pin 2
	GPIOA->CRL |= GPIO_CRL_CNF2_1;	
	
	GPIOA->CRL &= ~GPIO_CRL_CNF6_0;     // pin 6
	GPIOA->CRL |= GPIO_CRL_CNF6_1;	
		
	
}
void PORTB_Init(void){			// ADC1 input pin, PWM output pins for timer 0 and 2
		RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;   // enable GPIOB clock
	    
    // Disable JTAG but keep SWD   releases PB3 and PB4 for GPIO use
    AFIO->MAPR |= AFIO_MAPR_SWJ_CFG_JTAGDISABLE;

    // PB0 PB15: output 2 MHz push-pull (CNF=00, MODE=10)
    GPIOB->CRL = 0x22222222;   // PB0 PB7
    GPIOB->CRH = 0x22222222;   // PB8 PB15

    GPIOB->ODR = 0xFFFF;       // all HIGH = display blank (segments off)
}

			///ADC CLK is 8 MHz/2 = 4 MHz as ADCPRE /2 is deafault ADC frequency 00: PCLK2 divided by 2
void ADC_Init(void){
    // 1. Clocks
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN; // Enable ADC1 clock

    // 2. Reset ADC configuration
    ADC1->CR2 = 0; // // full reset of ADC1 for safe start (ST recomendations)

    // 3. ADC power on
    ADC1->CR2 |= ADC_CR2_ADON; // ADC ON
    while (!(ADC1->CR2 & ADC_CR2_ADON)); // Wait until ADC is ON

    // 4. Calibrate ADC (Crucial for HR202L accuracy)	
    ADC1->CR2 |= ADC_CR2_RSTCAL;        // Reset calibration registers
    while (ADC1->CR2 & ADC_CR2_RSTCAL); // Wait for reset to complete

    ADC1->CR2 |= ADC_CR2_CAL;           // Start calibration
    while (ADC1->CR2 & ADC_CR2_CAL);    // Wait until calibration is finished

    // 5. Set conversion sequence bits L[3:0] to 1 conversion */
    ADC1->SQR1 &= ~ADC_SQR1_L; // L = 0000: 1 conversion

    // 6. Sampling time for CH1 (PA1 - Humidity) and CH3 (PA3 - Temperature)
    // ADC clock = 4 MHz; ADC clock period = 250 ns
    //
    // CH1: HR202L humidity divider
    // Rext = 10 kOhm || 10 MOhm ˜ 10 kOhm
    // tau = (RS + Rext) x Cs + (Cp + Cext) x Rext
    //     = (1 kOhm + 10 kOhm) x 8 pF + 5 pF x 10 kOhm
    //     = 138 ns
    // Required acquisition time for 12-bit accuracy:
    // t ˜ 8.31 x tau = 1.146 us
    // Required ADC cycles ˜ 1.146 us / 250 ns = 4.6 cycles
    // Select 7.5 cycles (001).

    ADC1->SMPR2 &= ~(ADC_SMPR2_SMP1 | ADC_SMPR2_SMP3);
    ADC1->SMPR2 |= ADC_SMPR2_SMP1_0; // CH1 = 7.5 cycles

    // CH3: NTC temperature divider
    // Rext = 10 kOhm || 14 kOhm ˜ 5.83 kOhm
    // tau = (RS + Rext) x Cs + (Cp + Cext) x Rext
    //     = (1 kOhm + 5.83 kOhm) x 8 pF + 5 pF x 5.83 kOhm
    //     ˜ 83.8 ns
    // Required acquisition time for 12-bit accuracy:
    // t ˜ 8.31 x tau = 697 ns
    // Required ADC cycles ˜ 697 ns / 250 ns = 2.8 cycles
    // Select 7.5 cycles (001).

    ADC1->SMPR2 |= ADC_SMPR2_SMP3_0; // CH3 = 7.5 cycles

    // 7. Enable EOC interrupt
    ADC1->CR1 |= ADC_CR1_EOCIE;

    // 8. Enable ADC interrupt in NVIC
    NVIC_EnableIRQ(ADC1_2_IRQn);

    // 9. Configure software trigger
    ADC1->CR2 |= ADC_CR2_EXTTRIG; // Enable external trigger
    ADC1->CR2 |= ADC_CR2_EXTSEL_2 |
                 ADC_CR2_EXTSEL_1 |
                 ADC_CR2_EXTSEL_0; // EXTSEL = 111: SWSTART
}



void TIM2_Init (void){
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;  	// timer 2 clock enable
	
				/* set freq = 1kHz for HR202 AC excitation */
	//set prescaler = system clock / HR202 CLK / ARR = 8 MHz / 1000/ 1000 = 8
	TIM2->PSC = 8 - 1;
	TIM2->ARR = 1000 - 1; //  auto reload value
	
	/*PWM channel 1 settings */
			/*set OC1M = 110 - PWM mode 1 (not inverted OUT) for channel 1 */
	TIM2->CCMR1 &= ~TIM_CCMR1_OC1M;	// Clear the all OC1M bits
	TIM2->CCMR1 |= TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1; //set PWM mode 1 on channel 1: OC1M_0 = 0, OC1M_1 = 1, OC1M_2 = 1
	
/* PWM channel 3 settings*/	
			/*set OC3M = 111 - PWM mode 2 (inverted OUT) for channel 3*/
	TIM2->CCMR2 &= ~TIM_CCMR2_OC3M;	// Clear the all OC3M bits
	TIM2->CCMR2 |= TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_0; //set PWM mode 2 on channel 3: OC3M_0 = 1, OC3M_1 = 1, OC3M_2 = 1
	
	// preload value in capture/compare registers
	TIM2->CCR1 = 500;		// initial duty cycle 50% (ARR x 0.5 = 1000 x 0.5 = 500)
	TIM2->CCR3 = 500;		// initial duty cycle 50% (ARR x 0.5 = 1000 x 0.5 = 500)

/* Output Compare channel 2 settings*/		
		// CCR2 defines our "sampling point" (450 ticks = 450 us)
	TIM2->CCR2 = 450; // 
		
// CCMR1: OC2M bits [14:12] should be 000 for Timing mode.
	TIM2->CCMR1 &= ~TIM_CCMR1_OC2M; // clear it

	//  Enable the Capture/Compare interrupt for Channel 2
	TIM2->DIER |= TIM_DIER_CC2IE; 
  // Enable the global TIM2 interrupt in the NVIC
	NVIC_EnableIRQ(TIM2_IRQn);
									
	/* Enable the timer outputs for channels 1 and 3 */
	TIM2->CCER |= TIM_CCER_CC1E; // enable CH1 output
	TIM2->CCER |= TIM_CCER_CC3E; // enable CH3 output
	
	// Capture/Compare output polarity: non-inverted (active high)
	TIM2->CCER &= ~TIM_CCER_CC1P; // CH1 active high
	TIM2->CCER &= ~TIM_CCER_CC3P; // CH3 active high
	
		// enable timer
	TIM2->CR1 |= TIM_CR1_CEN; // start timer 2
}

void TIM2_IRQHandler(void) {

	// Check if the interrupt was caused by the 450 us match (Channel 2)
	if (TIM2->SR & TIM_SR_CC2IF) {
		
		// --- Display countdown timer (1 tick = 1 ms) ---
			if (display_timer > 0) {
					display_timer--;
			}
			if (alarm_timer > 0){
					alarm_timer--; } 
		adc_step = 0;				//force humidity first
			//Channel 1 (ADC12_IN1 from DS) - PA1: Humidity
		ADC1->SQR3 = 1; 		// SQ1 requires binary code of channel number for the  first conversion in sequence. For 1: 00001
			
		ADC1->CR2 |= ADC_CR2_SWSTART; // // start humidity conversion

		TIM2->SR &= ~TIM_SR_CC2IF; // Clear the Timer interrupt flag so it doesn't fire again immediately
	}
}

void ADC1_2_IRQHandler(void) {
	if (ADC1->SR & ADC_SR_EOC) { //sanity check that it was end of conversion that triggered interrupt
		if (adc_step == 0) {
				ADCdataH = ADC1->DR; // humidity raw value saved
				adc_step = 1;        // Next time is Temperature
			//Channel 3 (ADC12_IN3 from DS) - PA3: temperature
				ADC1->SQR3 = 3;             // switch to CH3 (temperature), SQ1 requires binary code of channel number for the  first conversion in sequence. For 3: 00011
			
				ADC1->CR2 |= ADC_CR2_SWSTART; // start temperature conversion
	}
	else {
		ADCdataT = ADC1->DR; // Second conversion (Ch3)
		adc_step = 0;        // Reset for the next TIM2 trigger            
		}
	}
}

void TIM3_Init(void) {
    //  Clock enable
	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

				/* set freq = 4kHz for piezo trasducer PKM13EPYH4000-A0 */
	//set prescaler = system clock / piezo CLK / ARR = 8 MHz / 4000/ 2000 = 1
	TIM3->PSC = 1 - 1;
	TIM3->ARR = 2000 - 1; //  auto reload value

	// 3. PWM Mode 1 on Channel 1: '110'
	TIM3->CCMR1 |= (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1); //set PWM mode 1 on channel 1: OC1M_2 = 1, OC1M_1 = 1, OC1M_0 = 0,

	TIM3->CCR1 = 1000; // 50% Duty Cycle for optimal Charge Pump efficiency

		// Enable Output	
	TIM3->CCER |= TIM_CCER_CC1E; // enable CH1 output		
}
uint8_t debouncer (uint8_t button_state){ // 
		// PA7 HIGH: button not pressed   count up toward confirmed release
	if(button_state == 0){			// PA7 HIGH = button not pressed (pull-up, active low)
		if (button_count < 50){	// 50 iterations x ~1 ms (TIM 2 interrupt period) = 50 ms debounce_threshold
			button_count++;
			return 0;
		} 
		return 1; // PA7 confirmed HIGH   button definitely NOT pressed
	}	
		// PA7 LOW: button pressed   count down toward confirmed press
	else{
		if (button_count > 0){ // // count from 50 to 0 or 50 ms
			button_count--;
			return 1;
		}
		return 0; // PA7 confirmed LOW   button definitely pressed
	}
}

void update_static_digits(uint8_t value) {
	if (value > 99){
		value = 99;  // clamp to display range
	}
	//e.g. 85%
  uint8_t tens = value / 10;   // 85/10 = 8 
  uint8_t units = value % 10;	// 85%10 = 5 

   // Apply segment patterns (anodes not included) and combine them
   uint16_t pattern = segment_map_tens[tens] & segment_map_units[units];
	
    // Force PB3 and PB4 LOW to turn ON both PNP anodes
  pattern &= ~(GPIO_ODR_ODR3 | GPIO_ODR_ODR4);  // clear bits 3 and 4
    
  GPIOB->ODR = pattern;
}
		//Humidity sensor equation from datasheet: RH = R1 * ((Vac / Vout) - 1)
		// R1_RESISTOR should be 10.0f (for 10k) to get result in kOhms
float calculate_RH(uint16_t raw_adc) {
		float V_EXC_MEASURED = 1.376; //V, measured voltage after PA0 divider that is applied to humidity sensor
		float VDD_MEASURED = 3.000f; 	// V, measured VDD voltage
    // As HR202L max excitation voltage is 1.5 V, AC divider is used
    // (1.376 V / 3.0 V) * 4095 - ADC full scale value after divider
	// Define the ratio of Excitation voltage to VDD
    // If 1.376 V is produced by a divider from VDD, this ratio is constant
		const float EXC_RATIO = V_EXC_MEASURED / VDD_MEASURED; // approx 0.46, ALWAYS MEASURE THESE VALUES when turning device on for the first time!!!
	
	// Calculate what the current 'Full Scale' excitation is in ADC counts
    // This effectively makes ADC_EXCITATION move with VDD
    float adc_excitation = EXC_RATIO * ADC_MAX; // 1878
		
    // 1. Check for Hardware/Signal Errors
    // Below 5: Likely disconnected or extremely dry (Infinite Resistance)
    // Above 1868 (adc_excitation - 20): Likely short circuit or condensation (Zero Resistance)
    if (raw_adc < 5 || (float)raw_adc > (adc_excitation - 20)) {
        return -1.0f; // Use -1.0 to represent a "Hardware Error"
    }    
    // The High side Voltage Divider Equation
    // Rh = R_fixed * ((ADC_max / ADC_val) - 1)
    float Rh = R1_RESISTOR * ((adc_excitation / (float)raw_adc) - 1.0f);
    
    return Rh; // Result in kOhms
}
float calculate_NTC(uint16_t adc_val) {
    // 1. Check for Hardware/Signal Errors
    // Below 5: Likely Short Circuit (NTC pin to GND)
    // Above 4090: Likely disconnected
		if (adc_val < 5 || adc_val >= 4090) {
			return -1.0f; // Use -1.0 to represent a "Hardware Error"
	}

    //2. The Voltage Divider Equation
    // Vout = VDD * Rntc/(Rntc + R20) -> Rntc = R20/(VDD/Vout - 1)
    float r_ntc = R20_RESISTOR / ((ADC_MAX / (float)adc_val) - 1.0f);
    
    return r_ntc;
}

	/*thermistor formula from datasheet for NCP18XH103F03RB - R=R0 * expB (1/T-1/T0), hence
		T = (B * T0)/(B + T0 * ln (R/R0))*/

float get_Temperature_Celsius(float r_ntc) {
    // If the resistance was -1.0 (error from our previous function), 
    // we return a very low temperature 
    if (r_ntc <= 0) return -99.0f; 
	
		float temperarure = (B_CONSTANT * T0)/(B_CONSTANT + T0 * logf (r_ntc/R20_RESISTOR));    

    return temperarure - 273.15f;      // Convert to Celsius
}
// A generic linear interpolation function: y = y1 + (x - x1) * (y2 - y1) / (x2 - x1)
float linear_interpolation(float T_fact, float T1, float T2, float R1, float R2) {
    // 1. Calculate the percentage of where x_fact sits between x1 and x2
    float weight = (T_fact - T1) / (T2 - T1); 
    
    // 2. Apply that same weight to the y-axis values
    float y_result = R1 + weight * (R2 - R1);
    
    return y_result;
}

float get_Final_RH(float T_fact, float RH_fact) {
	
	uint8_t t_idx = 0;  // array column's number wich is smaller than measured value 
	uint8_t h_idx = 0;  // array row's number wich is smaller than measured value 	
	
					// Find Temperature Column (t_idx)
		for (int i = 0; i < 8; i++) {
			if (T_fact >= T_Axis[i] && T_fact <= T_Axis[i+1]) {
					t_idx = i; // We found our "Lower" index (e.g., index for 25C)
					break;
			}
		}			
		// Find Resistance Row (h_idx)
		for (int i = 0; i < 14; i++) {
			if (RH_fact <= hr202l_table[i][t_idx] && RH_fact >= hr202l_table[i+1][t_idx]) {
					h_idx = i; // We found our "Lower" index (e.g., index for 40%)  
					break;
			}
		}		
			/* Bilinear Interpolation (The 3-Step Process) */
    
    // Step A: Find resistance at T_fact for the Upper Humidity Row
    float R_at_H_low = linear_interpolation(T_fact, T_Axis[t_idx], T_Axis[t_idx+1], 
                                              hr202l_table[h_idx][t_idx], hr202l_table[h_idx][t_idx+1]);

    // Step B: Find resistance at T_fact for the Lower Humidity Row
    float R_at_H_high = linear_interpolation(T_fact, T_Axis[t_idx], T_Axis[t_idx+1], 
                                               hr202l_table[h_idx+1][t_idx], hr202l_table[h_idx+1][t_idx+1]);

    // Step C: Interpolate to find the exact Humidity %
    // Logic: Result = H_start + (Distance_in_R / Total_R_Span) * H_Step
    // 1. Calculate how far our resistance is into the current "bin"
		float delta_R = RH_fact - R_at_H_low;           // e.g., 200 - 295 = -95

		// 2. Calculate the total resistance width of this humidity step (5% RH width)
		float span_R = R_at_H_high - R_at_H_low;        // e.g., 153 - 295 = -142

		// 3. Calculate the "Interpolation Factor" (a value from 0.0 to 1.0)
		// This tells us exactly what percentage of the way we are between h_idx and h_idx+1
		float interpolation_factor = delta_R / span_R;  // e.g., -95 / -142 = 0.669

		// 4. Calculate the size of the humidity jump (5.0 for our table)
		float h_step_size = H_Axis[h_idx+1] - H_Axis[h_idx]; // 45 - 40 = 5.0

		// 5. Add the fractional humidity to the base humidity
		float final_RH_float = H_Axis[h_idx] + (interpolation_factor * h_step_size);  // e.g 40% + 0.669 * 5 = 43.3%		
		
    // --- ROUNDING USING C MATH LIBRARY ---
    // roundf() rounds to the nearest integer (e.g., 43.6 -> 44.0)
    // then we cast to (uint8_t) to convert the float to a byte for the display
    float rounded_RH = roundf(final_RH_float);

    return rounded_RH;
}