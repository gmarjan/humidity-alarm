#include "stm32f10x.h"
#include <math.h>

// !!system clock value is 8 MHz, to make it equal to 8 MHz system files was commented in system_stm32f10x.c  /* #define SYSCLK_FREQ_72MHz  72000000 */
// LP - Low-power consumption strategy. We use Sleep mode for 3 s at startup, Stop mode for 60 s, and a 10 ms measurement window.

#define ADC_MAX  4095.0f      // 12-bit resolution
						
/* For high accuracy 1% resistors must be used*/						
#define R1_K    10.0f     // measured
#define R21_K   1.182f 		// measured, should be 1.2, used ±5% resistors
#define R22_K   1.187f    // measured, should be 1.2, used ±5% resistors
#define R23_K   0.992f    // measured, should be 1, used ±5% resistors
#define R24_K   0.991f    // measured, should be 1, used ±5% resistors
#define R_LOW_K (R1_K + (R21_K * R23_K) / (R21_K + R23_K))   // 10.539 kOhm
#define R_SRC_K ((R22_K * R24_K) / (R22_K + R24_K))          // 0.540 kOhm
																				
																				
#define T0 	298.15f		// ambient temperature in Kelvin (25 C)
#define B_CONSTANT 	3380.0f		// for NCP03XH103 NTC 10 kOhm, B-constant is 3380 K from datasheet
#define R20_RESISTOR 10.0f     // 10k fixed resistor arm for NTC resistor at 25C (ambient temperature) - R20

#define HUMID_THRESH 65.0f


#define DISPLAY_ON_MS 5000U          // 5 seconds in milliseconds for display ON time after button was pressed
#define ALARM_TIMEOUT_MS 60000U     // 1 minute in milliseconds
/* ===================== [LP] LOW-POWER ADDITIONS - configuration ===================== */
#define MEASURE_PERIOD_S        60U     // [LP] measurement interval in STOP mode, s (RTC on LSI 30-60 kHz)
#define LSI_HZ               40000U  // [LP] nominal LSI frequency (for RTC)
#define MEASURE_BURST_MS        10U     // [LP] we measure only 10 ms after wake-up (10 x 1 kHz periods, ADC values settle before use)
#define STARTUP_AWAKE_MS     3000U   // [LP] stay awake 3 s after reset -> time window to connect debugger (SWD is lost in STOP)
#define BEEP_PERIOD_MS       1000U   // [LP] buzzer beep period (to save power)
#define BEEP_ON_MS           300U    // [LP] buzzer ON time inside period (30 % energy); set equal to BEEP_PERIOD_MS for continuous tone
/* ===================================================================================== */

uint32_t my_clock;

uint8_t alarm_muted = 0;  // 1 = alarm muted by button
uint8_t display_mode = 0;   // 0 = humidity, 1 = temperature
uint8_t alarm_active = 0;           // 1 = alarm has been armed this cycle
volatile uint32_t alarm_timer = 0;  // counts down in TIM2 ISR, ms ticks

volatile uint16_t ADCdataH, ADCdataT;

volatile uint8_t  adc_step = 0; // 0 = Humidity, 1 = Temperature
volatile uint8_t  tick_flag = 0;                       // [LP] set every 1 ms in TIM2 ISR, main loop runs once per tick
volatile uint32_t measure_burst_ms = 0;                   // [LP] counts down excitation burst after wake-up
volatile uint32_t stay_awake_ms = STARTUP_AWAKE_MS;    // [LP] counts down startup awake window
volatile uint16_t display_pattern = 0xFFFF;            // [LP] segment pattern, written to GPIOB by TIM2 ISR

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
uint32_t button_count = 50;  // count time during which button is pressed
uint8_t result = 1;			// debouncer result
uint8_t previous_result = 1; 	// debouncer previous result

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
void Unused_Pins_Init(void);      // [LP] unused pins -> analog input (lowest leakage mode)
void RTC_Init(void);              // [LP] RTC on LSI for periodic wake-up from STOP
void RTC_SetAlarm(uint32_t seconds); // [LP] program next RTC alarm
void Button_EXTI_Init(void);      // [LP] PA7 falling edge wakes MCU from STOP
void ADC_PowerUp(void);           // [LP] ADC on + calibration after STOP
void enter_stop_and_wake(void);   // [LP] stop excitation, enter STOP, restart after wake-up

int main(void){
	/* check my clock*/
	SystemCoreClockUpdate();     // Update the global variable
  my_clock = SystemCoreClock;  // This should be equal to 8000000

	PORTA_Init();
	DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP | DBGMCU_CR_DBG_STOP;   // Keep HCLK/FCLK running in STOP mode for debugger (REMOVE after DEBUG)
	PORTB_Init();
	ADC_Init();
	TIM2_Init();
	TIM3_Init();
	Unused_Pins_Init();   // [LP] after PORTB_Init (JTAG disabled -> PA15, PB3, PB4 free)
	RTC_Init();           // [LP]
	Button_EXTI_Init();   // [LP]
		
	while(1){
			/* [LP] SLEEP mode until next 1 ms TIM2 tick instead of spinning at full speed */
			/* [LP] Loop now runs exactly once per ms -> debouncer 50 iterations = 50 ms as intended */
			while (tick_flag == 0) {
				__WFI();                          // [LP] core stops, TIM2/ADC interrupts wake it - Standard Sleep Mode - SLEEPDEEP bit cleared to 0 (everything works, except core) 
			}
			tick_flag = 0;                      // [LP] Clear the flag to prepare for the next timer tick
			if (measure_burst_ms > 0) {
				continue;                         // [LP] after wake-up wait until excitation and ADC values settle
			}
		
			float RH_fact = calculate_RH(ADCdataH); // kOhm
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

if (alarm_active && alarm_timer > 0) {      // replaces: if (current_humidity > HUMID_THRESH)
    alarm_muted = 1;
    TIM3->CR1 &= ~TIM_CR1_CEN;
    GPIOA->CRL &= ~GPIO_CRL_CNF6_1;
    GPIOA->BRR = GPIO_BRR_BR6;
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
						// [LP] ORIGINAL: if (alarm_timer > 0) {               // still within 1 minute — sound buzzer
						if (alarm_timer > 0 && (alarm_timer % BEEP_PERIOD_MS) < BEEP_ON_MS) {  // [LP] CHANGED: within 1 minute AND in beep ON phase — sound buzzer
								GPIOA->CRL |= GPIO_CRL_CNF6_1;  // CNF6 back to 10: AF push-pull
								TIM3->CR1 |= TIM_CR1_CEN;    // start timer 3
						}
						else {                             // timeout reached — shut off silently  // [LP] also used for beep OFF phase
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
			/* [LP] Nothing needs the CPU -> enter STOP mode (~20 uA) until RTC alarm or button */
			if (display_timer == 0 &&                          // [LP] display OFF
			    (alarm_timer == 0 || alarm_muted == 1) &&      // [LP] buzzer not sounding
			    result == 1 &&                                 // [LP] button confirmed released
			    (GPIOA->IDR & GPIO_IDR_IDR7) &&                // [LP] button not held now
			    stay_awake_ms == 0) {                          // [LP] startup debug 3s window passed
				enter_stop_and_wake();                           // [LP] returns after wake-up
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
		
		/* [LP] PA4: NTC divider supply (R20), LOW = divider OFF */
	GPIOA->CRL &= ~(GPIO_CRL_MODE4 | GPIO_CRL_CNF4);   // [LP] clear
	GPIOA->CRL |= GPIO_CRL_MODE4_1;                    // [LP] 10: output 2 MHz, 00: GP push-pull
	GPIOA->BSRR = GPIO_BSRR_BS4;                        // [LP] HIGH = NTC divider ON while MCU awake		
	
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
	
	GPIOA->BRR = GPIO_BRR_BR0 | GPIO_BRR_BR2 | GPIO_BRR_BR6;   // idle level = LOW
}
void PORTB_Init(void){			// ADC1 input pin, PWM output pins for timer 0 and 2
		RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;   // enable GPIOB clock
	    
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
			if (measure_burst_ms > 0) {
					measure_burst_ms--; }               // [LP] excitation burst countdown
			if (stay_awake_ms > 0) {
					stay_awake_ms--; }               // [LP] startup awake window countdown
			tick_flag = 1;                         // [LP] release main loop for one pass
			if (display_timer > 0) {               // [LP] display is driven here, main only updates display_pattern
					GPIOB->ODR = (display_timer & 1U) ? 0xFFFF : display_pattern; // [LP] 1 ms ON / 1 ms OFF = 500 Hz, 50% duty
			}
		adc_step = 0;				//force humidity first
			//Channel 1 (ADC12_IN1 from DS) - PA1: Humidity
		ADC1->SQR3 = 1; 		// SQ1 requires binary code of channel number for the  first conversion in sequence. For 1: 00001
			
		ADC1->CR2 |= ADC_CR2_SWSTART; // start humidity conversion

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
    
	// [LP] ORIGINAL: GPIOB->ODR = pattern;
	display_pattern = pattern;   // [LP] CHANGED: TIM2 ISR writes pattern to GPIOB (allows dimming)
}
		//Humidity sensor equation from datasheet: RH = R1 * ((Vac / Vout) - 1)
		// R1_RESISTOR should be 10.0f (for 10k) to get result in kOhms
float calculate_RH(uint16_t raw_adc) {
    // As HR202L max excitation voltage is 1.5 V, AC divider is used
    // (1.376 V / 3.0 V) * 4095 - ADC full scale value after divider
	// Define the ratio of Excitation voltage to VDD
    // If 1.376 V is produced by a divider from VDD, this ratio is constant
		const float EXC_RATIO = R24_K / (R22_K + R24_K);   // 0.4550
	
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
    //float Rh = R1_RESISTOR * ((adc_excitation / (float)raw_adc) - 1.0f); - ideal equation
		float Rh = R_LOW_K * ((adc_excitation / (float)raw_adc) - 1.0f) - R_SRC_K;   // kOhm: R1 + R21||R23, and R22||R24
    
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
	// STEP 1: Check whether the humidity sensor measurement is valid
	if (RH_fact < 0.0f) {
		return -1.0f;                                   // sensor error from calculate_RH() -> display shows "00"
	}
	// STEP 2: Limit temperature to the available table range
	if (T_fact < T_Axis[0])
		T_fact = T_Axis[0];         // Use 10°C for temperatures below the table range (also limits the -99°C NTC error)
	if (T_fact > T_Axis[8])
		T_fact = T_Axis[8];					// Use 50°C for temperatures above the table range
	
// STEP 3: Find the two temperature columns surrounding T_fact
	uint8_t t_idx = 0;                                  // temperature column on the cold side of T_fact
	for (int i = 0; i < 8; i++) {
		if (T_fact >= T_Axis[i] && T_fact <= T_Axis[i+1]) {
			t_idx = i;
			break;
		}
	}
	    // STEP 4: Calculate the interpolation coefficient, that allows us to estimate resistance at temperatures between the table's columns

	float w = (T_fact - T_Axis[t_idx]) / (T_Axis[t_idx+1] - T_Axis[t_idx]);   // w represents the relative position of T_fact inside the selected 5 C temperature interval
 
	// STEP 5: Calculate resistance values for all humidity rows at the actual measured temperature       
	float R_row[15];                                    // resistance of every humidity row at T_fact, kOhm
	for (int i = 0; i < 15; i++) {
		R_row[i] = hr202l_table[i][t_idx] + w * (hr202l_table[i][t_idx+1] - hr202l_table[i][t_idx]);
	}
	
// STEP 6: Determine the first valid humidity row
	uint8_t top = (hr202l_table[0][t_idx] > 0.0f) ? 0 : 1;   // the 10 C column has no 20 % value (0)
	
	// STEP 7: Check whether the measured resistance is outside the humidity range covered by the table
        
	if (RH_fact <= R_row[14])  return H_Axis[14];       // wetter than 90 % -> report 90 %
	if (RH_fact >= R_row[top]) return H_Axis[top];      // drier than the table -> report 20 % (25 % at 10 C)

	   // STEP 8: Find the two humidity rows surrounding RH_fact
	uint8_t h_idx = top;                                // humidity row whose resistance is just above RH_fact
	for (int i = top; i < 14; i++) {
		if (RH_fact <= R_row[i] && RH_fact >= R_row[i+1]) {
			h_idx = i;
			break;
		}
	}
	//STEP 9: Calculate the interpolation coefficient for humidity
	float factor = (RH_fact - R_row[h_idx]) / (R_row[h_idx+1] - R_row[h_idx]);   // 0...1 between the two rows
	    
	// STEP 10: Calculate the humidity and round the result
	return roundf(H_Axis[h_idx] + factor * (H_Axis[h_idx+1] - H_Axis[h_idx]));   // rounded to whole %
}
/* ============================================================================================ */
/* [LP] LOW-POWER FUNCTIONS (new)                                                               */
/* ============================================================================================ */

/* [LP] Unused pins as analog input: floating digital inputs draw current in STOP mode */
void Unused_Pins_Init(void){
	GPIOA->CRL &= ~(GPIO_CRL_MODE5 | GPIO_CRL_CNF5);                     // [LP] PA5 analog (PA4 is NTC supply output, not touched)
	GPIOA->CRH &= ~(GPIO_CRH_MODE8  | GPIO_CRH_CNF8  | GPIO_CRH_MODE9  | GPIO_CRH_CNF9  |
	                GPIO_CRH_MODE10 | GPIO_CRH_CNF10 | GPIO_CRH_MODE11 | GPIO_CRH_CNF11 |
	                GPIO_CRH_MODE12 | GPIO_CRH_CNF12 | GPIO_CRH_MODE15 | GPIO_CRH_CNF15); // [LP] PA8-PA12, PA15 analog; PA13/PA14 = SWD untouched

	RCC->APB2ENR |= RCC_APB2ENR_IOPCEN | RCC_APB2ENR_IOPDEN;           // [LP] temporary clocks for port C and D
	AFIO->MAPR = AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_PD01_REMAP;  // [LP] PD0/PD1 (OSC_IN/OUT) as GPIO
	GPIOC->CRH &= ~(GPIO_CRH_MODE13 | GPIO_CRH_CNF13 | GPIO_CRH_MODE14 | GPIO_CRH_CNF14 |
	                GPIO_CRH_MODE15 | GPIO_CRH_CNF15);                   // [LP] PC13-PC15 analog
	GPIOD->CRL &= ~(GPIO_CRL_MODE0 | GPIO_CRL_CNF0 | GPIO_CRL_MODE1 | GPIO_CRL_CNF1); // [LP] PD0, PD1 analog
	RCC->APB2ENR &= ~(RCC_APB2ENR_IOPCEN | RCC_APB2ENR_IOPDEN);        // [LP] configuration is kept, clocks off
}

/* [LP] RTC clocked from LSI (no 32.768 kHz crystal on board). LSI and RTC keep running in STOP mode */
/* [LP] RTC alarm -> EXTI line 17 -> wakes MCU from STOP                                           */
void RTC_Init(void){
	RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;   // [LP] power and backup interface clocks
	PWR->CR |= PWR_CR_DBP;                                    // [LP] enable write access to backup domain

	RCC->CSR |= RCC_CSR_LSION;                                // [LP] LSI ON
	while (!(RCC->CSR & RCC_CSR_LSIRDY));                     // [LP] wait LSI ready

	if ((RCC->BDCR & RCC_BDCR_RTCSEL) != RCC_BDCR_RTCSEL_LSI){ // [LP] RTCSEL can be changed only after backup domain reset
		RCC->BDCR |= RCC_BDCR_BDRST;
		RCC->BDCR &= ~RCC_BDCR_BDRST;
		RCC->BDCR |= RCC_BDCR_RTCSEL_LSI;                       // [LP] RTC clock = LSI
	}
	RCC->BDCR |= RCC_BDCR_RTCEN;                              // [LP] RTC ON

	RTC->CRL &= ~RTC_CRL_RSF;                                 // [LP] synchronize RTC registers with APB1
	while (!(RTC->CRL & RTC_CRL_RSF));
	while (!(RTC->CRL & RTC_CRL_RTOFF));                      // [LP] wait last write finished
	RTC->CRL |= RTC_CRL_CNF;                                  // [LP] enter configuration mode
	RTC->PRLH = 0;
	RTC->PRLL = LSI_HZ - 1;                                   // [LP] 40 kHz / 40000 = 1 s counter tick
	RTC->CNTH = 0;
	RTC->CNTL = 0;
	RTC->CRL &= ~RTC_CRL_CNF;                                 // [LP] exit configuration mode (write starts)
	while (!(RTC->CRL & RTC_CRL_RTOFF));

	RTC->CRL &= ~RTC_CRL_ALRF;                                // [LP] clear alarm flag
	RTC->CRH |= RTC_CRH_ALRIE;                                // [LP] alarm interrupt enable
	while (!(RTC->CRL & RTC_CRL_RTOFF));

	EXTI->IMR  |= EXTI_IMR_MR17;                              // [LP] Unmask internal EXTI line 17 to enable RTC alarm interrupt requests
	EXTI->RTSR |= EXTI_RTSR_TR17;															// [LP] Enable rising-edge detection on EXTI line 17 (RTC alarm event)
	EXTI->PR    = EXTI_PR_PR17;																// [LP] Clear any pending EXTI17 interrupt flag before enabling the interrupt
	NVIC_EnableIRQ(RTCAlarm_IRQn);														// enabling the corresponding interrupt in the NVIC
}

/* [LP] Set RTC alarm to trigger after the specified number of seconds */
void RTC_SetAlarm(uint32_t seconds){
	uint32_t now;
	
	RTC->CRL &= ~RTC_CRL_RSF;                          // [LP] Synchronize RTC registers with the APB1 interface after STOP mode
	while (!(RTC->CRL & RTC_CRL_RSF));
	
		
	now = ((uint32_t)RTC->CNTH << 16) | RTC->CNTL;		// [LP] Read the current 32-bit RTC counter (high and low 16-bit registers).
	now += seconds;  																	// [LP] Calculate the absolute alarm time by adding the requested delay.

	while (!(RTC->CRL & RTC_CRL_RTOFF)); 							// Wait until the previous RTC write operation has completed.
	RTC->CRL |= RTC_CRL_CNF;            							// Enable RTC configuration mode to allow writing to the alarm registers
			
	/* [LP] Write the calculated alarm time into the high and low alarm registers. */
	RTC->ALRH = (uint16_t)(now >> 16);
	RTC->ALRL = (uint16_t)(now & 0xFFFF);
	
	RTC->CRL &= ~RTC_CRL_CNF;  												// Exit RTC configuration mode to apply the new alarm value
	while (!(RTC->CRL & RTC_CRL_RTOFF));  							// Wait until the alarm register write operation is completed
}


void RTCAlarm_IRQHandler(void){
	RTC->CRL &= ~RTC_CRL_ALRF;      // [LP] clear RTC alarm flag
	EXTI->PR = EXTI_PR_PR17;        // [LP] clear EXTI17 pending (write 1)
}

/* [LP] PA7 button: falling edge (press) on EXTI7 wakes MCU, debouncing stays in debouncer() */
void Button_EXTI_Init(void){
	AFIO->EXTICR[1] &= ~AFIO_EXTICR2_EXTI7;   // [LP]  PA7 is set as source input for external interrupt - EXTI7 (RM), EXTICR[4] is array, EXTICR[1] containts	EXTI4–EXTI7
																							//[LP] EXTICR2 contains pins 4,5,6,7 (x= 4 to 7)
	EXTI->FTSR |= EXTI_FTSR_TR7;               // [LP] falling edge triggering
	EXTI->IMR  |= EXTI_IMR_MR7;                // [LP] unmask (Interrupt request from Line 7 is enabled)
	EXTI->PR    = EXTI_PR_PR7;								// [LP] clear any previously pending interrupt flag before enabling the NVIC
	NVIC_EnableIRQ(EXTI9_5_IRQn);							// [LP] enabling the corresponding interrupt in the NVIC (EXTI5–EXTI9 belongs to EXTI9_5_IRQn)
																						// [LP] NVIC_EnableIRQ - CMSIS built-in function
}

void EXTI9_5_IRQHandler(void){
	EXTI->PR = EXTI_PR_PR7;         // [LP] wake-up only, clearing the current pending flag
}

/* [LP] ADC power-up after STOP (ADON 0 -> 1 powers ADC, then recalibrate) */
void ADC_PowerUp(void){
	ADC1->CR2 |= ADC_CR2_ADON;                     // [LP] wake ADC from power-down
	for (volatile uint32_t d = 0; d < 20; d++);    // [LP] Allow ADC to stabilize (tSTAB = 1 us) clocks before calibration
	ADC1->CR2 |= ADC_CR2_RSTCAL;                   // [LP] reset calibration
	while (ADC1->CR2 & ADC_CR2_RSTCAL);						// [LP] Wait for reset to complete
	ADC1->CR2 |= ADC_CR2_CAL;                      // [LP] calibration start
	while (ADC1->CR2 & ADC_CR2_CAL);  						// [LP] Wait until calibration is finished
}

/* [LP] Stop everything that draws current, enter STOP mode, restore after wake-up.                   */
/* [LP] Clock after STOP is HSI 8 MHz = same as system clock here, so no clock restore needed.    */
void enter_stop_and_wake(void){
	/* 1. finish excitation at the end of a full 1 kHz period -> zero DC on HR202L */
	TIM2->SR = (uint16_t)~TIM_SR_UIF;              // [LP] clear old update flag
	while (!(TIM2->SR & TIM_SR_UIF));              // [LP] wait update event = end of period (ADC conversions done at 450 us)
	GPIOA->CRL &= ~(GPIO_CRL_CNF0_1 | GPIO_CRL_CNF2_1); // [LP] PA0/PA2: AF -> GP push-pull, ODR = 0 -> both LOW (stop sinewave generation)
	TIM2->CR1 &= ~TIM_CR1_CEN;                     // [LP] stop timer 2 (no 1 ms interrupt)
	                                               // [LP] both PA0/PA2 LOW -> R22/R24 and R21/R23 draw no current

	/* 2. ADC and NTC divider OFF */
	ADC1->CR2 &= ~ADC_CR2_ADON;                    // [LP] ADC power-down
	GPIOA->BRR = GPIO_BRR_BR4;                     // [LP] NTC divider OFF
	GPIOB->ODR = 0xFFFF;                           // [LP] display blank (already, for safety)

	/* 3. next periodic measurement */
	RTC_SetAlarm(MEASURE_PERIOD_S);                   // [LP]

	/* 4. STOP mode, voltage regulator in low-power mode */
	PWR->CR &= ~PWR_CR_PDDS;                       // [LP] Enter Stop mode (not Standby), content of SRAM and registers is retained
	PWR->CR |= PWR_CR_LPDS;                        // [LP] regulator low-power
	PWR->CR |= PWR_CR_CWUF;                        // [LP] clear old wake-up event flag
	SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;             // [LP] deep sleep = STOP (SCB is from core_cm3.h)
	__WFI();                                       // [LP] MCU stops here until RTC alarm or button - Deep STOP Mode
	
	/*The corresponding interrupt wakes the MCU and continue here, as processor remembers where it was interrupted */
	SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;            // [LP] following __WFI() clear register = normal SLEEP

	/* 5. restarts measurement */
	GPIOA->BSRR = GPIO_BSRR_BS4;                   // [LP] NTC divider ON
	ADC_PowerUp();                                 // [LP]
	adc_step = 0;                                  // [LP]
	TIM2->CNT = 0;                                 // [LP] start with a new full period
	GPIOA->CRL |= GPIO_CRL_CNF0_1 | GPIO_CRL_CNF2_1; // [LP] PA0/PA2 back to AF push-pull (TIM2 CH1/CH3)
	measure_burst_ms = MEASURE_BURST_MS;                 // [LP] main loop waits until values settle
	TIM2->CR1 |= TIM_CR1_CEN;                      // [LP] start timer 2 (excitation + 1 ms tick)
}