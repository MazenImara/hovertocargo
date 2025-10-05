#include <stdio.h>
#include <stdlib.h> // for abs()
#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "util.h"
#include "BLDC_controller.h" /* BLDC's header file */
#include "rtwtypes.h"
#include "comms.h"
#include "power.h"

//------------------------------------------------------------------------
// Global variables set externally
//------------------------------------------------------------------------
extern TIM_HandleTypeDef htim_left;
extern TIM_HandleTypeDef htim_right;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern volatile adc_buf_t adc_buffer;

extern USART_HandleTypeDef husart3;

volatile uint8_t uart_buf[200];

// Matlab defines - from auto-code generation
//---------------
extern P rtP_Left;     /* Block parameters (auto storage) */
extern P rtP_Right;    /* Block parameters (auto storage) */
extern ExtY rtY_Left;  /* External outputs */
extern ExtY rtY_Right; /* External outputs */
extern ExtU rtU_Left;  /* External inputs */
extern ExtU rtU_Right; /* External inputs */
//---------------

extern uint8_t inIdx; // input index used for dual-inputs
extern uint8_t inIdx_prev;
extern InputStruct input1[]; // input structure
extern InputStruct input2[]; // input structure

extern int16_t speedAvg;                // Average measured speed
extern int16_t speedAvgAbs;             // Average measured speed in absolute
extern volatile uint32_t timeoutCntGen; // Timeout counter for the General timeout (PPM, PWM, Nunchuk)
extern volatile uint8_t timeoutFlgGen;  // Timeout Flag for the General timeout (PPM, PWM, Nunchuk)
extern uint8_t timeoutFlgADC;           // Timeout Flag for for ADC Protection: 0 = OK, 1 = Problem detected (line disconnected or wrong ADC data)
extern uint8_t timeoutFlgSerial;        // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)

extern volatile int pwml; // global variable for pwm left. -1000 to 1000
extern volatile int pwmr; // global variable for pwm right. -1000 to 1000

extern uint8_t enable; // global variable for motor enable

extern int16_t batVoltage; // global variable for battery voltage

//------------------------------------------------------------------------
// Global variables set here in main.c
//------------------------------------------------------------------------
uint8_t backwardDrive;
extern volatile uint32_t buzzerTimer;
volatile uint32_t main_loop_counter;
int16_t batVoltageCalib;  // global variable for calibrated battery voltage
int16_t board_temp_deg_c; // global variable for calibrated temperature in degrees Celsius
int16_t left_dc_curr;     // global variable for Left DC Link current
int16_t right_dc_curr;    // global variable for Right DC Link current
int16_t dc_curr;          // global variable for Total DC Link current
int16_t cmdL;             // global variable for Left Command
int16_t cmdR;             // global variable for Right Command

//------------------------------------------------------------------------
// Local variables
//------------------------------------------------------------------------

static int16_t speed; // local variable for speed. -1000 to 1000

static uint32_t buzzerTimer_prev = 0;
static uint32_t inactivity_timeout_counter;
static MultipleTap MultipleTapBrake; // define multiple tap functionality for the Brake pedal

static uint16_t rate = RATE; // Adjustable rate to support multiple drive modes on startup

#ifdef MULTI_MODE_DRIVE
static uint8_t drive_mode;
static uint16_t max_speed;
#endif

int main(void)
{

  HAL_Init();
  __HAL_RCC_AFIO_CLK_ENABLE();
  HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
  /* System interrupt init*/
  /* MemoryManagement_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(MemoryManagement_IRQn, 0, 0);
  /* BusFault_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(BusFault_IRQn, 0, 0);
  /* UsageFault_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(UsageFault_IRQn, 0, 0);
  /* SVCall_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SVCall_IRQn, 0, 0);
  /* DebugMonitor_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DebugMonitor_IRQn, 0, 0);
  /* PendSV_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(PendSV_IRQn, 0, 0);
  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

  SystemClock_Config();

  __HAL_RCC_DMA1_CLK_DISABLE();
  MX_GPIO_Init();
  MX_TIM_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  BLDC_Init(); // BLDC Controller Init
  MX_USART3_Init();

  HAL_GPIO_WritePin(SELF_HOLD_PORT, SELF_HOLD_PIN, GPIO_PIN_SET); // Activate Latch
  Input_Lim_Init();                                               // Input Limitations Init
  Input_Init();                                                   // Input Init

  HAL_ADC_Start(&hadc1);
  HAL_ADC_Start(&hadc2);

  powerOn();

  printf("***************** \r\n  \r\n \r\n \r\n");
  printf("start main loop \r\n  \r\n \r\n \r\n");
  while (1)
  {
    HAL_Delay(100);
    /*
        printf("dcr: %d \r\n", adc_buffer.dcr);
        printf("dcl: %d \r\n", adc_buffer.dcl);
        printf("rlA: %d \r\n", adc_buffer.rlA);
        printf("rlB: %d \r\n", adc_buffer.rlB);
        printf("rrB: %d \r\n", adc_buffer.rrB);
        printf("rrC: %d \r\n", adc_buffer.rrC);
        printf("batt1: %d \r\n", adc_buffer.batt1);
        printf("breakPadel: %d \r\n", adc_buffer.breakPadel);
        printf("temp: %d \r\n", adc_buffer.temp);
        printf("throttle: %d \r\n", adc_buffer.throttle);
         */

    printf("breakPadel: %d \r\n", adc_buffer.breakPadel);
    printf("throttle: %d \r\n", adc_buffer.throttle);

    poweroffPressCheck();
  }
}
