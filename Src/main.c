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

//------------------------------------------------------------------------
// Global variables set externally
//------------------------------------------------------------------------
extern TIM_HandleTypeDef htim_left;
extern TIM_HandleTypeDef htim_right;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern volatile adc_buf_t adc_buffer;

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



extern uint8_t enable; // global variable for motor enable

extern int16_t batVoltage; // global variable for battery voltage

//------------------------------------------------------------------------
// Global variables set here in main.c
//------------------------------------------------------------------------
uint8_t backwardDrive;
extern volatile uint32_t buzzerTimer;
volatile uint32_t main_loop_counter;



int16_t cmdL;            // global variable for Left Command
int16_t cmdR;            // global variable for Right Command

//------------------------------------------------------------------------
// Local variables
//------------------------------------------------------------------------
uint32_t printCounter = 0;
extern int16_t speed; // local variable for speed. -1000 to 1000

static uint32_t buzzerTimer_prev = 0;
uint32_t inactivity_timeout_counter;
MultipleTap MultipleTapBrake; // define multiple tap functionality for the Brake pedal

static uint16_t rate = RATE; // Adjustable rate to support multiple drive modes on startup

static uint8_t drive_mode;
static uint16_t max_speed;

extern int16_t  steer;                // local variable for steering. -1000 to 1000

extern int32_t  steerFixdt;           // local fixed-point variable for steering low-pass filter
extern int32_t  speedFixdt;           // local fixed-point variable for speed low-pass filter
extern uint16_t speedBlend;  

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
  setSpeedMood();

  while (1)
  {
    printCounter++;
    if (printCounter > 1000000)
    {
      printCounter = 0;
      printf("throttle : %d \r\n", adc_buffer.throttle);
      printf("breakPadel : %d \r\n", adc_buffer.breakPadel);

      printf("rtY_Left.z_errCode: %d \r\n", rtY_Left.z_errCode);
      printf("rtY_Right.z_errCode : %d\r\n", rtY_Right.z_errCode);

      testMode();
    }

    if (buzzerTimer - buzzerTimer_prev > 16 * DELAY_IN_MAIN_LOOP)
    { // 1 ms = 16 ticks buzzerTimer

      readCommand();
      calcAvgSpeed();

      enableMotor();

      calculateSpeedBlend();


      #ifdef STANDSTILL_HOLD_ENABLE
        standstillHold();                                           // Apply Standstill Hold functionality. Only available and makes sense for VOLTAGE or TORQUE Mode
      #endif



      if (speedAvgAbs < 60) {                                     // Check if Hovercar is physically close to standstill to enable Double tap detection on Brake pedal for Reverse functionality
        multipleTapDet(input1[inIdx].cmd, HAL_GetTick(), &MultipleTapBrake); // Brake pedal in this case is "input1" variable
      }

      avoidDoublePadelDriving();

      #ifdef ELECTRIC_BRAKE_ENABLE
        electricBrake(speedBlend, MultipleTapBrake.b_multipleTap);  // Apply Electric Brake. Only available and makes sense for TORQUE Mode
      #endif   
      
      avoidReverseDrivingByBrakePedal();

      lowPassFilter();

      checkMaxSpeed();

      setDrinvingDirection();

      // ####### MIXER #######
      mixerFcn(speed << 4, steer << 4, &cmdR, &cmdL);   // This function implements the equations above

      setOutputs();

      calibrateTemperature();

      calbirateVoltageAndCurrnet();

      isPowerBtnPressed();
      isTemperatureSafe();
      isError();
      isUnactivity();

      // set timers
      inactivity_timeout_counter++;
      inIdx_prev = inIdx;
      buzzerTimer_prev = buzzerTimer;
      main_loop_counter++;
    }
  }
}
