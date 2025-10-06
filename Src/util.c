// Includes
#include <stdio.h>
#include <stdlib.h> // for abs()
#include <string.h>
#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "eeprom.h"
#include "util.h"
#include "BLDC_controller.h"
#include "rtwtypes.h"
#include "comms.h"

/* =========================== Variable Definitions =========================== */

//------------------------------------------------------------------------
// Global variables set externally
//------------------------------------------------------------------------
extern volatile adc_buf_t adc_buffer;
extern I2C_HandleTypeDef hi2c2;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

extern int16_t batVoltage;
extern uint8_t backwardDrive;
extern uint8_t buzzerCount;             // global variable for the buzzer counts. can be 1, 2, 3, 4, 5, 6, 7...
extern uint8_t buzzerFreq;              // global variable for the buzzer pitch. can be 1, 2, 3, 4, 5, 6, 7...
extern uint8_t buzzerPattern;           // global variable for the buzzer pattern. can be 1, 2, 3, 4, 5, 6, 7...

extern uint8_t enable;                  // global variable for motor enable


extern volatile uint32_t timeoutCntGen; // global counter for general timeout counter
extern volatile uint8_t  timeoutFlgGen; // global flag for general timeout counter
extern volatile uint32_t main_loop_counter;

extern int16_t cmdL; 
extern int16_t cmdR;
extern MultipleTap MultipleTapBrake;

extern uint32_t inactivity_timeout_counter;

extern volatile int pwml; // global variable for pwm left. -1000 to 1000
extern volatile int pwmr; // global variable for pwm right. -1000 to 1000

//------------------------------------------------------------------------
// Global variables set here in util.c
//------------------------------------------------------------------------
// Matlab defines - from auto-code generation
//---------------
RT_MODEL rtM_Left_;                     /* Real-time model */
RT_MODEL rtM_Right_;                    /* Real-time model */
RT_MODEL *const rtM_Left  = &rtM_Left_;
RT_MODEL *const rtM_Right = &rtM_Right_;

extern P rtP_Left;                      /* Block parameters (auto storage) */
DW       rtDW_Left;                     /* Observable states */
ExtU     rtU_Left;                      /* External inputs */
ExtY     rtY_Left;                      /* External outputs */

P        rtP_Right;                     /* Block parameters (auto storage) */
DW       rtDW_Right;                    /* Observable states */
ExtU     rtU_Right;                     /* External inputs */
ExtY     rtY_Right;                     /* External outputs */
//---------------

uint8_t  inIdx      = 0;
uint8_t  inIdx_prev = 0;
InputStruct input1[INPUTS_NR] = { {0, 0, 0, PRI_INPUT1} };
InputStruct input2[INPUTS_NR] = { {0, 0, 0, PRI_INPUT2} };

int16_t  speedAvg;                      // average measured speed
int16_t  speedAvgAbs;                   // average measured speed in absolute
uint8_t  timeoutFlgADC    = 0;          // Timeout Flag for ADC Protection:    0 = OK, 1 = Problem detected (line disconnected or wrong ADC data)
uint8_t  timeoutFlgSerial = 0;          // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)

uint8_t  ctrlModReqRaw = CTRL_MOD_REQ;
uint8_t  ctrlModReq    = CTRL_MOD_REQ;  // Final control mode request 


uint16_t VirtAddVarTab[NB_OF_VAR] = {1000};       // Dummy virtual address to avoid warnings


//------------------------------------------------------------------------
// Local variables
//------------------------------------------------------------------------
static int16_t INPUT_MAX;             // [-] Input target maximum limitation
static int16_t INPUT_MIN;             // [-] Input target minimum limitation

static uint8_t  cur_spd_valid  = 0;
static uint8_t  inp_cal_valid  = 0;

static uint8_t drive_mode;
static uint16_t rate = RATE;
static uint16_t max_speed;


static uint16_t timeoutCntADC = ADC_PROTECT_TIMEOUT;  // Timeout counter for ADC Protection

static int32_t  steerFixdt;           // local fixed-point variable for steering low-pass filter
static int32_t  speedFixdt;           // local fixed-point variable for speed low-pass filter
static int16_t speed; // local variable for speed. -1000 to 1000
static int16_t  steer;                // local variable for steering. -1000 to 1000
int16_t board_temp_deg_c;     // global variable for calibrated temperature in degrees Celsius
static int16_t  steerRateFixdt;       // local fixed-point variable for steering rate limiter
static int16_t  speedRateFixdt;       // local fixed-point variable for speed rate limiter
int16_t batVoltageCalib; // global variable for calibrated battery voltage
int16_t left_dc_curr;    // global variable for Left DC Link current
int16_t right_dc_curr;   // global variable for Right DC Link current
int16_t dc_curr;         // global variable for Total DC Link current

uint16_t speedBlend;  
 
/* =========================== Initialization Functions =========================== */

void BLDC_Init(void) {
  /* Set BLDC controller parameters */ 
  rtP_Left.b_angleMeasEna       = 0;            // Motor angle input: 0 = estimated angle, 1 = measured angle (e.g. if encoder is available)
  rtP_Left.z_selPhaCurMeasABC   = 0;            // Left motor measured current phases {Green, Blue} = {iA, iB} -> do NOT change
  rtP_Left.z_ctrlTypSel         = CTRL_TYP_SEL;
  rtP_Left.b_diagEna            = DIAG_ENA;
  rtP_Left.i_max                = (I_MOT_MAX * A2BIT_CONV) << 4;        // fixdt(1,16,4)
  rtP_Left.n_max                = N_MOT_MAX << 4;                       // fixdt(1,16,4)
  rtP_Left.b_fieldWeakEna       = FIELD_WEAK_ENA; 
  rtP_Left.id_fieldWeakMax      = (FIELD_WEAK_MAX * A2BIT_CONV) << 4;   // fixdt(1,16,4)
  rtP_Left.a_phaAdvMax          = PHASE_ADV_MAX << 4;                   // fixdt(1,16,4)
  rtP_Left.r_fieldWeakHi        = FIELD_WEAK_HI << 4;                   // fixdt(1,16,4)
  rtP_Left.r_fieldWeakLo        = FIELD_WEAK_LO << 4;                   // fixdt(1,16,4)

  rtP_Right                     = rtP_Left;     // Copy the Left motor parameters to the Right motor parameters
  rtP_Right.z_selPhaCurMeasABC  = 1;            // Right motor measured current phases {Blue, Yellow} = {iB, iC} -> do NOT change

  /* Pack LEFT motor data into RTM */
  rtM_Left->defaultParam        = &rtP_Left;
  rtM_Left->dwork               = &rtDW_Left;
  rtM_Left->inputs              = &rtU_Left;
  rtM_Left->outputs             = &rtY_Left;

  /* Pack RIGHT motor data into RTM */
  rtM_Right->defaultParam       = &rtP_Right;
  rtM_Right->dwork              = &rtDW_Right;
  rtM_Right->inputs             = &rtU_Right;
  rtM_Right->outputs            = &rtY_Right;

  /* Initialize BLDC controllers */
  BLDC_controller_initialize(rtM_Left);
  BLDC_controller_initialize(rtM_Right);
}

void Input_Lim_Init(void) {     // Input Limitations - ! Do NOT touch !
  if (rtP_Left.b_fieldWeakEna || rtP_Right.b_fieldWeakEna) {
    INPUT_MAX = MAX( 1000, FIELD_WEAK_HI);
    INPUT_MIN = MIN(-1000,-FIELD_WEAK_HI);
  } else {
    INPUT_MAX =  1000;
    INPUT_MIN = -1000;
  }
}

void Input_Init(void) 
{
  uint16_t writeCheck, readVal;
  HAL_FLASH_Unlock();
  EE_Init();            /* EEPROM Init */
  EE_ReadVariable(VirtAddVarTab[0], &writeCheck);
  if (writeCheck == FLASH_WRITE_KEY) {
    printf("Using the configuration from EEprom\r\n");
    EE_ReadVariable(VirtAddVarTab[1] , &readVal); rtP_Left.i_max = rtP_Right.i_max = (int16_t)readVal;
    EE_ReadVariable(VirtAddVarTab[2] , &readVal); rtP_Left.n_max = rtP_Right.n_max = (int16_t)readVal;
    for (uint8_t i=0; i<INPUTS_NR; i++) {
      EE_ReadVariable(VirtAddVarTab[ 3+8*i] , &readVal); input1[i].typ = (uint8_t)readVal;
      EE_ReadVariable(VirtAddVarTab[ 4+8*i] , &readVal); input1[i].min = (int16_t)readVal;
      EE_ReadVariable(VirtAddVarTab[ 5+8*i] , &readVal); input1[i].mid = (int16_t)readVal;
      EE_ReadVariable(VirtAddVarTab[ 6+8*i] , &readVal); input1[i].max = (int16_t)readVal;
      EE_ReadVariable(VirtAddVarTab[ 7+8*i] , &readVal); input2[i].typ = (uint8_t)readVal;
      EE_ReadVariable(VirtAddVarTab[ 8+8*i] , &readVal); input2[i].min = (int16_t)readVal;
      EE_ReadVariable(VirtAddVarTab[ 9+8*i] , &readVal); input2[i].mid = (int16_t)readVal;
      EE_ReadVariable(VirtAddVarTab[10+8*i] , &readVal); input2[i].max = (int16_t)readVal;
      
      printf("Limits Input1: TYP:%i MIN:%i MID:%i MAX:%i\r\nLimits Input2: TYP:%i MIN:%i MID:%i MAX:%i\r\n",
      input1[i].typ, input1[i].min, input1[i].mid, input1[i].max,
      input2[i].typ, input2[i].min, input2[i].mid, input2[i].max);
    }
  } else {
    printf("Using the configuration from config.h\r\n");
    for (uint8_t i=0; i<INPUTS_NR; i++) {
      if (input1[i].typDef == 3) {  // If Input type defined is 3 (auto), identify the input type based on the values from config.h
        input1[i].typ = checkInputType(input1[i].min, input1[i].mid, input1[i].max);
      } else {
        input1[i].typ = input1[i].typDef;
      }
      if (input2[i].typDef == 3) {
        input2[i].typ = checkInputType(input2[i].min, input2[i].mid, input2[i].max);
      } else {
        input2[i].typ = input2[i].typDef;
      }
      printf("Limits Input1: TYP:%i MIN:%i MID:%i MAX:%i\r\nLimits Input2: TYP:%i MIN:%i MID:%i MAX:%i\r\n",
      input1[i].typ, input1[i].min, input1[i].mid, input1[i].max,
      input2[i].typ, input2[i].min, input2[i].mid, input2[i].max);
    }
  }
  HAL_FLASH_Lock();
}


/* =========================== General Functions =========================== */

void poweronMelody(void) {
    buzzerCount = 0;  // prevent interraction with beep counter
    for (int i = 8; i >= 0; i--) {
      buzzerFreq = (uint8_t)i;
      HAL_Delay(100);
    }
    buzzerFreq = 0;
}

void beepCount(uint8_t cnt, uint8_t freq, uint8_t pattern) {
    buzzerCount   = cnt;
    buzzerFreq    = freq;
    buzzerPattern = pattern;
}

void beepLong(uint8_t freq) {
    buzzerCount = 0;  // prevent interraction with beep counter
    buzzerFreq = freq;
    HAL_Delay(500);
    buzzerFreq = 0;
}

void beepShort(uint8_t freq) {
    buzzerCount = 0;  // prevent interraction with beep counter
    buzzerFreq = freq;
    HAL_Delay(100);
    buzzerFreq = 0;
}

void beepShortMany(uint8_t cnt, int8_t dir) {
    if (dir >= 0) {   // increasing tone
      for(uint8_t i = 2*cnt; i >= 2; i=i-2) {
        beepShort(i + 3);
      }
    } else {          // decreasing tone
      for(uint8_t i = 2; i <= 2*cnt; i=i+2) {
        beepShort(i + 3);
      }
    }
}

void calcAvgSpeed(void) {
    // Calculate measured average speed. The minus sign (-) is because motors spin in opposite directions
    speedAvg = 0;
    #if defined(MOTOR_LEFT_ENA)
      #if defined(INVERT_L_DIRECTION)
        speedAvg -= rtY_Left.n_mot;
      #else
        speedAvg += rtY_Left.n_mot;
      #endif
    #endif
    #if defined(MOTOR_RIGHT_ENA)
      #if defined(INVERT_R_DIRECTION)
        speedAvg += rtY_Right.n_mot;
      #else
        speedAvg -= rtY_Right.n_mot;
      #endif

      // Average only if both motors are enabled
      #if defined(MOTOR_LEFT_ENA)
        speedAvg /= 2;
      #endif  
    #endif

    // Handle the case when SPEED_COEFFICIENT sign is negative (which is when most significant bit is 1)
    if (SPEED_COEFFICIENT & (1 << 16)) {
      speedAvg    = -speedAvg;
    } 
    speedAvgAbs   = abs(speedAvg);
}

 /*
 * Auto-calibration of the ADC Limits
 * This function finds the Minimum, Maximum, and Middle for the ADC input
 * Procedure:
 * - press the power button for more than 5 sec and release after the beep sound
 * - move the potentiometers freely to the min and max limits repeatedly
 * - release potentiometers to the resting postion
 * - press the power button to confirm or wait for the 20 sec timeout
 * The Values will be saved to flash. Values are persistent if you flash with platformio. To erase them, make a full chip erase.
 */
void adcCalibLim(void) {
  #ifdef AUTO_CALIBRATION_ENA
    calcAvgSpeed();
    if (speedAvgAbs > 5) {    // do not enter this mode if motors are spinning
      return;
    }

    printf("Input calibration started...\r\n");

    setInputs();
    // Inititalization: MIN = a high value, MAX = a low value
    int32_t  input1_fixdt = input1[inIdx].raw << 16;
    int32_t  input2_fixdt = input2[inIdx].raw << 16;
    int16_t  INPUT1_MIN_temp = MAX_int16_T;
    int16_t  INPUT1_MID_temp = 0;
    int16_t  INPUT1_MAX_temp = MIN_int16_T;
    int16_t  INPUT2_MIN_temp = MAX_int16_T;
    int16_t  INPUT2_MID_temp = 0;
    int16_t  INPUT2_MAX_temp = MIN_int16_T;
    int16_t  input_margin    = 0;
    uint16_t input_cal_timeout = 0;
  
    #ifdef CONTROL_ADC
    if (inIdx == CONTROL_ADC) {
      input_margin = ADC_MARGIN;
    }
    #endif

    // Extract MIN, MAX and MID from ADC while the power button is not pressed
    while (!HAL_GPIO_ReadPin(POWER_BTN_PORT, POWER_BTN_PIN) && input_cal_timeout++ < 4000) {   // 20 sec timeout
      setInputs();
      filtLowPass32(input1[inIdx].raw, FILTER, &input1_fixdt);
      filtLowPass32(input2[inIdx].raw, FILTER, &input2_fixdt);
      
      INPUT1_MID_temp = (int16_t)(input1_fixdt >> 16);// CLAMP(input1_fixdt >> 16, INPUT1_MIN, INPUT1_MAX);   // convert fixed-point to integer
      INPUT2_MID_temp = (int16_t)(input2_fixdt >> 16);// CLAMP(input2_fixdt >> 16, INPUT2_MIN, INPUT2_MAX);
      INPUT1_MIN_temp = MIN(INPUT1_MIN_temp, INPUT1_MID_temp);
      INPUT1_MAX_temp = MAX(INPUT1_MAX_temp, INPUT1_MID_temp);
      INPUT2_MIN_temp = MIN(INPUT2_MIN_temp, INPUT2_MID_temp);
      INPUT2_MAX_temp = MAX(INPUT2_MAX_temp, INPUT2_MID_temp);
      HAL_Delay(5);
    }
    printf("Input1 is ");

    uint8_t input1TypTemp = checkInputType(INPUT1_MIN_temp, INPUT1_MID_temp, INPUT1_MAX_temp);
    if (input1TypTemp == input1[inIdx].typDef || input1[inIdx].typDef == 3) {  // Accept calibration only if the type is correct OR type was set to 3 (auto)
      printf("..OK\r\n");
    } else {
      input1TypTemp = 0; // Disable input
      printf("..NOK\r\n");
    }
    printf("Input2 is ");
    uint8_t input2TypTemp = checkInputType(INPUT2_MIN_temp, INPUT2_MID_temp, INPUT2_MAX_temp);
    if (input2TypTemp == input2[inIdx].typDef || input2[inIdx].typDef == 3) {  // Accept calibration only if the type is correct OR type was set to 3 (auto)
    printf("..OK\r\n");
    } else {
      input2TypTemp = 0; // Disable input
      printf("..NOK\r\n");
    }


    // At least one of the inputs is not ignored
    if (input1TypTemp != 0 || input2TypTemp != 0){
      input1[inIdx].typ = input1TypTemp;
      input1[inIdx].min = INPUT1_MIN_temp + input_margin;
      input1[inIdx].mid = INPUT1_MID_temp;
      input1[inIdx].max = INPUT1_MAX_temp - input_margin;

      input2[inIdx].typ = input2TypTemp;
      input2[inIdx].min = INPUT2_MIN_temp + input_margin;
      input2[inIdx].mid = INPUT2_MID_temp;
      input2[inIdx].max = INPUT2_MAX_temp - input_margin;

      inp_cal_valid = 1;    // Mark calibration to be saved in Flash at shutdown
      printf("Limits Input1: TYP:%i MIN:%i MID:%i MAX:%i\r\nLimits Input2: TYP:%i MIN:%i MID:%i MAX:%i\r\n",
            input1[inIdx].typ, input1[inIdx].min, input1[inIdx].mid, input1[inIdx].max,
            input2[inIdx].typ, input2[inIdx].min, input2[inIdx].mid, input2[inIdx].max);
    }else{
      printf("Both inputs cannot be ignored, calibration rejected.\r\n");
    }    
  #endif  // AUTO_CALIBRATION_ENA
}
 /*
 * Update Maximum Motor Current Limit (via ADC1) and Maximum Speed Limit (via ADC2)
 * Procedure:
 * - press the power button for more than 5 sec and immediatelly after the beep sound press one more time shortly
 * - move and hold the pots to a desired limit position for Current and Speed
 * - press the power button to confirm or wait for the 10 sec timeout
 */
void updateCurSpdLim(void) {
  calcAvgSpeed();
  if (speedAvgAbs > 5) {    // do not enter this mode if motors are spinning
    return;
  }

  printf("Torque and Speed limits update started...\r\n");

  int32_t  input1_fixdt = input1[inIdx].raw << 16;
  int32_t  input2_fixdt = input2[inIdx].raw << 16;
  uint16_t cur_factor;    // fixdt(0,16,16)
  uint16_t spd_factor;    // fixdt(0,16,16)
  uint16_t cur_spd_timeout = 0;
  cur_spd_valid = 0;

  // Wait for the power button press
  while (!HAL_GPIO_ReadPin(POWER_BTN_PORT, POWER_BTN_PIN) && cur_spd_timeout++ < 2000) {  // 10 sec timeout
    setInputs();
    filtLowPass32(input1[inIdx].raw, FILTER, &input1_fixdt);
    filtLowPass32(input2[inIdx].raw, FILTER, &input2_fixdt);
    HAL_Delay(5);
  }
  // Calculate scaling factors
  cur_factor = CLAMP((input1_fixdt - (input1[inIdx].min << 16)) / (input1[inIdx].max - input1[inIdx].min), 6553, 65535);    // ADC1, MIN_cur(10%) = 1.5 A 
  spd_factor = CLAMP((input2_fixdt - (input2[inIdx].min << 16)) / (input2[inIdx].max - input2[inIdx].min), 3276, 65535);    // ADC2, MIN_spd(5%)  = 50 rpm
      
  if (input1[inIdx].typ != 0){
    // Update current limit
    rtP_Left.i_max = rtP_Right.i_max  = (int16_t)((I_MOT_MAX * A2BIT_CONV * cur_factor) >> 12);    // fixdt(0,16,16) to fixdt(1,16,4)
    cur_spd_valid   = 1;  // Mark update to be saved in Flash at shutdown
  }

  if (input2[inIdx].typ != 0){
    // Update speed limit
    rtP_Left.n_max = rtP_Right.n_max  = (int16_t)((N_MOT_MAX * spd_factor) >> 12);                 // fixdt(0,16,16) to fixdt(1,16,4)
    cur_spd_valid  += 2;  // Mark update to be saved in Flash at shutdown
  }

  
  // cur_spd_valid: 0 = No limit changed, 1 = Current limit changed, 2 = Speed limit changed, 3 = Both limits changed
  printf("Limits (%i)\r\nCurrent: fixdt:%li factor%i i_max:%i \r\nSpeed: fixdt:%li factor:%i n_max:%i\r\n",
          cur_spd_valid, input1_fixdt, cur_factor, rtP_Left.i_max, input2_fixdt, spd_factor, rtP_Left.n_max);
}

 /*
 * Standstill Hold Function
 * This function uses Cruise Control to provide an anti-roll functionality at standstill.
 * Only available and makes sense for FOC VOLTAGE or FOC TORQUE mode.
 * 
 * Input:  none
 * Output: standstillAcv
 */
void standstillHold(void) {
  #if defined(STANDSTILL_HOLD_ENABLE) && (CTRL_TYP_SEL == FOC_CTRL) && (CTRL_MOD_REQ != SPD_MODE)
    if (!rtP_Left.b_cruiseCtrlEna) {                                  // If Stanstill in NOT Active -> try Activation
      if (((input1[inIdx].cmd > 50 || input2[inIdx].cmd < -50) && speedAvgAbs < 30) // Check if Brake is pressed AND measured speed is small
          || (input2[inIdx].cmd < 20 && speedAvgAbs < 5)) {           // OR Throttle is small AND measured speed is very small
        rtP_Left.n_cruiseMotTgt   = 0;
        rtP_Right.n_cruiseMotTgt  = 0;
        rtP_Left.b_cruiseCtrlEna  = 1;
        rtP_Right.b_cruiseCtrlEna = 1;
        standstillAcv = 1;
      } 
    }
    else {                                                            // If Stanstill is Active -> try Deactivation
      if (input1[inIdx].cmd < 20 && input2[inIdx].cmd > 50 && !cruiseCtrlAcv) { // Check if Brake is released AND Throttle is pressed AND no Cruise Control
        rtP_Left.b_cruiseCtrlEna  = 0;
        rtP_Right.b_cruiseCtrlEna = 0;
        standstillAcv = 0;
      }
    }
  #endif
}

 /*
 * Electric Brake Function
 * In case of TORQUE mode, this function replaces the motor "freewheel" with a constant braking when the input torque request is 0.
 * This is useful when a small amount of motor braking is desired instead of "freewheel".
 * 
 * Input: speedBlend = fixdt(0,16,15), reverseDir = {0, 1}
 * Output: input2.cmd (Throtle) with brake component included
 */
void electricBrake(uint16_t speedBlend, uint8_t reverseDir) {
  #if defined(ELECTRIC_BRAKE_ENABLE) && (CTRL_TYP_SEL == FOC_CTRL) && (CTRL_MOD_REQ == TRQ_MODE)
    int16_t brakeVal;

    // Make sure the Brake pedal is opposite to the direction of motion AND it goes to 0 as we reach standstill (to avoid Reverse driving) 
    if (speedAvg > 0) {
      brakeVal = (int16_t)((-ELECTRIC_BRAKE_MAX * speedBlend) >> 15);
    } else {
      brakeVal = (int16_t)(( ELECTRIC_BRAKE_MAX * speedBlend) >> 15);
    }

    // Check if direction is reversed
    if (reverseDir) {
      brakeVal = -brakeVal;
    }

    // Calculate the new input2.cmd with brake component included
    if (input2[inIdx].cmd >= 0 && input2[inIdx].cmd < ELECTRIC_BRAKE_THRES) {
      input2[inIdx].cmd = MAX(brakeVal, ((ELECTRIC_BRAKE_THRES - input2[inIdx].cmd) * brakeVal) / ELECTRIC_BRAKE_THRES);
    } else if (input2[inIdx].cmd >= -ELECTRIC_BRAKE_THRES && input2[inIdx].cmd < 0) {
      input2[inIdx].cmd = MIN(brakeVal, ((ELECTRIC_BRAKE_THRES + input2[inIdx].cmd) * brakeVal) / ELECTRIC_BRAKE_THRES);
    } else if (input2[inIdx].cmd >= ELECTRIC_BRAKE_THRES) {
      input2[inIdx].cmd = MAX(brakeVal, ((input2[inIdx].cmd - ELECTRIC_BRAKE_THRES) * INPUT_MAX) / (INPUT_MAX - ELECTRIC_BRAKE_THRES));
    } else {  // when (input2.cmd < -ELECTRIC_BRAKE_THRES)
      input2[inIdx].cmd = MIN(brakeVal, ((input2[inIdx].cmd + ELECTRIC_BRAKE_THRES) * INPUT_MIN) / (INPUT_MIN + ELECTRIC_BRAKE_THRES));
    }
  #endif
}

 /*
 * Cruise Control Function
 * This function activates/deactivates cruise control.
 * 
 * Input: button (as a pulse)
 * Output: cruiseCtrlAcv
 */
void cruiseControl(uint8_t button) {
  #ifdef CRUISE_CONTROL_SUPPORT
    if (button && !rtP_Left.b_cruiseCtrlEna) {                          // Cruise control activated
      rtP_Left.n_cruiseMotTgt   = rtY_Left.n_mot;
      rtP_Right.n_cruiseMotTgt  = rtY_Right.n_mot;
      rtP_Left.b_cruiseCtrlEna  = 1;
      rtP_Right.b_cruiseCtrlEna = 1;
      cruiseCtrlAcv = 1;
      beepShortMany(2, 1);                                              // 200 ms beep delay. Acts as a debounce also.
    } else if (button && rtP_Left.b_cruiseCtrlEna && !standstillAcv) {  // Cruise control deactivated if no Standstill Hold is active
      rtP_Left.b_cruiseCtrlEna  = 0;
      rtP_Right.b_cruiseCtrlEna = 0;
      cruiseCtrlAcv = 0;
      beepShortMany(2, -1);
    }
  #endif
}

 /*
 * Check Input Type
 * This function identifies the input type: 0: Disabled, 1: Normal Pot, 2: Middle Resting Pot
 */
int checkInputType(int16_t min, int16_t mid, int16_t max){

  int type = 0;  
  #ifdef CONTROL_ADC
  int16_t threshold = 400;      // Threshold to define if values are too close
  #else
  int16_t threshold = 200;
  #endif

  if ((min / threshold) == (max / threshold) || (mid / threshold) == (max / threshold) || min > max || mid > max) {
    type = 0;
    printf("ignored");                // (MIN and MAX) OR (MID and MAX) are close, disable input
  } else {
    if ((min / threshold) == (mid / threshold)){
      type = 1;
      printf("a normal pot");        // MIN and MID are close, it's a normal pot
    } else {
      type = 2;
      printf("a mid-resting pot");   // it's a mid resting pot
    }

    #ifdef CONTROL_ADC
    if ((min + ADC_MARGIN - ADC_PROTECT_THRESH) > 0 && (max - ADC_MARGIN + ADC_PROTECT_THRESH) < 4095) {
      printf(" AND protected");
      beepLong(2); // Indicate protection by a beep
    }
    #endif
  }

  return type;
}



/* =========================== Input Functions =========================== */

 /*
 * Calculate Input Command
 * This function realizes dead-band around 0 and scales the input between [out_min, out_max]
 */
void calcInputCmd(InputStruct *in, int16_t out_min, int16_t out_max) {
  switch (in->typ){
    case 1: // Input is a normal pot
      in->cmd = CLAMP(MAP(in->raw, in->min, in->max, 0, out_max), 0, out_max);
      break;
    case 2: // Input is a mid resting pot
      if( in->raw > in->mid - in->dband && in->raw < in->mid + in->dband ) {
        in->cmd = 0;
      } else if(in->raw > in->mid) {
        in->cmd = CLAMP(MAP(in->raw, in->mid + in->dband, in->max, 0, out_max), 0, out_max);
      } else {
        in->cmd = CLAMP(MAP(in->raw, in->mid - in->dband, in->min, 0, out_min), out_min, 0);
      }
      break;
    default: // Input is ignored
      in->cmd = 0;
      break;
  }
}

 /*
 * Function to read the Input Raw values from various input devices
 */
void setInputs(void) {
  input1[inIdx].raw = adc_buffer.breakPadel;
  input2[inIdx].raw = adc_buffer.throttle;
}

 /*
 * Function to handle the ADC, UART and General timeout (Nunchuk, PPM, PWM)
 */
void handleTimeout(void) {

  // If input1 or Input2 is either below MIN - Threshold or above MAX + Threshold, ADC protection timeout
  if (IN_RANGE(input1[inIdx].raw, input1[inIdx].min - ADC_PROTECT_THRESH, input1[inIdx].max + ADC_PROTECT_THRESH) &&
    IN_RANGE(input2[inIdx].raw, input2[inIdx].min - ADC_PROTECT_THRESH, input2[inIdx].max + ADC_PROTECT_THRESH)) {
    timeoutFlgADC = 0;                            // Reset the timeout flag
    timeoutCntADC = 0;                            // Reset the timeout counter
  } else {
    if (timeoutCntADC++ >= ADC_PROTECT_TIMEOUT) {   // Timeout qualification
      timeoutFlgADC = 1;                            // Timeout detected
      timeoutCntADC = ADC_PROTECT_TIMEOUT;          // Limit timout counter value
    }
  }

  // In case of timeout bring the system to a Safe State
  if (timeoutFlgADC || timeoutFlgSerial || timeoutFlgGen) {
    ctrlModReq  = OPEN_MODE;                                          // Request OPEN_MODE. This will bring the motor power to 0 in a controlled way
    input1[inIdx].cmd  = 0;
    input2[inIdx].cmd  = 0;
  } else {
    ctrlModReq  = ctrlModReqRaw;                                      // Follow the Mode request
  }

  // Beep in case of Input index change
  if (inIdx && !inIdx_prev) {                                         // rising edge
    beepShort(8);
  } else if (!inIdx && inIdx_prev) {                                  // falling edge
    beepShort(18);
  }
}

 /*
 * Function to calculate the command to the motors. This function also manages:
 * - timeout detection
 * - MIN/MAX limitations and deadband
 */
void readCommand(void) {
    setInputs();
    handleTimeout();
}

/* =========================== Poweroff Functions =========================== */

 /*
 * Save Configuration to Flash
 * This function makes sure data is not lost after power-off
 */
void saveConfig() {
  if (inp_cal_valid || cur_spd_valid) {
    printf("Saving configuration to EEprom\r\n");

    HAL_FLASH_Unlock();
    EE_WriteVariable(VirtAddVarTab[0] , (uint16_t)FLASH_WRITE_KEY);
    EE_WriteVariable(VirtAddVarTab[1] , (uint16_t)rtP_Left.i_max);
    EE_WriteVariable(VirtAddVarTab[2] , (uint16_t)rtP_Left.n_max);
    for (uint8_t i=0; i<INPUTS_NR; i++) {
      EE_WriteVariable(VirtAddVarTab[ 3+8*i] , (uint16_t)input1[i].typ);
      EE_WriteVariable(VirtAddVarTab[ 4+8*i] , (uint16_t)input1[i].min);
      EE_WriteVariable(VirtAddVarTab[ 5+8*i] , (uint16_t)input1[i].mid);
      EE_WriteVariable(VirtAddVarTab[ 6+8*i] , (uint16_t)input1[i].max);
      EE_WriteVariable(VirtAddVarTab[ 7+8*i] , (uint16_t)input2[i].typ);
      EE_WriteVariable(VirtAddVarTab[ 8+8*i] , (uint16_t)input2[i].min);
      EE_WriteVariable(VirtAddVarTab[ 9+8*i] , (uint16_t)input2[i].mid);
      EE_WriteVariable(VirtAddVarTab[10+8*i] , (uint16_t)input2[i].max);
    }
    HAL_FLASH_Lock();
  }
}


void poweroff(void) {
  enable = 0;
  buzzerCount = 0;  // prevent interraction with beep counter
  buzzerPattern = 0;
  for (int i = 0; i < 8; i++) {
    buzzerFreq = (uint8_t)i;
    HAL_Delay(100);
  }
  saveConfig();
  HAL_GPIO_WritePin(SELF_HOLD_PORT, SELF_HOLD_PIN, GPIO_PIN_RESET);
  while(1) {}
}


void isPowerBtnPressed(void) {
  if(HAL_GPIO_ReadPin(POWER_BTN_PORT, POWER_BTN_PIN)) {
    uint16_t cnt_press = 0;
    while(HAL_GPIO_ReadPin(POWER_BTN_PORT, POWER_BTN_PIN)) {
      HAL_Delay(10);
      if (cnt_press++ == 5 * 100) { beepShort(5); }
    }

    if (cnt_press > 8) enable = 0;

    if (cnt_press >= 5 * 100) {                         // Check if press is more than 5 sec
      HAL_Delay(1000);
      if (HAL_GPIO_ReadPin(POWER_BTN_PORT, POWER_BTN_PIN)) {  // Double press: Adjust Max Current, Max Speed
        while(HAL_GPIO_ReadPin(POWER_BTN_PORT, POWER_BTN_PIN)) { HAL_Delay(10); }
        beepLong(8);
        updateCurSpdLim();
        beepShort(5);
      } else {                                          // Long press: Calibrate ADC Limits
        #ifdef AUTO_CALIBRATION_ENA
        beepLong(16); 
        adcCalibLim();
        beepShort(5);
        #endif
      }
    } else if (cnt_press > 8) {                         // Short press: power off (80 ms debounce)
      printf("Powering off, button has been pressed\r\n");
      poweroff();
    }
  }
}



/* =========================== Filtering Functions =========================== */

  /* Low pass filter fixed-point 32 bits: fixdt(1,32,16)
  * Max:  32767.99998474121
  * Min: -32768
  * Res:  1.52587890625e-05
  * 
  * Inputs:       u     = int16 or int32
  * Outputs:      y     = fixdt(1,32,16)
  * Parameters:   coef  = fixdt(0,16,16) = [0,65535U]
  * 
  * Example: 
  * If coef = 0.8 (in floating point), then coef = 0.8 * 2^16 = 52429 (in fixed-point)
  * filtLowPass16(u, 52429, &y);
  * yint = (int16_t)(y >> 16); // the integer output is the fixed-point ouput shifted by 16 bits
  */
void filtLowPass32(int32_t u, uint16_t coef, int32_t *y) {
  int64_t tmp;  
  tmp = ((int64_t)((u << 4) - (*y >> 12)) * coef) >> 4;
  tmp = CLAMP(tmp, -2147483648LL, 2147483647LL);  // Overflow protection: 2147483647LL = 2^31 - 1
  *y = (int32_t)tmp + (*y);
}


  /* rateLimiter16(int16_t u, int16_t rate, int16_t *y);
  * Inputs:       u     = int16
  * Outputs:      y     = fixdt(1,16,4)
  * Parameters:   rate  = fixdt(1,16,4) = [0, 32767] Do NOT make rate negative (>32767)
  */
void rateLimiter16(int16_t u, int16_t rate, int16_t *y) {
  int16_t q0;
  int16_t q1;

  q0 = (u << 4)  - *y;

  if (q0 > rate) {
    q0 = rate;
  } else {
    q1 = -rate;
    if (q0 < q1) {
      q0 = q1;
    }
  }

  *y = q0 + *y;
}


  /* mixerFcn(rtu_speed, rtu_steer, &rty_speedR, &rty_speedL); 
  * Inputs:       rtu_speed, rtu_steer                  = fixdt(1,16,4)
  * Outputs:      rty_speedR, rty_speedL                = int16_t
  * Parameters:   SPEED_COEFFICIENT, STEER_COEFFICIENT  = fixdt(0,16,14)
  */
void mixerFcn(int16_t rtu_speed, int16_t rtu_steer, int16_t *rty_speedR, int16_t *rty_speedL) {
    int16_t prodSpeed;
    int16_t prodSteer;
    int32_t tmp;

    prodSpeed   = (int16_t)((rtu_speed * (int16_t)SPEED_COEFFICIENT) >> 14);
    prodSteer   = (int16_t)((rtu_steer * (int16_t)STEER_COEFFICIENT) >> 14);

    tmp         = prodSpeed - prodSteer;  
    tmp         = CLAMP(tmp, -32768, 32767);  // Overflow protection
    *rty_speedR = (int16_t)(tmp >> 4);        // Convert from fixed-point to int 
    *rty_speedR = CLAMP(*rty_speedR, INPUT_MIN, INPUT_MAX);

    tmp         = prodSpeed + prodSteer;
    tmp         = CLAMP(tmp, -32768, 32767);  // Overflow protection
    *rty_speedL = (int16_t)(tmp >> 4);        // Convert from fixed-point to int
    *rty_speedL = CLAMP(*rty_speedL, INPUT_MIN, INPUT_MAX);
}



/* =========================== Multiple Tap Function =========================== */

  /* multipleTapDet(int16_t u, uint32_t timeNow, MultipleTap *x)
  * This function detects multiple tap presses, such as double tapping, triple tapping, etc.
  * Inputs:       u = int16_t (input signal); timeNow = uint32_t (current time)  
  * Outputs:      x->b_multipleTap (get the output here)
  */
void multipleTapDet(int16_t u, uint32_t timeNow, MultipleTap *x) {
  uint8_t 	b_timeout;
  uint8_t 	b_hyst;
  uint8_t 	b_pulse;
  uint8_t 	z_pulseCnt;
  uint8_t   z_pulseCntRst;
  uint32_t 	t_time; 

  // Detect hysteresis
  if (x->b_hysteresis) {
    b_hyst = (u > MULTIPLE_TAP_LO);
  } else {
    b_hyst = (u > MULTIPLE_TAP_HI);
  }

  // Detect pulse
  b_pulse = (b_hyst != x->b_hysteresis);

  // Save time when first pulse is detected
  if (b_hyst && b_pulse && (x->z_pulseCntPrev == 0)) {
    t_time = timeNow;
  } else {
    t_time = x->t_timePrev;
  }

  // Create timeout boolean
  b_timeout = (timeNow - t_time > MULTIPLE_TAP_TIMEOUT);

  // Create pulse counter
  if ((!b_hyst) && (x->z_pulseCntPrev == 0)) {
    z_pulseCnt = 0U;
  } else {
    z_pulseCnt = b_pulse;
  }

  // Reset counter if we detected complete tap presses OR there is a timeout
  if ((x->z_pulseCntPrev >= MULTIPLE_TAP_NR) || b_timeout) {
    z_pulseCntRst = 0U;
  } else {
    z_pulseCntRst = x->z_pulseCntPrev;
  }
  z_pulseCnt = z_pulseCnt + z_pulseCntRst;

  // Check if complete tap presses are detected AND no timeout
  if ((z_pulseCnt >= MULTIPLE_TAP_NR) && (!b_timeout)) {
    x->b_multipleTap = !x->b_multipleTap;	// Toggle output
  }

  // Update states
  x->z_pulseCntPrev = z_pulseCnt;
  x->b_hysteresis 	= b_hyst;
  x->t_timePrev 	  = t_time;
}



int16_t getTemperature(void)
{
  int32_t board_temp_adcFixdt = adc_buffer.temp << 16;  // Fixed-point filter output initialized with current ADC converted to fixed-point
  int16_t board_temp_adcFilt  = adc_buffer.temp;
      // ####### CALC BOARD TEMPERATURE #######
  filtLowPass32(adc_buffer.temp, TEMP_FILT_COEF, &board_temp_adcFixdt);
  board_temp_adcFilt  = (int16_t)(board_temp_adcFixdt >> 16);  // convert fixed-point to integer
  return (TEMP_CAL_HIGH_DEG_C - TEMP_CAL_LOW_DEG_C) * (board_temp_adcFilt - TEMP_CAL_LOW_ADC) / (TEMP_CAL_HIGH_ADC - TEMP_CAL_LOW_ADC) + TEMP_CAL_LOW_DEG_C;
}

void isTemperatureSafe(void)
{
  if (TEMP_POWEROFF_ENABLE && getTemperature() >= TEMP_POWEROFF && speedAvgAbs < 20){  // poweroff before mainboard burns OR low bat 3
    printf("Powering off, temperature is too high\r\n");
    poweroff();
  }  
}

void isBatterySafe(void)
{
  if ( BAT_DEAD_ENABLE && batVoltage < BAT_DEAD && speedAvgAbs < 20){
    printf("Powering off, battery voltage is too low\r\n");
    poweroff();
  }
}

void isError(void)
{
  if (rtY_Left.z_errCode || rtY_Right.z_errCode) {                                           // 1 beep (low pitch): Motor error, disable motors
    enable = 0;
    //beepCount(1, 24, 1);
    //printf("Low pitch \r\n");
  } else if (timeoutFlgADC) {                                                                       // 2 beeps (low pitch): ADC timeout
    beepCount(2, 24, 1);
  } else if (timeoutFlgSerial) {                                                                    // 3 beeps (low pitch): Serial timeout
    beepCount(3, 24, 1);
  } else if (timeoutFlgGen) {                                                                       // 4 beeps (low pitch): General timeout (PPM, PWM, Nunchuk)
    beepCount(4, 24, 1);
  } else if (TEMP_WARNING_ENABLE && getTemperature() >= TEMP_WARNING) {                             // 5 beeps (low pitch): Mainboard temperature warning
    beepCount(5, 24, 1);
  } else if (BAT_LVL1_ENABLE && batVoltage < BAT_LVL1) {                                            // 1 beep fast (medium pitch): Low bat 1
    beepCount(0, 10, 6);
  } else if (BAT_LVL2_ENABLE && batVoltage < BAT_LVL2) {                                            // 1 beep slow (medium pitch): Low bat 2
    beepCount(0, 10, 30);
  } else if (BEEPS_BACKWARD && (((cmdR < -50 || cmdL < -50) && speedAvg < 0) || MultipleTapBrake.b_multipleTap)) { // 1 beep fast (high pitch): Backward spinning motors
    beepCount(0, 5, 1);
    backwardDrive = 1;
  } else {  // do not beep
    beepCount(0, 0, 0);
    backwardDrive = 0;
  }
}

void isUnactivity(void)
{
  // ####### INACTIVITY TIMEOUT #######
  if (abs(cmdL) > 50 || abs(cmdR) > 50) {
    inactivity_timeout_counter = 0;
  }
  if (inactivity_timeout_counter > (INACTIVITY_TIMEOUT * 60 * 1000) / (DELAY_IN_MAIN_LOOP + 1)) {  // rest of main loop needs maybe 1ms
    printf("Powering off, wheels were inactive for too long\r\n");
    poweroff();
  }  
}

void powerOn(void)
{
  poweronMelody();
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
}

void setSpeedMood(void)
{
    if (adc_buffer.breakPadel > input1[0].min + 50 && adc_buffer.throttle > input2[0].min + 50) {
      drive_mode = 2;
      max_speed = MULTI_MODE_DRIVE_M3_MAX;
      rate = MULTI_MODE_DRIVE_M3_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M3_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M3_I_MOT_MAX * A2BIT_CONV) << 4;
    } else if (adc_buffer.breakPadel > input1[0].min + 50) {
      drive_mode = 1;
      max_speed = MULTI_MODE_DRIVE_M2_MAX;
      rate = MULTI_MODE_DRIVE_M2_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M2_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M2_I_MOT_MAX * A2BIT_CONV) << 4;
    } else {
      drive_mode = 0;
      max_speed = MULTI_MODE_DRIVE_M1_MAX;
      rate = MULTI_MODE_DRIVE_M1_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M1_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M1_I_MOT_MAX * A2BIT_CONV) << 4;
    }

    printf("Drive mode %i selected: max_speed:%i acc_rate:%i \r\n", drive_mode, max_speed, rate); 
      // Loop until button is released
    while(HAL_GPIO_ReadPin(POWER_BTN_PORT, POWER_BTN_PIN)) { HAL_Delay(10); } 
    // Wait until triggers are released. Exit if timeout elapses (to unblock if the inputs are not calibrated)
    int iTimeout = 0;
    while((adc_buffer.throttle + adc_buffer.breakPadel) >= (input1[0].min + input2[0].min) && iTimeout++ < 300) {
      HAL_Delay(10);
    }
}

void testMode(void)
{
  //printf("Drive mode %i selected: max_speed:%i acc_rate:%i \r\n", drive_mode, max_speed, rate);
  printf("input1[0].min: %d \r\n", input1[0].min); 
  printf("input2[0].min: %d \r\n", input2[0].min); 
  printf("inIdx %d \r\n", inIdx);
}

void enableMotor(void)
{
  // ####### MOTOR ENABLING: Only if the initial input is very small (for SAFETY) #######
  if (enable == 0 && !rtY_Left.z_errCode && !rtY_Right.z_errCode && ABS(input1[inIdx].cmd) < 50 && ABS(input2[inIdx].cmd) < 50){
    beepShort(6);                     // make 2 beeps indicating the motor enable
    beepShort(4); HAL_Delay(100);
    steerFixdt = speedFixdt = 0;      // reset filters
    enable = 1;                       // enable motors
    printf("-- Motors enabled --\r\n");
  }  
}

void lowPassFilter(void)
{
  // ####### LOW-PASS FILTER #######
  rateLimiter16(input1[inIdx].cmd, rate, &steerRateFixdt);
  rateLimiter16(input2[inIdx].cmd, rate, &speedRateFixdt);
  filtLowPass32(steerRateFixdt >> 4, FILTER, &steerFixdt);
  filtLowPass32(speedRateFixdt >> 4, FILTER, &speedFixdt);
  steer = (int16_t)(steerFixdt >> 16);  // convert fixed-point to integer
  speed = (int16_t)(speedFixdt >> 16);  // convert fixed-point to integer
}

void calibrateTemperature(void)
{

  int32_t board_temp_adcFixdt = adc_buffer.temp << 16; // Fixed-point filter output initialized with current ADC converted to fixed-point
  int16_t board_temp_adcFilt = adc_buffer.temp;

      // ####### CALC BOARD TEMPERATURE #######
      filtLowPass32(adc_buffer.temp, TEMP_FILT_COEF, &board_temp_adcFixdt);
      board_temp_adcFilt = (int16_t)(board_temp_adcFixdt >> 16); // convert fixed-point to integer
      board_temp_deg_c = (TEMP_CAL_HIGH_DEG_C - TEMP_CAL_LOW_DEG_C) * (board_temp_adcFilt - TEMP_CAL_LOW_ADC) / (TEMP_CAL_HIGH_ADC - TEMP_CAL_LOW_ADC) + TEMP_CAL_LOW_DEG_C;

}

void calibrateVoltageAndCurrent(void)
{
  // ####### CALC CALIBRATED BATTERY VOLTAGE #######
  batVoltageCalib = batVoltage * BAT_CALIB_REAL_VOLTAGE / BAT_CALIB_ADC;
  // ####### CALC DC LINK CURRENT #######
  left_dc_curr = -(rtU_Left.i_DCLink * 100) / A2BIT_CONV;   // Left DC Link Current * 100
  right_dc_curr = -(rtU_Right.i_DCLink * 100) / A2BIT_CONV; // Right DC Link Current * 100
  dc_curr = left_dc_curr + right_dc_curr;                   // Total DC Link Current * 100
}

void calculateSpeedBlend(void)
{
                                            // Calculate speed Blend, a number between [0, 1] in fixdt(0,16,15)
      speedBlend = (uint16_t)(((CLAMP(speedAvgAbs,10,60) - 10) << 15) / 50); // speedBlend [0,1] is within [10 rpm, 60rpm]
}

void avoidDoublePadelDriving(void)
{
  if (input1[inIdx].cmd > 30) {                               // If Brake pedal (input1) is pressed, bring to 0 also the Throttle pedal (input2) to avoid "Double pedal" driving
    input2[inIdx].cmd = (int16_t)((input2[inIdx].cmd * speedBlend) >> 15);
  }
}

void avoidReverseDrivingByBrakePedal(void)
{
  if (speedAvg > 0) {                                         // Make sure the Brake pedal is opposite to the direction of motion AND it goes to 0 as we reach standstill (to avoid Reverse driving by Brake pedal) 
    input1[inIdx].cmd = (int16_t)((-input1[inIdx].cmd * speedBlend) >> 15);
  } else {
    input1[inIdx].cmd = (int16_t)(( input1[inIdx].cmd * speedBlend) >> 15);
  }
}

void setDriverDirection(void)
{
  if (!MultipleTapBrake.b_multipleTap) {  // Check driving direction
    speed = steer + speed;                // Forward driving: in this case steer = Brake, speed = Throttle
  } else {
    speed = steer - speed;                // Reverse driving: in this case steer = Brake, speed = Throttle
  }
  steer = 0;  
}

void checkMaxSpeed(void)
{
  if (speed >= max_speed) {
    speed = max_speed;
  }
}

void setOutputs(void)
{
  // ####### SET OUTPUTS (if the target change is less than +/- 100) #######
  #ifdef INVERT_R_DIRECTION
    pwmr = cmdR;
  #else
    pwmr = -cmdR;
  #endif
  #ifdef INVERT_L_DIRECTION
    pwml = -cmdL;
  #else
    pwml = cmdL;
  #endif   
}
