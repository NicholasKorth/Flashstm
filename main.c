/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : BedCooler / Alopex Controller Firmware
  * @target         : STM32G474RETx
  * @note           : Manual Implementation (Headless/Makefile compatible)
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------ */
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>
#include <stdbool.h>

/* Private includes ---------------------------------------------------------- */
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef ----------------------------------------------------------- */
/* USER CODE BEGIN PTD */
typedef struct {
    int8_t setting;         // -10 (Max Cool) to 10 (Max Heat). 0 = Off.
    uint32_t window_start;  // Timestamp for start of 10s duty cycle
    bool is_active;         // Current hardware state (EN pin status)
} PeltierZone;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------ */
/* USER CODE BEGIN PD */

/* --- PIN DEFINITIONS --- */

// Motor Driver 1 (Peltier 1)
#define PELT1_PH_Pin        GPIO_PIN_8
#define PELT1_PH_Port       GPIOA
#define PELT1_EN_Pin        GPIO_PIN_9
#define PELT1_EN_Port       GPIOA
#define PELT1_nSLEEP_Pin    GPIO_PIN_10
#define PELT1_nSLEEP_Port   GPIOA
#define PELT1_nFAULT_Pin    GPIO_PIN_15  // Input, Pull-up (Open Drain)
#define PELT1_nFAULT_Port   GPIOA
#define PELT1_SNSOUT_Pin    GPIO_PIN_9   // Input, Pull-up (Open Drain)
#define PELT1_SNSOUT_Port   GPIOC

// Motor Driver 2 (Peltier 2)
#define PELT2_PH_Pin        GPIO_PIN_2
#define PELT2_PH_Port       GPIOC
#define PELT2_EN_Pin        GPIO_PIN_3
#define PELT2_EN_Port       GPIOC
#define PELT2_nSLEEP_Pin    GPIO_PIN_0
#define PELT2_nSLEEP_Port   GPIOA
#define PELT2_nFAULT_Pin    GPIO_PIN_2   // Input, Pull-up (Open Drain)
#define PELT2_nFAULT_Port   GPIOA
#define PELT2_SNSOUT_Pin    GPIO_PIN_3   // Input, Pull-up (Open Drain)
#define PELT2_SNSOUT_Port   GPIOA

// Pumps & Solenoids
#define SOLENOID1_Pin       GPIO_PIN_11
#define SOLENOID1_Port      GPIOB
#define SOLENOID2_Pin       GPIO_PIN_14
#define SOLENOID2_Port      GPIOB
#define PUMP1_Pin           GPIO_PIN_15  // TIM15_CH2 (PWM)
#define PUMP1_Port          GPIOB
#define PUMP2_Pin           GPIO_PIN_6   // TIM8_CH1 (PWM)
#define PUMP2_Port          GPIOC

// Sensors
#define WATER_SENSOR_Pin    GPIO_PIN_12  // Active Low -> Pull-Up
#define WATER_SENSOR_Port   GPIOC
#define INDUCTIVE_SENS_Pin  GPIO_PIN_10  // Active High -> Pull-Down
#define INDUCTIVE_SENS_Port GPIOB
#define SWITCH_COM_Pin      GPIO_PIN_8
#define SWITCH_COM_Port     GPIOB

// Fans
#define FAN1_PWM_Pin        GPIO_PIN_5   // TIM3_CH2
#define FAN1_PWM_Port       GPIOB
#define FAN2_PWM_Pin        GPIO_PIN_7   // TIM4_CH2
#define FAN2_PWM_Port       GPIOB
#define FAN3_PWM_Pin        GPIO_PIN_9   // TIM4_CH4
#define FAN3_PWM_Port       GPIOB

// UART
#define RX_BUFFER_SIZE 64

// Thermistor Constants (B25/85 3950, 10k Nominal)
#define THERM_B_VAL 3950.0f
#define THERM_R_NOM 10000.0f
#define THERM_R_DIV 10000.0f
/* USER CODE END PD */

/* Private macro ------------------------------------------------------------- */
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables --------------------------------------------------------- */
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

TIM_HandleTypeDef htim3;  // Fan 1
TIM_HandleTypeDef htim4;  // Fan 2 & 3
TIM_HandleTypeDef htim8;  // Pump 2
TIM_HandleTypeDef htim15; // Pump 1

UART_HandleTypeDef huart1; // Raspberry Pi CM5

/* USER CODE BEGIN PV */
// UART Data
uint8_t rx_byte;
uint8_t rx_buffer[RX_BUFFER_SIZE];
volatile uint8_t rx_index = 0;
volatile bool command_received = false;

// Timers & Counters
uint32_t last_rpm_calc = 0;
uint32_t last_report_tick = 0;

// Fan Tachometer Data
volatile uint32_t fan1_capture_val = 0;
volatile uint32_t fan2_capture_val = 0;
volatile uint32_t fan3_pulse_count = 0;
uint16_t fan_rpms[3] = {0};

// Peltier State
PeltierZone zone1 = {0, 0, false};
PeltierZone zone2 = {0, 0, false};
/* USER CODE END PV */

/* Private function prototypes ----------------------------------------------- */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM15_Init(void);
static void MX_USART1_UART_Init(void);

/* USER CODE BEGIN PFP */
void ProcessCommand(char* cmd);
void UART_Printf(const char* fmt, ...);
void UpdatePeltierLogic(void);
void CalculateRPMs(void);
uint16_t ReadADC(ADC_HandleTypeDef* hadc, uint32_t channel);
float CalculateThermistorTemp(uint16_t adc_val);
/* USER CODE END PFP */

/* Private user code --------------------------------------------------------- */
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration-------------------------------------------------------- */

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_TIM15_Init();
  MX_USART1_UART_Init();

  /* USER CODE BEGIN 2 */
  
  // 1. Start Fan PWMs (25kHz) - 0% Duty
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); // Fan 1
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2); // Fan 2
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4); // Fan 3

  // 2. Start Pump PWMs (1kHz) - 0% Duty
  HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2); // Pump 1
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);  // Pump 2
  // Important: Advanced Timer TIM8 needs MOE enabled
  __HAL_TIM_MOE_ENABLE(&htim8);

  // 3. Start Tachometer Input Captures
  HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1); // Fan 1
  HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_1); // Fan 2
  // Fan 3 Tach is EXTI (Enabled in GPIO Init)

  // 4. Calibrate ADCs
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);

  // 5. Wake up Motor Drivers
  HAL_GPIO_WritePin(PELT1_nSLEEP_Port, PELT1_nSLEEP_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(PELT2_nSLEEP_Port, PELT2_nSLEEP_Pin, GPIO_PIN_SET);

  // 6. Start UART Listening
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

  UART_Printf("System Ready\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // --- 1. Handle Commands ---
    if (command_received) {
        ProcessCommand((char*)rx_buffer);
        command_received = false;
        rx_index = 0;
        memset(rx_buffer, 0, RX_BUFFER_SIZE);
    }

    // --- 2. Control Logic ---
    UpdatePeltierLogic();
    CalculateRPMs();

    // --- 3. Automatic Reporting (1 Hz) ---
    if (HAL_GetTick() - last_report_tick > 1000) {
        last_report_tick = HAL_GetTick();

        // Read Thermistors
        // T1: PB0 (ADC1_15), T2: PB1 (ADC1_12)
        float t1 = CalculateThermistorTemp(ReadADC(&hadc1, ADC_CHANNEL_15));
        float t2 = CalculateThermistorTemp(ReadADC(&hadc1, ADC_CHANNEL_12));

        // Read Sensors
        // Float: PC12 (Low=Wet), Inductive: PB10 (High=Wet)
        GPIO_PinState water = HAL_GPIO_ReadPin(WATER_SENSOR_Port, WATER_SENSOR_Pin);
        GPIO_PinState inductive = HAL_GPIO_ReadPin(INDUCTIVE_SENS_Port, INDUCTIVE_SENS_Pin);

        // Format: STATUS T1:25 T2:26 H2O:HIGH IND:LOW
        // Note: "H2O:HIGH" means water IS present (Logical high), regardless of pin voltage.
        UART_Printf("STATUS T1:%d T2:%d H2O:%s IND:%s\r\n", 
                    (int)t1, 
                    (int)t2, 
                    (water == GPIO_PIN_RESET) ? "HIGH" : "LOW", // Inverted logic for Pull-Up/Active Low
                    (inductive == GPIO_PIN_SET) ? "HIGH" : "LOW"); // Direct logic for Pull-Down/Active High
    }

    /* USER CODE END WHILE */
  }
  /* USER CODE END 3 */
}

/* ------------------------------------------------------------------------- 
   HARDWARE INITIALIZATION
   ------------------------------------------------------------------------- */

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Configure the main internal regulator output voltage */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;       // 8MHz Crystal
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;   // For USB
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;    // 4MHz
  RCC_OscInitStruct.PLL.PLLN = 85;               // 340MHz
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;    // 170MHz System Clock
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  /** Initializes the CPU, AHB and APB buses clocks */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) Error_Handler();

  /** Initializes the peripherals clocks */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_ADC12;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* --- OUTPUTS (Default LOW) --- */
  HAL_GPIO_WritePin(GPIOA, PELT2_nSLEEP_Pin|PELT1_PH_Pin|PELT1_EN_Pin|PELT1_nSLEEP_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, SOLENOID1_Pin|SOLENOID2_Pin|SWITCH_COM_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, PELT2_PH_Pin|PELT2_EN_Pin, GPIO_PIN_RESET);

  // Peltier 1 Controls + Peltier 2 Sleep
  GPIO_InitStruct.Pin = PELT2_nSLEEP_Pin|PELT1_PH_Pin|PELT1_EN_Pin|PELT1_nSLEEP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // Solenoids & Switch Common
  GPIO_InitStruct.Pin = SOLENOID1_Pin|SOLENOID2_Pin|SWITCH_COM_Pin;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  // Peltier 2 Controls
  GPIO_InitStruct.Pin = PELT2_PH_Pin|PELT2_EN_Pin;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* --- INPUTS (Sensors) --- */
  // Water Contact: Pulled LOW on presence. Default High (Pull-Up).
  GPIO_InitStruct.Pin = WATER_SENSOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  // Inductive Sensor: Pulled HIGH on presence. Default Low (Pull-Down).
  GPIO_InitStruct.Pin = INDUCTIVE_SENS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* --- INPUTS (DRV8701 Open Drain) --- */
  GPIO_InitStruct.Pin = PELT2_nFAULT_Pin|PELT2_SNSOUT_Pin|PELT1_nFAULT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = PELT1_SNSOUT_Pin;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* --- EXTI (Fan 3 Tach) --- */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP; 
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

static void MX_TIM3_Init(void) // Fan 1
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};
  
  // 25kHz PWM: 170MHz / 6800
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.Period = 6799; 
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  HAL_TIM_PWM_Init(&htim3);
  HAL_TIM_IC_Init(&htim3);

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2);

  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 4;
  HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1);

  // GPIO Init
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

static void MX_TIM4_Init(void) // Fans 2 & 3
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.Period = 6799; 
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  HAL_TIM_PWM_Init(&htim4);
  HAL_TIM_IC_Init(&htim4);

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2);
  HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4);

  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 4;
  HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_1);

  // GPIO Init
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

static void MX_TIM15_Init(void) // Pump 1 (1kHz)
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  // 170MHz / 170 = 1MHz Clock. 1MHz / 1000 = 1kHz.
  htim15.Instance = TIM15;
  htim15.Init.Prescaler = 169;
  htim15.Init.Period = 999;
  htim15.Init.CounterMode = TIM_COUNTERMODE_UP;
  HAL_TIM_PWM_Init(&htim15);

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  HAL_TIM_PWM_ConfigChannel(&htim15, &sConfigOC, TIM_CHANNEL_2);

  // GPIO Init
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM15;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

static void MX_TIM8_Init(void) // Pump 2 (1kHz)
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 169;
  htim8.Init.Period = 999;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  HAL_TIM_PWM_Init(&htim8);

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1);

  // GPIO Init
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF4_TIM8;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

static void MX_ADC1_Init(void)
{
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  HAL_ADC_Init(&hadc1);
}

static void MX_ADC2_Init(void)
{
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  HAL_ADC_Init(&hadc2);
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  HAL_UART_Init(&huart1);

  // GPIO AF PC4/PC5
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

/* =================================================================================
   LOGIC & UTILITIES
   ================================================================================= */

void UpdatePeltierLogic(void) {
    uint32_t now = HAL_GetTick();
    const uint32_t PERIOD = 10000; // 10s cycle

    // --- Zone 1 ---
    if (zone1.setting != 0) {
        uint32_t elapsed = (now - zone1.window_start) % PERIOD;
        uint32_t on_time = abs(zone1.setting) * 1000;

        // PH: High = Heat (+), Low = Cool (-)
        HAL_GPIO_WritePin(PELT1_PH_Port, PELT1_PH_Pin, (zone1.setting > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        if (elapsed < on_time) {
            if (!zone1.is_active) {
                HAL_GPIO_WritePin(PELT1_EN_Port, PELT1_EN_Pin, GPIO_PIN_SET);
                zone1.is_active = true;
            }
        } else {
            if (zone1.is_active) {
                HAL_GPIO_WritePin(PELT1_EN_Port, PELT1_EN_Pin, GPIO_PIN_RESET);
                zone1.is_active = false;
            }
        }
    } else {
        HAL_GPIO_WritePin(PELT1_EN_Port, PELT1_EN_Pin, GPIO_PIN_RESET);
        zone1.is_active = false;
    }

    // --- Zone 2 ---
    if (zone2.setting != 0) {
        uint32_t elapsed = (now - zone2.window_start) % PERIOD;
        uint32_t on_time = abs(zone2.setting) * 1000;

        HAL_GPIO_WritePin(PELT2_PH_Port, PELT2_PH_Pin, (zone2.setting > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        if (elapsed < on_time) {
            if (!zone2.is_active) {
                HAL_GPIO_WritePin(PELT2_EN_Port, PELT2_EN_Pin, GPIO_PIN_SET);
                zone2.is_active = true;
            }
        } else {
            if (zone2.is_active) {
                HAL_GPIO_WritePin(PELT2_EN_Port, PELT2_EN_Pin, GPIO_PIN_RESET);
                zone2.is_active = false;
            }
        }
    } else {
        HAL_GPIO_WritePin(PELT2_EN_Port, PELT2_EN_Pin, GPIO_PIN_RESET);
        zone2.is_active = false;
    }
}

void ProcessCommand(char* cmd) {
    char *token = strtok(cmd, " \r\n");
    if (!token) return;

    if (strcmp(token, "ping") == 0) {
        UART_Printf("pong\r\n");
    }
    else if (strcmp(token, "peltier") == 0) {
        int zone = atoi(strtok(NULL, " "));
        char *val_str = strtok(NULL, " ");
        int val = 0;
        if (strcmp(val_str, "off") != 0) val = atoi(val_str);
        
        if (val < -10) val = -10;
        if (val > 10) val = 10;

        if (zone == 1) {
            zone1.setting = val;
            zone1.window_start = HAL_GetTick();
        } else if (zone == 2) {
            zone2.setting = val;
            zone2.window_start = HAL_GetTick();
        }
        UART_Printf("Peltier %d: %d\r\n", zone, val);
    }
    else if (strcmp(token, "pump") == 0) {
        int id = atoi(strtok(NULL, " "));
        char *val_str = strtok(NULL, " ");
        int pct = 0;
        if (strcmp(val_str, "off") != 0) pct = atoi(val_str);
        if (pct > 100) pct = 100;

        uint32_t pulse = pct * 10; // 100% * 10 = 1000 (ARR)
        if (id == 1) __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_2, pulse);
        else if (id == 2) __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, pulse);
        UART_Printf("Pump %d: %d%%\r\n", id, pct);
    }
    else if (strcmp(token, "solenoid") == 0) {
        int id = atoi(strtok(NULL, " "));
        char *state = strtok(NULL, " ");
        bool on = (strcmp(state, "on") == 0);
        
        if (id == 1) HAL_GPIO_WritePin(SOLENOID1_Port, SOLENOID1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
        else if (id == 2) HAL_GPIO_WritePin(SOLENOID2_Port, SOLENOID2_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
        UART_Printf("Solenoid %d: %s\r\n", id, on ? "ON" : "OFF");
    }
    else if (strcmp(token, "fan") == 0) {
        int id = atoi(strtok(NULL, " "));
        int pct = atoi(strtok(NULL, " "));
        if (pct > 100) pct = 100;
        
        uint32_t pulse = (uint32_t)(pct * 67.99f);
        if (id == 1) __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pulse);
        else if (id == 2) __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, pulse);
        else if (id == 3) __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, pulse);
        UART_Printf("Fan %d: %d%%\r\n", id, pct);
    }
    else if (strcmp(token, "getrpm") == 0) {
        int id = atoi(strtok(NULL, " "));
        if (id >= 1 && id <= 3) UART_Printf("%d\r\n", fan_rpms[id-1]);
    }
    else if (strcmp(token, "therm") == 0) {
        int id = atoi(strtok(NULL, " "));
        uint16_t raw = 0;
        // ADC Mapping: T1=PB0(ADC1), T2=PB1(ADC1), T3=PB2(ADC2), T4=PA7(ADC2)
        if (id == 1) raw = ReadADC(&hadc1, ADC_CHANNEL_15);
        else if (id == 2) raw = ReadADC(&hadc1, ADC_CHANNEL_12);
        else if (id == 3) raw = ReadADC(&hadc2, ADC_CHANNEL_12);
        else if (id == 4) raw = ReadADC(&hadc2, ADC_CHANNEL_4);
        
        float temp = CalculateThermistorTemp(raw);
        UART_Printf("T%d: Raw=%d, Temp=%dC\r\n", id, raw, (int)temp);
    }
    else if (strcmp(token, "current") == 0) {
        int id = atoi(strtok(NULL, " "));
        uint16_t raw = 0;
        if (id == 1) raw = ReadADC(&hadc2, ADC_CHANNEL_17); // PA4
        else if (id == 2) raw = ReadADC(&hadc1, ADC_CHANNEL_2); // PA1
        UART_Printf("I%d: %d\r\n", id, raw);
    }
    else if (strcmp(token, "snsout") == 0) {
        int id = atoi(strtok(NULL, " "));
        GPIO_PinState state = GPIO_PIN_SET;
        if (id == 1) state = HAL_GPIO_ReadPin(PELT1_SNSOUT_Port, PELT1_SNSOUT_Pin);
        else if (id == 2) state = HAL_GPIO_ReadPin(PELT2_SNSOUT_Port, PELT2_SNSOUT_Pin);
        UART_Printf("%s\r\n", (state == GPIO_PIN_RESET) ? "ACTIVE" : "INACTIVE");
    }
    else if (strcmp(token, "water_level") == 0) {
        GPIO_PinState s = HAL_GPIO_ReadPin(INDUCTIVE_SENS_Port, INDUCTIVE_SENS_Pin);
        UART_Printf("%s\r\n", (s == GPIO_PIN_SET) ? "HIGH" : "LOW");
    }
    else if (strcmp(token, "float_valve") == 0) {
        GPIO_PinState s = HAL_GPIO_ReadPin(WATER_SENSOR_Port, WATER_SENSOR_Pin);
        UART_Printf("%s\r\n", (s == GPIO_PIN_RESET) ? "HIGH" : "LOW");
    }
}

void UART_Printf(const char* fmt, ...) {
    char buf[128];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
}

uint16_t ReadADC(ADC_HandleTypeDef* hadc, uint32_t channel) {
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = channel;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
    sConfig.SingleDiff = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    
    if (HAL_ADC_ConfigChannel(hadc, &sConfig) != HAL_OK) return 0;

    HAL_ADC_Start(hadc);
    HAL_ADC_PollForConversion(hadc, 10);
    uint16_t val = HAL_ADC_GetValue(hadc);
    HAL_ADC_Stop(hadc);
    return val;
}

float CalculateThermistorTemp(uint16_t adc_val) {
    if (adc_val == 0 || adc_val == 4095) return 0.0f;
    float R_ntc = THERM_R_DIV * ((4095.0f / (float)adc_val) - 1.0f);
    float temp_k = 1.0f / ((1.0f/298.15f) + (1.0f/THERM_B_VAL) * log(R_ntc/THERM_R_NOM));
    return temp_k - 273.15f;
}

void CalculateRPMs(void) {
    uint32_t now = HAL_GetTick();
    if (now - last_rpm_calc < 1000) return;
    
    fan_rpms[2] = (fan3_pulse_count * 30); // Fan 3 is EXTI based, 1 pulse per revolution
    fan3_pulse_count = 0;

    // Fan 1 & 2 are TIM Input Capture based. Frequency = Clock / (CaptureValue * Prescaler)
    // RPM = (Frequency * 60) / PulsesPerRevolution
    // For TIM3/TIM4, Clock = 170MHz, Prescaler = 0, PulsesPerRevolution = 1
    // RPM = (170,000,000 / CaptureValue) * 60 / 1
    // RPM = 10,200,000,000 / CaptureValue
    // Simplified: RPM = (170,000,000 / CaptureValue) * 30 (since we want RPM, not RPS, and the timer period is 10000)
    if (fan1_capture_val > 0) fan_rpms[0] = (uint16_t)((170000000.0f / fan1_capture_val) * 30.0f);
    else fan_rpms[0] = 0;
    fan1_capture_val = 0; 

    if (fan2_capture_val > 0) fan_rpms[1] = (uint16_t)((170000000.0f / fan2_capture_val) * 30.0f);
    else fan_rpms[1] = 0;
    fan2_capture_val = 0;

    last_rpm_calc = now;
}

/* --- INTERRUPTS --- */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        if (rx_byte == '\n' || rx_byte == '\r') {
            rx_buffer[rx_index] = '\0';
            if (rx_index > 0) command_received = true;
            rx_index = 0;
        } else {
            if (rx_index < RX_BUFFER_SIZE - 1) rx_buffer[rx_index++] = rx_byte;
        }
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_13) { // Fan 3 Tach
        fan3_pulse_count++;
    }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM3) { // Fan 1 Tach
        static uint32_t last = 0;
        uint32_t current = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
        fan1_capture_val = (current > last) ? (current - last) : ((0xFFFFFFFF - last) + current);
        last = current;
    }
    else if (htim->Instance == TIM4) { // Fan 2 Tach
        static uint32_t last = 0;
        uint32_t current = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
        fan2_capture_val = (current > last) ? (current - last) : ((0xFFFFFFFF - last) + current);
        last = current;
    }
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {}
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif /* USE_FULL_ASSERT */