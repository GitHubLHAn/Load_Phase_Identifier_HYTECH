/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "LoRa.h"
#include <string.h>

#include <stdio.h>
#include <stdbool.h>

#include "flash.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ON_LED_DEBUG( )	HAL_GPIO_WritePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin, GPIO_PIN_SET)
#define OFF_LED_DEBUG( )	HAL_GPIO_WritePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin, GPIO_PIN_RESET)
#define TOGGLE_LED_DEBUG( )	HAL_GPIO_TogglePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin)

#define ON_LED_PA( )	HAL_GPIO_WritePin(LED_PA_GPIO_Port, LED_PA_Pin, GPIO_PIN_SET);
#define OFF_LED_PA( )	HAL_GPIO_WritePin(LED_PA_GPIO_Port, LED_PA_Pin, GPIO_PIN_RESET);

#define ON_LED_PB( )	HAL_GPIO_WritePin(LED_PB_GPIO_Port, LED_PB_Pin, GPIO_PIN_SET);
#define OFF_LED_PB( )	HAL_GPIO_WritePin(LED_PB_GPIO_Port, LED_PB_Pin, GPIO_PIN_RESET);

#define ON_LED_PC( )	HAL_GPIO_WritePin(LED_PC_GPIO_Port, LED_PC_Pin, GPIO_PIN_SET);
#define OFF_LED_PC( )	HAL_GPIO_WritePin(LED_PC_GPIO_Port, LED_PC_Pin, GPIO_PIN_RESET);

// Buzzer active
#define BUZZER_ON()  HAL_GPIO_WritePin(MCU_BUZZER_GPIO_Port, MCU_BUZZER_Pin, GPIO_PIN_SET);
#define BUZZER_OFF()  HAL_GPIO_WritePin(MCU_BUZZER_GPIO_Port, MCU_BUZZER_Pin, GPIO_PIN_RESET);

#define MA_SIZE_PHASE_ZC 5

#define CYCLE_GRID 20000

#define ADC_VREF_V       3.3f
#define ADC_MAX_CODE     4095.0f
#define GRID_RTD         800000.0f
#define GRID_KAMP        2468.0f
#define VOLTS_PER_COUNT  ((ADC_VREF_V / ADC_MAX_CODE) * (GRID_RTD / GRID_KAMP))
#define ZC_THRESHOLD_V   6.0f
#define RANGE_GRID_L 19000        // 5%
#define RANGE_GRID_H 21000

#define TIME_DET_PHASE 100   // 2s
#define LOSS_GRID_TIMEOUT 1000   //   100ms/0.1ms = 1000
#define TIME_SEND_CYCLE   1500000   // 1.5s


typedef struct
{
    uint16_t buf[MA_SIZE_PHASE_ZC];
    uint32_t sum;
    uint8_t index;
} MA_Filter_t;

typedef enum
{
  MODE_OFF = 0,
  MODE_STS_1 = 1,
  MODE_STS_2 = 2,

  MODE_SET_FLASH_1 = 3,
  MODE_FLASH_1 = 4,

  MODE_SET_FLASH_2 = 5,
  MODE_FLASH_2 = 6,
}MODE_LED_e;

typedef enum
{
  BUZZER_OFF = 0,
  BUZZER_ON = 1,
  BUZZER_SET_TRIGGER_PIP = 2,
  BUZZER_TRIGGER_PIP = 3,
}MODE_BUZZER_e;

typedef enum
{
  WAIT_NEG = 1,
  WAIT_ZC_UP = 2,
  WAIT_POS_CONFIRM = 3,
  LOSS_GRID = 4,
}MODE_DETECT_e;

typedef struct {
  volatile uint16_t* adc_raw_ptr;       // Trỏ tới adc_raw[x]
  MA_Filter_t filter;         // Trỏ tới bộ lọc tương ứng
  uint16_t zero_val;     // Giá trị ZERO_PX
  volatile bool phase_detected;
  volatile bool zc_valid;
  bool has_previous;
  uint32_t prev_crossing;
  volatile float p_cur;
  volatile float p_prev;
  volatile uint16_t cnt_detect;
  volatile uint32_t pending_zc;
  volatile uint32_t last_zc;
  volatile uint32_t interval_zc;
  volatile bool has_new_edge;          // Cờ báo hiệu có cạnh lên mới cho Main xử lý

  volatile MODE_DETECT_e mode_det;
  volatile uint16_t cnt_det_loss_grid;
} Phase_Data_t;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */

uint8_t flag_setID = 0;
uint16_t newIDset = 0;

// Count variables and flags
uint32_t tick_master = 0;
volatile uint32_t cnt_send_cmd = 0;
volatile uint32_t ovf_tim3 = 0;

uint32_t cycle_send = TIME_SEND_CYCLE/50;    

volatile uint8_t flag_cnt_50us = 0;
volatile bool flag_enable_zc = false;

// LED
volatile MODE_LED_e mode_led = MODE_OFF;
volatile uint16_t cnt_handle_led = 0;

//BUZZER PASSIVE
volatile MODE_BUZZER_e mode_buzzer = BUZZER_OFF;
volatile uint16_t cnt_handle_buzzer = 0;

//LoRa variables
LoRa vLoRa;
uint16_t config_lora = 0xFA;

uint8_t TX_Lora_buff[12];
uint8_t RX_LoRa_buff[12];

uint8_t send_ok = 0;
uint16_t cnt_sendOK = 0;
uint16_t cnt_recOK = 0;
volatile uint16_t num_RX_irq_LoRa = 0;
volatile bool flag_Lora_Rx = false;
volatile bool flag_send_lora = false;

// Phase variables	
Phase_Data_t phaseA, phaseB, phaseC;

volatile uint8_t offsetB_100us, offsetC_100us;
		
// ADC measurement variables
volatile uint16_t adc_raw[3];

// For calib ADC at zeropoint
uint8_t flag_get_zero = 0;

// For logging
uint32_t stt = 0;
uint8_t flag_tx_log = 0;
uint32_t cnt_log = 0;
char uart_tx_log[100];


// temp variables


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */



/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Set_ID(void);
void Get_Offset(void);
void Handle_LED(void);
void Handle_Buzzer(void);
void Handle_LoRa_TX(void);
void OFF_LED_STATUS(void);
void ON_LED_STATUS_1(void);
void ON_LED_STATUS_2(void);
void MA_Init(MA_Filter_t *f, uint16_t init_value);
uint32_t MA_UpdateSum(MA_Filter_t *f, uint16_t sample);

uint32_t GetTimeUs(){
  uint32_t ovf1, ovf2;
  uint32_t cnt;

  do {
    ovf1 = ovf_tim3;
    cnt = TIM3->CNT;
    ovf2 = ovf_tim3;
  } while (ovf1 != ovf2); // Guard against rollover during reading

  return (ovf1 << 16) + cnt;
}

void Phase_init(Phase_Data_t* p_data, volatile  uint16_t* adc_raw_ptr, uint16_t zero_val){
    p_data->adc_raw_ptr = adc_raw_ptr;
    p_data->zero_val = zero_val;
    p_data->p_cur = 0.0f;
    p_data->p_prev = 0.0f;
    p_data->cnt_detect = 0;
    p_data->pending_zc = 0U;
    p_data->last_zc = 0;
    p_data->interval_zc = 0;
    p_data->phase_detected = false;
    p_data->zc_valid = false;
    p_data->has_previous = false;
    p_data->prev_crossing = 0U;
    p_data->has_new_edge = false;
    MA_Init(&p_data->filter, zero_val);

    p_data->mode_det = WAIT_NEG;
    p_data->cnt_det_loss_grid = 0;
}

static inline void Process_Phase_ZC(Phase_Data_t *phase, uint32_t now_time)
{
    /* Subtract the ADC offset before scaling the five-sample mean.
       Keep the full sum to preserve fractional counts near zero. */
    int32_t sum = (int32_t)MA_UpdateSum(&phase->filter, *phase->adc_raw_ptr);
    int32_t centered = sum - (int32_t)phase->zero_val * MA_SIZE_PHASE_ZC;
    phase->p_cur = (float)centered * (VOLTS_PER_COUNT / MA_SIZE_PHASE_ZC);

    if (phase->has_previous || phase->mode_det != WAIT_NEG)
    {
      if (++phase->cnt_det_loss_grid >= LOSS_GRID_TIMEOUT)
        phase->mode_det = LOSS_GRID;
    }
    else
      phase->cnt_det_loss_grid = 0;

    switch(phase->mode_det)
    {
      case WAIT_NEG:
        if (phase->p_cur < -ZC_THRESHOLD_V)
          phase->mode_det = WAIT_ZC_UP;
        break;

      case WAIT_ZC_UP:
        if (phase->p_prev <= 0.0f && phase->p_cur > 0.0f)
        {
          phase->pending_zc = now_time;
          phase->mode_det = WAIT_POS_CONFIRM;
        }
        break;

      case WAIT_POS_CONFIRM:
        if (phase->p_cur <= 0.0f)
        {
          /* Cancel a false crossing; wait for the next rising edge. */
          phase->pending_zc = 0U;
          phase->mode_det = WAIT_ZC_UP;
        }
        break;

      case LOSS_GRID:
        Phase_init(phase, phase->adc_raw_ptr, phase->zero_val);
        return;
    }
    phase->p_prev = phase->p_cur;

    /* A single sample may cross both zero and the positive threshold. */
    if (phase->mode_det != WAIT_POS_CONFIRM || phase->p_cur < ZC_THRESHOLD_V)
      return;

    /* Mark the first filtered A sample at +6 V for a pending TX. */
    bool trigger = (phase == &phaseA && flag_enable_zc &&
                    !(GEN_TRIGGER_GPIO_Port->ODR & GEN_TRIGGER_Pin));
    if (trigger)
      HAL_GPIO_WritePin(GEN_TRIGGER_GPIO_Port, GEN_TRIGGER_Pin, GPIO_PIN_SET);

    uint32_t zc = phase->pending_zc;
    phase->pending_zc = 0U;
    phase->mode_det = WAIT_NEG;

    /* Keep the previous crossing separate from the last valid timestamp. */
    uint32_t interval = zc - phase->prev_crossing;
    bool had_previous = phase->has_previous;
    phase->prev_crossing = zc;
    phase->has_previous = true;

    if (!had_previous || interval < RANGE_GRID_L || interval > RANGE_GRID_H)
    {
      if (trigger)
        HAL_GPIO_WritePin(GEN_TRIGGER_GPIO_Port, GEN_TRIGGER_Pin, GPIO_PIN_RESET);
      phase->cnt_detect = 0;
      phase->zc_valid = false;
      phase->has_new_edge = false;
      return;
    }

    phase->cnt_det_loss_grid = 0;
    phase->interval_zc = interval;
    phase->last_zc = zc;
    phase->zc_valid = true;

    if (!phase->phase_detected && ++phase->cnt_detect == TIME_DET_PHASE)
    {
      phase->phase_detected = true;
      mode_buzzer = BUZZER_SET_TRIGGER_PIP;
    }
    phase->has_new_edge = phase->phase_detected && phase->zc_valid;
    if (trigger && !phase->has_new_edge)
      HAL_GPIO_WritePin(GEN_TRIGGER_GPIO_Port, GEN_TRIGGER_Pin, GPIO_PIN_RESET);
}

/* Forward offset (phase_zc - t0) mod T, for nearby 32-bit timestamps. */
static inline uint16_t PhaseOffsetUs(uint32_t t0, uint32_t phase_zc)
{
    uint32_t age = t0 - phase_zc;
    /* A later crossing may already be confirmed while A waits for +6 V. */
    if (age > INT32_MAX)
        return (uint16_t)((phase_zc - t0) % CYCLE_GRID);

    uint32_t remainder = age % CYCLE_GRID;
    return (uint16_t)(remainder == 0U ? 0U : CYCLE_GRID - remainder);
}

/* Valid offsets occupy 0..199. Reserve 0xFF for a missing crossing. */
static inline uint8_t EncodePhaseOffset(uint32_t t0, const Phase_Data_t *phase)
{
    if (!phase->phase_detected || !phase->zc_valid)
        return 0xFFU;
    return (uint8_t)(PhaseOffsetUs(t0, phase->last_zc) / 100U);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1) //50us
  {
    if(phaseA.phase_detected) cnt_send_cmd++;
    else cnt_send_cmd = 0;
    cnt_handle_led++;
    cnt_handle_buzzer++;

		if(++flag_cnt_50us >= 2)    //100us
    {
      uint32_t now_time = GetTimeUs();
      flag_cnt_50us = 0;

      Process_Phase_ZC(&phaseA, now_time);
      bool send_now = flag_enable_zc && phaseA.has_new_edge;
      if (send_now) flag_enable_zc = false;
      phaseA.has_new_edge = false;

      Process_Phase_ZC(&phaseB, now_time);
      Process_Phase_ZC(&phaseC, now_time);

      if (send_now)
      {
        offsetB_100us = EncodePhaseOffset(phaseA.last_zc, &phaseB);
        offsetC_100us = EncodePhaseOffset(phaseA.last_zc, &phaseC);
        flag_send_lora = true;
      }
      phaseB.has_new_edge = false;
      phaseC.has_new_edge = false;
    }
  }

  if(htim->Instance == TIM3)
  {
    ovf_tim3++;
  }
}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
	{
		/* Prevent unused argument(s) compilation warning */
		UNUSED(GPIO_Pin);

//		if(GPIO_Pin == vLoRa.DIO0_pin)
//		{
//			num_RX_irq_LoRa++;
//			flag_Lora_Rx = 1;	 
//		}	
	}


static void WaitForSetID(void)
{
    // LoRa_receive truncates to buffer size. Byte 6 rejects oversized frames.
    uint8_t rx[6];
    ON_LED_PA(); ON_LED_PB(); ON_LED_PC();HAL_Delay(100);
    LoRa_write(&vLoRa, RegIrqFlags, 0xFFU);
    LoRa_startReceiving(&vLoRa);
    while (1) {
        if (HAL_GetTick() & 256U) { ON_LED_STATUS_1(); }
        else { OFF_LED_STATUS(); }

        uint8_t irq = LoRa_read(&vLoRa, RegIrqFlags);
        if (irq & 0x40U) { // RxDone
            uint8_t len = LoRa_receive(&vLoRa, rx, sizeof rx);
            if (!(irq & 0x20U) && len == 5U && rx[0] == 0xACU && rx[1] == 0xCAU &&
                rx[4] == (uint8_t)(rx[0] + rx[1] + rx[2] + rx[3])) {
                newIDset = ((uint16_t)rx[2] << 8) | rx[3];
                flag_setID = 1U;
                break;
            }
        }
        HAL_Delay(2);
    }
    LoRa_gotoMode(&vLoRa, STNBY_MODE);
    ON_LED_PA(); ON_LED_PB(); ON_LED_PC();
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  bool waitForID = Flash_Boot_Begin();
  ON_LED_DEBUG();
  ON_LED_STATUS_1();
	
	ON_LED_PA();
  ON_LED_PB();
  ON_LED_PC();

	Lora_Init(&vLoRa, &hspi1, 922);
	LoRa_reset(&vLoRa);
	config_lora = LoRa_Config(&vLoRa);
	
	while(config_lora!=0x00C8){
		ON_LED_DEBUG(); 
    Lora_Init(&vLoRa, &hspi1, 922);
	  LoRa_reset(&vLoRa);
    config_lora = LoRa_Config(&vLoRa);
		OFF_LED_DEBUG();
		HAL_Delay(15);
	}
  if (waitForID) WaitForSetID();
  // Config Lora ok
  OFF_LED_DEBUG();
  OFF_LED_STATUS();
	
	Load_Infor_Func();
	
	Phase_init(&phaseA, &adc_raw[0], vInfor_cache.zero_pA);
  Phase_init(&phaseB, &adc_raw[1], vInfor_cache.zero_pB);
  Phase_init(&phaseC, &adc_raw[2], vInfor_cache.zero_pC);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)&adc_raw, 3);

  BUZZER_ON(); HAL_Delay(60);
	BUZZER_OFF(); HAL_Delay(200);
  OFF_LED_PA();
	BUZZER_ON(); HAL_Delay(60);
	BUZZER_OFF(); HAL_Delay(200);
  OFF_LED_PB();
	BUZZER_ON(); HAL_Delay(60);
	BUZZER_OFF(); HAL_Delay(200);
  OFF_LED_PC();

  Flash_Boot_Complete();
  HAL_TIM_Base_Start_IT(&htim1);
  HAL_TIM_Base_Start_IT(&htim3);

  uint16_t cnt_get_zero = 0;
	while(HAL_GPIO_ReadPin(SET_MODE_GPIO_Port, SET_MODE_Pin) == GPIO_PIN_RESET){
		if(++cnt_get_zero == 3000){
			flag_get_zero = true;
			break;
		}
	}
  HAL_GPIO_WritePin(GEN_TRIGGER_GPIO_Port, GEN_TRIGGER_Pin, GPIO_PIN_RESET);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		tick_master++;
		
    // Set Flag send command to LoRa module
		if(cnt_send_cmd >= cycle_send){
			cnt_send_cmd = 0;
			//HAL_GPIO_TogglePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin);
      flag_enable_zc = true;
    }

    // Send Lora data ------------------------------------------------------------------
		Handle_LoRa_TX();

    // Handle LED status
    Handle_LED();

    // Handle Buzzer
    Handle_Buzzer();

    // Get offset for ADC measurement
    Get_Offset();
		
		// Set ID
		Set_ID();
		
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 49;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 500000;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, NSS_Pin|GEN_TRIGGER_Pin|MCU_BUZZER_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, RF_RESET_Pin|LED_PA_Pin|LED_PB_Pin|LED_PC_Pin
                          |LED_STATUS_MASTER_2_Pin|LED_STATUS_MASTER_1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_DEBUG_ON_BOARD_Pin */
  GPIO_InitStruct.Pin = LED_DEBUG_ON_BOARD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_DEBUG_ON_BOARD_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : NSS_Pin GEN_TRIGGER_Pin MCU_BUZZER_Pin */
  GPIO_InitStruct.Pin = NSS_Pin|GEN_TRIGGER_Pin|MCU_BUZZER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : RF_RESET_Pin LED_PA_Pin LED_PB_Pin LED_PC_Pin
                           LED_STATUS_MASTER_2_Pin LED_STATUS_MASTER_1_Pin */
  GPIO_InitStruct.Pin = RF_RESET_Pin|LED_PA_Pin|LED_PB_Pin|LED_PC_Pin
                          |LED_STATUS_MASTER_2_Pin|LED_STATUS_MASTER_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : DIO0_Pin */
  GPIO_InitStruct.Pin = DIO0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(DIO0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SET_MODE_Pin */
  GPIO_InitStruct.Pin = SET_MODE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SET_MODE_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void Get_Offset(void)
{  
  if(flag_get_zero == 0) return;
	flag_get_zero = 0;
  
  uint32_t sumA = 0;
  uint32_t sumB = 0;
  uint32_t sumC = 0;

  for(int i=0; i<1000; i++)
  {
    sumA += adc_raw[0];
    sumB += adc_raw[1];
    sumC += adc_raw[2];
    HAL_Delay(1);
  }

  uint16_t offset_pA = sumA / 1000;
  uint16_t offset_pB = sumB / 1000;
  uint16_t offset_pC = sumC / 1000;
	
  vInfor_cache.zero_pA = offset_pA;
  vInfor_cache.zero_pB = offset_pB;
  vInfor_cache.zero_pC = offset_pC;
  if(Update_NEW_Infor() == UPDATE_SUCCESS){
    mode_buzzer = BUZZER_ON;
  }else{
    while(1){
      ON_LED_PA();ON_LED_PB();ON_LED_PC();BUZZER_ON();
      HAL_Delay(100);
      OFF_LED_PA();OFF_LED_PB();OFF_LED_PC();BUZZER_OFF();
      HAL_Delay(100);
    }
  }
}

void Set_ID(void)
{  
  if(flag_setID == 0) return;
	flag_setID = 0;
  
  vInfor_cache.id = newIDset;
  if(Update_NEW_Infor() == UPDATE_SUCCESS){
    mode_buzzer = BUZZER_ON;
  }else{
    while(1){
      ON_LED_PA();ON_LED_PB();ON_LED_PC();BUZZER_ON();
      HAL_Delay(100);
      OFF_LED_PA();OFF_LED_PB();OFF_LED_PC();BUZZER_OFF();
      HAL_Delay(100);
    }
  }
}

void OFF_LED_STATUS(void)
{
  HAL_GPIO_WritePin(LED_STATUS_MASTER_1_GPIO_Port, LED_STATUS_MASTER_1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_STATUS_MASTER_2_GPIO_Port, LED_STATUS_MASTER_2_Pin, GPIO_PIN_RESET);
}

void ON_LED_STATUS_1(void)
{
  HAL_GPIO_WritePin(LED_STATUS_MASTER_1_GPIO_Port, LED_STATUS_MASTER_1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_STATUS_MASTER_2_GPIO_Port, LED_STATUS_MASTER_2_Pin, GPIO_PIN_RESET);
}

void ON_LED_STATUS_2(void)
{
  HAL_GPIO_WritePin(LED_STATUS_MASTER_1_GPIO_Port, LED_STATUS_MASTER_1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_STATUS_MASTER_2_GPIO_Port, LED_STATUS_MASTER_2_Pin, GPIO_PIN_SET);
}

void Handle_LED(void)
{
  if(phaseA.phase_detected){ON_LED_PA();}
	else{OFF_LED_PA();}	
	
	if(phaseB.phase_detected){ON_LED_PB();}
	else{OFF_LED_PB();}	
	
	if(phaseC.phase_detected){ON_LED_PC();}
	else{OFF_LED_PC();}	

  switch(mode_led)
  {
    case MODE_OFF:
      OFF_LED_STATUS();
      break;
    case MODE_STS_1:
      ON_LED_STATUS_1();
      break;
    case MODE_STS_2:
      ON_LED_STATUS_2();
      break;
    case MODE_SET_FLASH_1:
      cnt_handle_led = 0;
      ON_LED_STATUS_1();
      mode_led = MODE_FLASH_1;
      break;
    case MODE_FLASH_1:
      if(cnt_handle_led >= 600){			// 30ms
        cnt_handle_led = 0;
        mode_led = MODE_OFF;      
      }
      break;
    case MODE_SET_FLASH_2:
      cnt_handle_led = 0;
      ON_LED_STATUS_2();
      mode_led = MODE_FLASH_2;
      break;
    case MODE_FLASH_2:
      if(cnt_handle_led >= 600){			// 30ms
        cnt_handle_led = 0;
        mode_led = MODE_OFF;      
      }
      break;
    default:
      break;     
  }
}

void Handle_Buzzer(void)
{
  switch(mode_buzzer)
  {
    case BUZZER_OFF:
      BUZZER_OFF();
      break;
    case BUZZER_ON:
			BUZZER_ON();
      break;
    case BUZZER_SET_TRIGGER_PIP:
      // Initialize pip mode
      cnt_handle_buzzer = 0;
			BUZZER_ON();
      mode_buzzer = BUZZER_TRIGGER_PIP;
      break;
    case BUZZER_TRIGGER_PIP:
      if(cnt_handle_buzzer >= 3000)					// 3000*0.00005
      {
        mode_buzzer = BUZZER_OFF;
      }
      break;
    default:
      break;
  }
}

void Handle_LoRa_TX(void)
{
	if(!flag_send_lora) return;
	flag_send_lora = false;

	TX_Lora_buff[0] = (vInfor_cache.id >> 8) & 0xFF;
	TX_Lora_buff[1] = (vInfor_cache.id) & 0xFF;
	TX_Lora_buff[2] = offsetB_100us;
	TX_Lora_buff[3] = offsetC_100us;
	TX_Lora_buff[4] = TX_Lora_buff[0] + TX_Lora_buff[1] + TX_Lora_buff[2] + TX_Lora_buff[3];
								
	send_ok = LoRa_transmit(&vLoRa, (uint8_t*)TX_Lora_buff, 5, 10000000);
  HAL_GPIO_WritePin(GEN_TRIGGER_GPIO_Port, GEN_TRIGGER_Pin, GPIO_PIN_RESET);
	if(send_ok == 1){
		cnt_sendOK++;
		mode_led = MODE_SET_FLASH_1;
		//mode_buzzer = BUZZER_SET_TRIGGER_PIP;
	}
}

void MA_Init(MA_Filter_t *f, uint16_t init_value)
{
    f->sum = 0;
    f->index = 0;

    for(int i=0; i<MA_SIZE_PHASE_ZC; i++)
    {
        f->buf[i] = init_value;
        f->sum += init_value;
    }
}

uint32_t MA_UpdateSum(MA_Filter_t *f, uint16_t sample)
{
    f->sum -= f->buf[f->index];
    f->buf[f->index] = sample;
    f->sum += sample;
    f->index++;
    if(f->index >= MA_SIZE_PHASE_ZC)
        f->index = 0;
    return f->sum;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
