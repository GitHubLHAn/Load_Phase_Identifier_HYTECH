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

#include "flash.h"

#include <string.h>

#include <stdio.h>

#include <stdbool.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

//#define DEBUG

#define ON_LED_DEBUG( )	HAL_GPIO_WritePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin, GPIO_PIN_SET)
#define OFF_LED_DEBUG( )	HAL_GPIO_WritePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin, GPIO_PIN_RESET)

#define ON_LED_PA( )	HAL_GPIO_WritePin(LED_PA_GPIO_Port, LED_PA_Pin, GPIO_PIN_SET);
#define OFF_LED_PA( )	HAL_GPIO_WritePin(LED_PA_GPIO_Port, LED_PA_Pin, GPIO_PIN_RESET);

#define ON_LED_PB( )	HAL_GPIO_WritePin(LED_PB_GPIO_Port, LED_PB_Pin, GPIO_PIN_SET);
#define OFF_LED_PB( )	HAL_GPIO_WritePin(LED_PB_GPIO_Port, LED_PB_Pin, GPIO_PIN_RESET);

#define ON_LED_PC( )	HAL_GPIO_WritePin(LED_PC_GPIO_Port, LED_PC_Pin, GPIO_PIN_SET);
#define OFF_LED_PC( )	HAL_GPIO_WritePin(LED_PC_GPIO_Port, LED_PC_Pin, GPIO_PIN_RESET);

// Buzzer active
#define BUZZER_ON()  HAL_GPIO_WritePin(MCU_BUZZER_GPIO_Port, MCU_BUZZER_Pin, GPIO_PIN_SET);
#define BUZZER_OFF()  HAL_GPIO_WritePin(MCU_BUZZER_GPIO_Port, MCU_BUZZER_Pin, GPIO_PIN_RESET);

#define MA_SIZE_MAX     100
#define MA_SIZE_PHASE_ZC  5
#define MA_SIZE_BAT       8
#define MA_SIZE_GRID_CYCLE 50U

#define MAX_SIZE_LORA 12

// #define ZERO_PS 1978

/* Example only: calibrate from master A crossing to validated rx_time. */
#define CYCLE_GRID 20000U  /* Nominal period for the fixed acceptance limit. */
#define MAX_PHASE_ERROR_US (CYCLE_GRID / 6U)
#define DELAY_REFERENCE_US 921600UL  // 922930UL

#define ADC_VREF_V       3.3f
#define ADC_MAX_CODE     4095.0f
#define GRID_RTD         800000.0f
#define GRID_KAMP        2468.0f
#define VOLTS_PER_COUNT  ((ADC_VREF_V / ADC_MAX_CODE) * (GRID_RTD / GRID_KAMP))
#define ZC_THRESHOLD_V   6.0f
#define RANGE_GRID_L 19000
#define RANGE_GRID_H 21000

#define TIME_DET_PHASE 50   //      50*20ms = 1s, after 1s, phase detected is accepted
#define LOSS_GRID_TIMEOUT 1000   //   100ms/0.1ms = 1000
#define NO_GRID_STANDBY_TIMEOUT_MS (30UL * 60UL * 1000UL)

#define BATTERY_LOW   9.6f
#define BATTERY_FULL  12.2f
#define V_CHARGER_ON 0.2f
#define V_CHARGER_OFF 0.2f

typedef struct
{
    uint16_t buf[MA_SIZE_MAX];
    uint32_t sum;
    uint8_t index;
    uint16_t size;
} MA_Filter_t;

typedef enum
{
  MODE_IDLE = 0xFF,
  MODE_OFF = 0,
  MODE_STS_G = 1,
  MODE_STS_R = 2,

  MODE_SET_FLASH_G = 3,
  MODE_FLASH_G = 4,

  MODE_SET_FLASH_R = 5,
  MODE_FLASH_R = 6,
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
  NORMAL = 0,
  BAT_LOW = 1,
  ON_CHARGE = 2,
}SLAVE_STATUS_e;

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

typedef struct {
    volatile uint16_t* adc_raw_ptr;
    MA_Filter_t filter;
    float vBat_raw, vBat_filtered, vBat_last;
    uint16_t adc_filterd;

    uint16_t cnt_low_bat;
    uint16_t cnt_full_bat;

    uint32_t last_time;
    uint32_t interval_time;
    uint32_t now_time;
}Battery_Data_t;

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

uint32_t tick_slave = 0;
static volatile uint8_t rx_trigger_ticks;  /* TIM1 ticks of 50 us */
volatile uint32_t last_phase_active = 0;

volatile uint32_t ovf_tim3 = 0;
volatile uint8_t flag_cnt_50us = 0;

// LED
volatile MODE_LED_e mode_led = MODE_IDLE;
volatile uint16_t cnt_handle_led = 0;

//BUZZER
volatile MODE_BUZZER_e mode_buzzer = BUZZER_OFF;
volatile uint16_t cnt_handle_buzzer = 0;

//LoRa variables
LoRa vLoRa;
uint16_t config_lora = 0xFA;

uint8_t TX_Lora_buff[MAX_SIZE_LORA];
uint8_t RX_LoRa_buff[MAX_SIZE_LORA];

uint8_t rec_ok = 0;
uint16_t cnt_recOK = 0;
volatile uint16_t num_RX_irq_LoRa = 0;
volatile bool flag_Lora_Rx = false;

SLAVE_STATUS_e slave_status = NORMAL;

// Phase variables	
static MA_Filter_t grid_cycle_filter;
volatile uint16_t grid_cycle_count;
volatile float grid_cycle_us;
volatile float grid_frequency_hz;
volatile bool grid_cycle_valid;

Phase_Data_t phaseS;
static volatile uint32_t load_loss_count;

// ADC measurement variables
volatile uint16_t adc_raw[2];

// Battery measurement
Battery_Data_t battery;

// For logging
uint8_t flag_tx_log = 0;
char uart_tx_log[100];
uint32_t stt = 0;

// Other variables

uint32_t rx_time = 0;
uint32_t deltaT_mod = 0, deltaT_div = 0;
volatile uint32_t match_period_us;  /* Last period used for phase matching. */


					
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
void Set_ID(void);
void Check_Setup(void);
void Handle_LED(void);
void Handle_Buzzer(void);
void Battery_Handle(Battery_Data_t *pBat);
void Handle_LoRa_RX(void);
void Sleep_MCU_Handle(void);
void OFF_LED_STATUS(void);
void ON_LED_STATUS_G(void);
void ON_LED_STATUS_R(void);
void MA_Init(MA_Filter_t *f, uint16_t init_value, uint16_t sizeMA);
static uint32_t MA_UpdateSum(MA_Filter_t *f, uint16_t sample);
uint16_t MA_Update(MA_Filter_t *f, uint16_t sample);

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

static void ResetGridCycle(void)
{
    grid_cycle_valid = false;
    grid_cycle_count = 0U;
    grid_cycle_us = 0.0f;
    grid_frequency_hz = 0.0f;
    MA_Init(&grid_cycle_filter, 0U, MA_SIZE_GRID_CYCLE);
}

/* Calculate the moving average grid period for phase matching. */
static void UpdateGridCycle(uint32_t interval_us)
{
    uint32_t sum = MA_UpdateSum(&grid_cycle_filter, (uint16_t)interval_us);
    if (grid_cycle_count < MA_SIZE_GRID_CYCLE)
        ++grid_cycle_count;

    float period_us = (float)sum / (float)grid_cycle_count;
    grid_cycle_us = period_us;
    grid_frequency_hz = 1000000.0f / period_us;
    grid_cycle_valid = (grid_cycle_count == MA_SIZE_GRID_CYCLE);
}

void Phase_init(Phase_Data_t* p_data, volatile  uint16_t* adc_raw_ptr, uint16_t zero_val){
    p_data->adc_raw_ptr = adc_raw_ptr;
    p_data->zero_val = zero_val;
    p_data->p_cur = 0;
    p_data->p_prev = 0;
    p_data->cnt_detect = 0;
    p_data->pending_zc = 0U;
    p_data->last_zc = 0;
    p_data->interval_zc = 0;
    ResetGridCycle();
    p_data->phase_detected = false;
    p_data->zc_valid = false;
    p_data->has_previous = false;
    p_data->prev_crossing = 0U;
    p_data->has_new_edge = false;
    MA_Init(&p_data->filter, zero_val, MA_SIZE_PHASE_ZC);

    p_data->mode_det = WAIT_NEG;
    p_data->cnt_det_loss_grid = 0;
}

static inline void Process_Phase_ZC(Phase_Data_t *phase, uint32_t now_time)
{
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
      phase->cnt_detect = 0;
      phase->zc_valid = false;
      if (had_previous) ResetGridCycle();
      phase->has_new_edge = false;
      return;
    }

    phase->cnt_det_loss_grid = 0;
    phase->interval_zc = interval;
    UpdateGridCycle(phase->interval_zc);
    phase->last_zc = zc;
    phase->zc_valid = true;

    if (!phase->phase_detected && ++phase->cnt_detect == TIME_DET_PHASE)
      phase->phase_detected = true;

    phase->has_new_edge = phase->phase_detected && phase->zc_valid;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    if (rx_trigger_ticks != 0U && --rx_trigger_ticks == 0U)
    {
      HAL_GPIO_WritePin(GEN_TRIGGER_GPIO_Port, GEN_TRIGGER_Pin, GPIO_PIN_RESET);
    }
    cnt_handle_led++;
    cnt_handle_buzzer++;
    
    if(++flag_cnt_50us >= 2)    // 100us
    {
      uint32_t now_time = GetTimeUs();
      flag_cnt_50us = 0;

      bool was_valid = phaseS.zc_valid;
      Process_Phase_ZC(&phaseS, now_time);
      if (was_valid && !phaseS.zc_valid)
        ++load_loss_count;

      if(phaseS.has_new_edge) {
        last_phase_active = HAL_GetTick();  // Update the last phase activity tick
        phaseS.has_new_edge = false;  
      }
    }
  }

  if(htim->Instance == TIM3)        // every 65535us
  {
    ovf_tim3++;
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(GPIO_Pin);

  if(GPIO_Pin == vLoRa.DIO0_pin)
  {
    num_RX_irq_LoRa++;
    flag_Lora_Rx = true;	 
  }
}

void Battery_init(Battery_Data_t* pBat, volatile  uint16_t* adc_raw_ptr){
    pBat->adc_raw_ptr = adc_raw_ptr;
    pBat->vBat_raw = 0.0f;
    pBat->vBat_filtered = 0.0f;
    pBat->adc_filterd = 0;
   
    pBat->last_time = 0;
    pBat->interval_time = 0;
    pBat->now_time = 0;

    pBat->cnt_low_bat = 0;
    pBat->cnt_full_bat = 0;
    MA_Init(&pBat->filter, 0, MA_SIZE_BAT);
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void WaitForSetID(void)
{
    // LoRa_receive truncates to buffer size. Byte 6 rejects oversized frames.
    uint8_t rx[6];
    ON_LED_PA(); ON_LED_PB(); ON_LED_PC(); HAL_Delay(100);
    LoRa_write(&vLoRa, RegIrqFlags, 0xFFU);
    LoRa_startReceiving(&vLoRa);
    while (1) {
        if (HAL_GetTick() & 256U) { ON_LED_STATUS_G(); }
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
    // Discard the SET ID interrupt before normal LoRa reception resumes.
    flag_Lora_Rx = false;
    OFF_LED_PA(); OFF_LED_PB(); OFF_LED_PC();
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
  ON_LED_STATUS_G();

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
  LoRa_startReceiving(&vLoRa);
  // Config Lora ok
  OFF_LED_DEBUG();
  OFF_LED_STATUS();
	
	Load_Infor_Func();
	
	Phase_init(&phaseS, &adc_raw[0], vInfor_cache.zero_pS);

  Battery_init(&battery, &adc_raw[1]);

	HAL_ADC_Start_DMA(&hadc1, (uint32_t*)&adc_raw, 2);

	BUZZER_ON(); HAL_Delay(15);
	BUZZER_OFF(); HAL_Delay(100);
  OFF_LED_PA();
	BUZZER_ON(); HAL_Delay(15);
	BUZZER_OFF(); HAL_Delay(100);
  OFF_LED_PB();
	BUZZER_ON(); HAL_Delay(15);
	BUZZER_OFF(); HAL_Delay(100);
  OFF_LED_PC();
	
  Flash_Boot_Complete();
	HAL_TIM_Base_Start_IT(&htim1);
  HAL_TIM_Base_Start_IT(&htim3);
	
	Check_Setup();
	// Resume continuous RX after WaitForSetID leaves the radio in standby.
	LoRa_startReceiving(&vLoRa);
	
	// Battery meas stable
	uint8_t cnt_try = 50;
	while(--cnt_try >0 ){
		HAL_Delay(1);
		battery.adc_filterd = MA_Update(&battery.filter, *(battery.adc_raw_ptr));
    battery.vBat_filtered = ((float)battery.adc_filterd / 4095.0f) * 3.3f * 4.9f;     // tinh dien ap theo "pBat->adc_filterd"
		battery.vBat_last = battery.vBat_filtered;
	}
	last_phase_active = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
		tick_slave++;
		
		// Handle receive packet Lora
		Handle_LoRa_RX();
		
    // Handle LED status
    Handle_LED();

    // Handle Buzzer
    Handle_Buzzer();

    // Battery Voltage Meas
    Battery_Handle(&battery);
		
		// Set ID
		Set_ID();

    // Enter Standby after 30 minutes without a valid grid phase.
    Sleep_MCU_Handle();

#ifdef DEBUG
    // For debug
    if(flag_tx_log == 1){
			flag_tx_log = 0;
			//sprintf(uart_tx_log, "%u %u %u\n",++stt, adc_raw_pS, adc_filtered_pS);
			
			//sprintf(uart_tx_log, "%u %u %u %u\n",++stt, adc_raw_pS, adc_filtered_pS, interval_zc);


			//HAL_UART_Transmit_DMA(&huart1, (uint8_t*)uart_tx_log, strlen(uart_tx_log));
		}
#endif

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
  hadc1.Init.NbrOfConversion = 2;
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
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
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
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
                          |LED_STATUS_SLAVE_2_Pin|LED_STATUS_SLAVE_1_Pin, GPIO_PIN_RESET);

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

  /*Configure GPIO pins : RF_RESET_Pin LED_STATUS_SLAVE_2_Pin LED_STATUS_SLAVE_1_Pin */
  GPIO_InitStruct.Pin = RF_RESET_Pin|LED_STATUS_SLAVE_2_Pin|LED_STATUS_SLAVE_1_Pin;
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

  /*Configure GPIO pins : LED_PA_Pin LED_PB_Pin LED_PC_Pin */
  GPIO_InitStruct.Pin = LED_PA_Pin|LED_PB_Pin|LED_PC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void Check_Setup(void)    // set zero ADC and set ID
{  
  uint16_t cnt = 0;
	while(HAL_GPIO_ReadPin(SET_MODE_GPIO_Port, SET_MODE_Pin) == GPIO_PIN_RESET){
		if(++cnt >= 5000){
			break;
		}
	}

  if(cnt < 5000) return;

  // Set Zero offset ADC
  uint32_t sumS = 0;

  for(int i=0; i<1000; i++)
  {
    sumS += adc_raw[0];
    HAL_Delay(1);
  }

  uint16_t offset_pS = sumS/1000;

  vInfor_cache.zero_pS = offset_pS;
  if(Update_NEW_Infor() == UPDATE_SUCCESS){
    BUZZER_ON();
  }else{
    while(1){
      ON_LED_PA();ON_LED_PB();ON_LED_PC();BUZZER_ON();
      HAL_Delay(100);
      OFF_LED_PA();OFF_LED_PB();OFF_LED_PC();BUZZER_OFF();
      HAL_Delay(100);
    }
  }
  HAL_Delay(100);
  
  // Set ID
  WaitForSetID();
}

void Set_ID(void)
{  
  if(flag_setID == 0) return;
	flag_setID = 0;
  
  vInfor_cache.id = newIDset;
  if(Update_NEW_Infor() == UPDATE_SUCCESS){
		HAL_Delay(500);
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
  HAL_GPIO_WritePin(LED_STATUS_SLAVE_1_GPIO_Port, LED_STATUS_SLAVE_1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_STATUS_SLAVE_2_GPIO_Port, LED_STATUS_SLAVE_2_Pin, GPIO_PIN_RESET);
}

void ON_LED_STATUS_G(void)
{
  HAL_GPIO_WritePin(LED_STATUS_SLAVE_1_GPIO_Port, LED_STATUS_SLAVE_1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_STATUS_SLAVE_2_GPIO_Port, LED_STATUS_SLAVE_2_Pin, GPIO_PIN_RESET);
}                                                            
																														 
void ON_LED_STATUS_R(void)                                   
{                                                            
  HAL_GPIO_WritePin(LED_STATUS_SLAVE_1_GPIO_Port, LED_STATUS_SLAVE_1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_STATUS_SLAVE_2_GPIO_Port, LED_STATUS_SLAVE_2_Pin, GPIO_PIN_SET);
}

void Handle_LED(void)
{
  switch(mode_led)
  {
    case MODE_IDLE:
      break;
    case MODE_OFF:
      OFF_LED_STATUS();
      mode_led = MODE_IDLE;
      break;
    case MODE_STS_G:
      ON_LED_STATUS_G();
      mode_led = MODE_IDLE;
      break;
    case MODE_STS_R:
      ON_LED_STATUS_R();
      mode_led = MODE_IDLE;
      break;
    case MODE_SET_FLASH_G:
      cnt_handle_led = 0;
      ON_LED_STATUS_G();
      mode_led = MODE_FLASH_G;
      break;
    case MODE_FLASH_G:
      if(cnt_handle_led >= 3600){			// 180ms
        cnt_handle_led = 0;
        mode_led = MODE_OFF;      
      }
      break;
    case MODE_SET_FLASH_R:
      cnt_handle_led = 0;
      ON_LED_STATUS_R();
      mode_led = MODE_FLASH_R;
      break;
    case MODE_FLASH_R:
      if(cnt_handle_led >= 3600){			// 180ms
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
      if(cnt_handle_buzzer >= 2000)					// 2000*0.00005
      {
        mode_buzzer = BUZZER_OFF;
      }
      break;
    default:
      break;
  }
}

typedef enum { LOAD_INVALID, LOAD_PENDING, LOAD_READY } LoadTimeStatus;

static LoadTimeStatus GetLoadElapsed(uint32_t received, uint32_t *elapsed, uint32_t *period_us)
{
    /* Snapshot the fields updated together by TIM1. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool detected = phaseS.phase_detected;
    bool valid = phaseS.zc_valid;
    bool pending = phaseS.mode_det == WAIT_POS_CONFIRM;
    uint32_t candidate = phaseS.pending_zc;
    uint32_t latest = phaseS.last_zc;
    uint32_t interval = phaseS.interval_zc;
    bool cycle_ready = grid_cycle_valid;
    float filtered_us = grid_cycle_us;
    __set_PRIMASK(mask);

    if (!detected)
        return LOAD_INVALID;
    /* Keep the original receive time while waiting for +6 V. */
    if (pending && received - candidate <= INT32_MAX)
        return LOAD_PENDING;
    if (!valid || !cycle_ready ||
        !(filtered_us >= RANGE_GRID_L && filtered_us <= RANGE_GRID_H))
        return LOAD_INVALID;

    /* A TIM1 interrupt after reception may have advanced last_zc.
       The validated interval gives the preceding crossing, even at wrap. */
    uint32_t load_zc = latest;
    if (received - latest > INT32_MAX)
        load_zc -= interval;

    uint32_t age = received - load_zc;
    if (age >= LOSS_GRID_TIMEOUT * 100U)
        return LOAD_INVALID;
    *period_us = (uint32_t)(filtered_us + 0.5f);
    *elapsed = age;
    return LOAD_READY;
}

typedef enum { PHASE_NONE, PHASE_A, PHASE_B, PHASE_C } PhaseResult;

/* e and all time offsets are in microseconds, within one grid period. */
uint32_t q[3];
uint32_t diff[3];
uint32_t error[3];

static PhaseResult MatchPhase(uint32_t e, uint32_t period_us, uint8_t dB, uint8_t dC, uint32_t *error_us)
{
    const uint8_t offsets[] = {0U, dB, dC};
    const PhaseResult labels[] = {PHASE_A, PHASE_B, PHASE_C};
    const uint32_t r = DELAY_REFERENCE_US % period_us;
    uint32_t best_error = period_us;
    PhaseResult result = PHASE_NONE;

    for (unsigned i = 0; i < 3U; ++i)
    {
        if (offsets[i] == 0xFFU) continue;
        uint32_t d = (offsets[i] * 100U) % period_us;
        q[i] = (r + period_us - d) % period_us;
        diff[i] = e >= q[i] ? e - q[i] : q[i] - e;
        error[i] = diff[i] < period_us - diff[i] ? diff[i] : period_us - diff[i];

        if (error[i] < best_error)
        {
            best_error = error[i];
            result = labels[i];
        }
        else if (error[i] == best_error)
        {
            result = PHASE_NONE;
        }
    }

    /* A single available reference must still match the measured phase. */
    *error_us = best_error;
    return best_error <= MAX_PHASE_ERROR_US ? result : PHASE_NONE;
}

static void ShowPhaseResult(PhaseResult result)
{
    OFF_LED_PA();
    OFF_LED_PB();
    OFF_LED_PC();
    switch (result)
    {
        case PHASE_A: ON_LED_PA(); break;
        case PHASE_B: ON_LED_PB(); break;
        case PHASE_C: ON_LED_PC(); break;
        default:
            if (mode_buzzer == BUZZER_SET_TRIGGER_PIP || mode_buzzer == BUZZER_TRIGGER_PIP)
                mode_buzzer = BUZZER_OFF;
            return;
    }
    mode_buzzer = BUZZER_SET_TRIGGER_PIP;
}

static uint8_t phase_scores[3];
static PhaseResult leading_phase = PHASE_NONE;

static void AccumulatePhase(PhaseResult match, uint32_t error_us)
{
    if (match == PHASE_NONE) return;

    uint8_t weight = error_us <= 500U  ? 5U :
                     error_us <= 1000U ? 4U :
                     error_us <= 2000U ? 3U :
                     error_us <= 3000U ? 2U : 1U;

    uint8_t highest = 0U;
    PhaseResult winner = PHASE_NONE;
    for (unsigned i = 0; i < 3U; ++i)
    {
        PhaseResult label = (PhaseResult)(PHASE_A + i);
        unsigned score = phase_scores[i];
        if (label == match)
        {
            score += weight;
            if (score > 100U) score = 100U;
        }
        else if (score > 0U)
        {
            --score;
        }
        phase_scores[i] = (uint8_t)score;
        if (score > highest)
        {
            highest = (uint8_t)score;
            winner = label;
        }
        else if (score == highest)
        {
            winner = PHASE_NONE;
        }
    }
    if (winner != PHASE_NONE) leading_phase = winner;
    ShowPhaseResult(leading_phase);
}

void Handle_LoRa_RX(void)
{
    static bool waiting_for_zc = false;
    static uint32_t seen_loss = 0U;
    static bool contact_active = false;
    static uint32_t packet_loss_count;
    /* Run even without LoRa traffic. Only the main loop owns scores and LEDs. */
    uint32_t loss_count = load_loss_count;
    if (loss_count != seen_loss)
    {
        seen_loss = loss_count;
        memset(phase_scores, 0, sizeof(phase_scores));
        leading_phase = PHASE_NONE;
        contact_active = false;
        if (waiting_for_zc)
        {
            waiting_for_zc = false;
            memset(RX_LoRa_buff, 0, MAX_SIZE_LORA);
        }
    }
    if (!contact_active && phaseS.zc_valid)
    {
        contact_active = true;
        ShowPhaseResult(PHASE_NONE);
    }
    if (!waiting_for_zc)
    {
        if (!flag_Lora_Rx) return;
        flag_Lora_Rx = false;
        if (slave_status == BAT_LOW || slave_status == ON_CHARGE) return;

        /* Read one extra byte so oversized packets cannot look like 5-byte frames. */
        rec_ok = LoRa_receive(&vLoRa, RX_LoRa_buff, 6U);
        if (rec_ok != 5U)
        {
            memset(RX_LoRa_buff, 0, MAX_SIZE_LORA);
            return;
        }
        uint8_t checksum = RX_LoRa_buff[0] + RX_LoRa_buff[1] + RX_LoRa_buff[2] + RX_LoRa_buff[3];
        uint16_t check_id = ((uint16_t)RX_LoRa_buff[0] << 8) | RX_LoRa_buff[1];
        /* 0..199 in 100 us units, or 0xFF for a missing phase. */
        bool valid_dB = RX_LoRa_buff[2] < 200U || RX_LoRa_buff[2] == 0xFFU;
        bool valid_dC = RX_LoRa_buff[3] < 200U || RX_LoRa_buff[3] == 0xFFU;
        if (check_id != vInfor_cache.id || checksum != RX_LoRa_buff[4] ||
            !valid_dB || !valid_dC)
        {
            memset(RX_LoRa_buff, 0, MAX_SIZE_LORA);
            return;
        }
        mode_led = MODE_SET_FLASH_G;
        rx_time = GetTimeUs();
        /* PA8 scope pulse for a validated reference, once per packet. */
        cnt_recOK++;
        HAL_GPIO_WritePin(GEN_TRIGGER_GPIO_Port, GEN_TRIGGER_Pin, GPIO_PIN_SET);
        rx_trigger_ticks = 20U;
        packet_loss_count = loss_count;
    }

    uint32_t elapsed, period_us;
    LoadTimeStatus status = GetLoadElapsed(rx_time, &elapsed, &period_us);
    waiting_for_zc = status == LOAD_PENDING && slave_status == NORMAL;
    if (waiting_for_zc) return;
    if (status == LOAD_READY && slave_status == NORMAL)
    {
        match_period_us = period_us;
        deltaT_mod = elapsed % period_us;
        deltaT_div = elapsed / period_us;

        uint32_t error_us;
        PhaseResult match = MatchPhase(deltaT_mod, period_us, RX_LoRa_buff[2], RX_LoRa_buff[3], &error_us);
        if (contact_active && packet_loss_count == load_loss_count)
            AccumulatePhase(match, error_us);
    }
    memset(RX_LoRa_buff, 0, MAX_SIZE_LORA);
}

void Battery_Handle(Battery_Data_t *pBat)
{
  pBat->now_time = HAL_GetTick();
  if(pBat->now_time - pBat->last_time < 500) return;
  pBat->last_time = pBat->now_time;

  pBat->vBat_raw = ((float)*(pBat->adc_raw_ptr)/4095.0f)*3.3f*4.9f;   // tinh dien ap theo "*(pBat->adc_raw_ptr)"

  if(pBat->vBat_raw > pBat->vBat_last + V_CHARGER_ON){
    slave_status = ON_CHARGE;
  }

  pBat->adc_filterd = MA_Update(&pBat->filter, *(pBat->adc_raw_ptr));

  pBat->vBat_filtered = ((float)pBat->adc_filterd / 4095.0f) * 3.3f * 4.9f;     // tinh dien ap theo "pBat->adc_filterd"

  switch(slave_status)
  {
    case NORMAL: 
      if(pBat->vBat_filtered < BATTERY_LOW)  
      {
        if(pBat->cnt_low_bat < 20){		// low bat in 10s
          pBat->cnt_low_bat++;
        }else{
          slave_status = BAT_LOW;
          mode_led = MODE_STS_R;
        }
      }else{
        pBat->cnt_low_bat = 0;
      }
      break;
    case BAT_LOW:
      if(pBat->vBat_filtered > BATTERY_LOW + 0.2f) slave_status = NORMAL;
      break;
    case ON_CHARGE:
      mode_led = MODE_SET_FLASH_R;
      if(pBat->vBat_filtered > BATTERY_FULL){
        if(pBat->cnt_full_bat < 120){
          pBat->cnt_full_bat++;
        }else{
          mode_led = MODE_STS_G;
        }
      }else{
        pBat->cnt_full_bat = 0;
      }
      if(pBat->vBat_raw < pBat->vBat_last - V_CHARGER_OFF){
        slave_status = NORMAL;
        mode_led = MODE_OFF;
      }
      break;
    default:
      slave_status = NORMAL;
      break;
  }
  pBat->vBat_last = pBat->vBat_filtered;
}

void Sleep_MCU_Handle(void)
{
	if(slave_status == ON_CHARGE){
		last_phase_active = HAL_GetTick();
		return;
	}
		
  if ((HAL_GetTick() - last_phase_active) < NO_GRID_STANDBY_TIMEOUT_MS)
  {
    return;
  }

  BUZZER_ON();
  HAL_Delay(3000);

  LoRa_gotoMode(&vLoRa, SLEEP_MODE);

  /* Stop conversions and all periodic activity before entering Standby. */
  HAL_ADC_Stop_DMA(&hadc1);
  HAL_TIM_Base_Stop_IT(&htim1);
  HAL_TIM_Base_Stop_IT(&htim3);

  /* Put outputs in their inactive state and disable their interrupts. */
  HAL_GPIO_WritePin(GEN_TRIGGER_GPIO_Port, GEN_TRIGGER_Pin, GPIO_PIN_RESET);
  OFF_LED_DEBUG();
  OFF_LED_STATUS();
  OFF_LED_PA();OFF_LED_PB();OFF_LED_PC();
  BUZZER_OFF();

  /* Disable the wake-up source: the unit must only restart after a user
     reset. */
  HAL_PWR_DisableWakeUpPin(PWR_WAKEUP_PIN1);

  HAL_SuspendTick();
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
  HAL_PWR_EnterSTANDBYMode();

  /* HAL_PWR_EnterSTANDBYMode() does not return. */
  while (1)
  {
  }
}

void MA_Init(MA_Filter_t *f, uint16_t init_value, uint16_t sizeMA)
{
    f->sum = 0;
    f->index = 0;
    f->size = sizeMA;

    for(int i=0; i<f->size; i++)
    {
        f->buf[i] = init_value;
        f->sum += init_value;
    }
}

static uint32_t MA_UpdateSum(MA_Filter_t *f, uint16_t sample)
{
    f->sum -= f->buf[f->index];
    f->buf[f->index] = sample;
    f->sum += sample;
    f->index++;

    if(f->index >= f->size)
        f->index = 0;

    return f->sum;
}

uint16_t MA_Update(MA_Filter_t *f, uint16_t sample)
{
    return (uint16_t)(MA_UpdateSum(f, sample) / f->size);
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
