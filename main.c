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


#include "ad7175.h"
#include <string.h>
#include <stdbool.h>
#include <stdio.h>      // for snprintf
#include <stdint.h>
#include "stm32f4xx_hal.h"
//#include "arm_math.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */
AD7175_HandleTypeDef hadc;
char msg[64];
int num_led1 = 0;
uint32_t adc_value_raw = 0;
uint32_t adc_ch0_raw = 0; // raw ADC value for channel 0
uint32_t adc_ch1_raw = 0; // raw ADC value for channel 1

uint8_t ch0_updated = 0; // flag to indicate new data for channel 0
uint8_t ch1_updated = 0; // flag to indicate new data for channel 1

float ratio = 0.0f; // ratio of channel 0 to channel 1

#define LPF_STAGES 4
// Dva nezavisna stanja filtra za dva kanala
static float lpf_states_ch0[LPF_STAGES];
static float lpf_states_ch1[LPF_STAGES];
static uint8_t lpf_inited_ch0 = 0;
static uint8_t lpf_inited_ch1 = 0;
static float lpf_ch0_val = 0.0f;
static float lpf_ch1_val = 0.0f;
// Flegovi da znamo kada je stigao kompletan par
static uint8_t ch0_ready = 0;
static uint8_t ch1_ready = 0;

float raw_norm_ch1 = 0.0f; // normalized raw value for channel 1
float raw_norm_ch0 = 0.0f; // normalized raw value for channel 0

float clean_ratio = 0.0f; // filtered ratio of channel 0 to channel 1

uint32_t adc_raw = 0; // raw ADC value for the currently read channel

// LPF configuration: we'll use a cascade of first-order LPFs

float	lpf_alpha = 0.01f; // computed from desired cutoff and sample period
float lpf_value = 0.0; // output (last stage)
float raw = 0.0;
float lpf_states[LPF_STAGES]; // state for each stage

// Tunables: desired cutoff (Hz) and an estimated sample dt (s)
float lpf_cutoff_hz = 20.0f; // change this to tune filter cutoff
float sample_dt_est = 208e-6f; // estimated sample period (s); adjust if you measure different

// New: UART-from-main variables
volatile uint8_t uart_tx_pending = 0;
// Replace float snapshot with scaled integer snapshot to avoid float ops in ISR
volatile int32_t lpf_snapshot_scaled = 0; // lpf_value * 1e6
char uart_tx_buf[128];
volatile uint32_t tim_ticks = 0; // incremented in TIM callback for diagnostics
// LPF init flag


// ADC polarity mode: set to 1 for unipolar (0..Vref), 0 for bipolar (two's complement)
// Default to unipolar since you mentioned your ADC was configured that way.
uint8_t adc_unipolar = 1;


uint32_t now = 0;
uint32_t delta = 0;
uint32_t last_time = 0; // snapshot of lpf_value scaled to int for transmission
float delta_us = 0.0f;
volatile uint8_t adc_data_ready = 0; // set from EXTI ISR
int32_t adc_signed24 = 0; // signed version of raw ADC value for bipolar mode

// New: DRDY miss counters and reset rate limiting
static uint32_t missed_drdy_count = 0;

#define DRDY_MISS_THRESHOLD 50   // number of main-loop iterations without DRDY before attempting reset
#define RESET_MIN_TICKS 100      // minimum tim_ticks between reset attempts (tim_ticks increments in TIM2 ISR)

uint8_t rx_byte;
char rx_buffer[64];
uint8_t rx_index = 0;


static uint32_t crc_fail_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
float lpf_update(float raw, float *lpf, float alpha);
void do_noise_test(uint32_t samples);
void process_command(char *cmd);
uint8_t ad7175_crc8(uint8_t *data, uint8_t len);
void print_crc_stats(void);
// Cascade LPF helpers
#include <math.h>




static float lpf_cascade_update(float x, float *states, int stages, float alpha) {
    // first stage
    states[0] += alpha * (x - states[0]);
    // subsequent stages
    for (int i = 1; i < stages; ++i) {
        states[i] += alpha * (states[i-1] - states[i]);
    }
    return states[stages - 1];
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  // --- AD7175 handle ---
     hadc.hspi    = &hspi1;
     hadc.cs_port = GPIOA;
     hadc.cs_pin  = GPIO_PIN_4;

     uint8_t r[2];

     // --- Initialization ---
     // --- Initialization ---
    // Ensure AD7175 is in known state at startup
    //AD7175_SoftwareReset(&hadc);
     HAL_Delay(100);

     // Configuration of channel 0
     uint8_t ch0_cfg[2] = {0x80, 0x01};
     // 0x8000 = enable, AIN0 positive/AIN1 negative, setup0 (LSB=0 -> setup0)
     AD7175_WriteReg(&hadc, AD7175_CH_REG_BASE, ch0_cfg, 2);


     uint8_t ch1_cfg[2] = {0x80, 0x43};
           // 0x8001 = enable, AIN2 positive/AIN3 negative, setup0
     AD7175_WriteReg(&hadc, AD7175_CH_REG_1, ch1_cfg, 2);

     // Setup0: unipolar, gain=1, internal reference, buffered
     //uint8_t ctrl[2] = {0x0F, 0x00};
     // simplest: continuous conversion, default setup
     //AD7175_WriteReg(&hadc, AD7175_SETUP_REG_BASE, ctrl, 2);

     uint16_t setup0 = 0x0000; // external ref, all buffers, unipolar
     AD7175_SetupConfig(&hadc, 0, setup0);


     // Filter: use simple SINC3 with fs = 4.17 kHz (250kHz / 60) to get some noise reduction while still having a fast response for testing
     uint8_t freg0[2] = {0x80, 0x30};
     AD7175_WriteReg(&hadc, AD7175_FILTER_REG_BASE, freg0, 2);


     uint8_t adc_mode[2] = {0x20, 0x00}; // continuous conversion mode
     AD7175_WriteReg(&hadc, AD7175_MODE_REG, adc_mode, 2);

     uint8_t if_mode[2] = {0x00, 0x48}; // 24-bit data, with CRC
     AD7175_WriteReg(&hadc, AD7175_IFACE_MODE_REG, if_mode, 2);

     HAL_Delay(1000); // small delay to ensure write completes



    // Start TIM2 in interrupt mode so PeriodElapsed callback runs
    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK) {
        // failed to start timer - report
        snprintf(msg, sizeof(msg), "TIM2 start failed\r\n");
        HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
    }

     // Diagnostic: dump registers 0x00..0x1F (3 bytes each) to help map register addresses
     for (uint8_t reg = 0x00; reg <= 0x2F; reg++) {
    	 if(reg == 0x03) {
    		 uint8_t rbuf[3] = {0};
			 if (AD7175_ReadReg(&hadc, reg, rbuf, 3) == HAL_OK) {
				 snprintf(msg, sizeof(msg), "REG %02X: %02X %02X %02X\r\n", reg, rbuf[0], rbuf[1], rbuf[2]);
			 } else {
				 snprintf(msg, sizeof(msg), "REG %02X: READ_FAIL\r\n", reg);
			 }
			 HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
			 HAL_Delay(50);
    	 }
    	 else {
			 uint8_t rbuf[2] = {0};
			 if (AD7175_ReadReg(&hadc, reg, rbuf, 2) == HAL_OK) {
				 snprintf(msg, sizeof(msg), "REG %02X: %02X %02X\r\n", reg, rbuf[0], rbuf[1], 0);
			 } else {
				 snprintf(msg, sizeof(msg), "REG %02X: READ_FAIL\r\n", reg);
			 }
			 HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
			 HAL_Delay(50);
		 }
     }



     // compute per-stage alpha so that cascade of LPF_STAGES approximates -3dB at lpf_cutoff_hz
     //set_cascade_cutoff(lpf_cutoff_hz, sample_dt_est, LPF_STAGES);

     int flag1 = 0;
    HAL_TIM_Base_Start(&htim3);

     // delta is in microseconds between samples

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
  // After MX_USART2_UART_Init()
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&rx_byte, 1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // Read STATUS register first to check RDY bit, then read DATA register when ready


    if (adc_data_ready)
    {


        adc_data_ready = 0;
        uint8_t frame[5];
        if (AD7175_ReadReg(&hadc, AD7175_DATA_REG, frame, 5) == HAL_OK)
        {
            // Komandni bajt za čitanje DATA registra je 0x40 | 0x04 = 0x44
            uint8_t cmd = 0x40 | (AD7175_DATA_REG & 0x3F);

            // Bafer za CRC obuhvata: komandu + 3 bajta podatka + 1 bajt statusa (ukupno 5 bajtova)
            uint8_t crc_buf[5];
            crc_buf[0] = cmd;
            crc_buf[1] = frame[0]; // Data MSB
            crc_buf[2] = frame[1]; // Data MID
            crc_buf[3] = frame[2]; // Data LSB
            crc_buf[4] = frame[3]; // Status bajt
            // Izračunavamo CRC-8
            uint8_t calculated_crc = ad7175_crc8(crc_buf, 5);
            // Upoređujemo sa CRC bajtom koji je poslao ADC (frame[4])
            if (calculated_crc == frame[4])
            {
                // 1. Provera da li ADC prijavljuje internu grešku (bit 6 u statusu)
                if ((frame[3] & 0x40) == 0)
                {
                    // 2. Rekonstrukcija 24-bitne sirove vrednosti
                   adc_raw = ((uint32_t)frame[0] << 16) |
                                       ((uint32_t)frame[1] << 8)  |
                                       (uint32_t)frame[2];
                    // 3. Izdvajanje aktivnog kanala iz donja 4 bita status bajta
                    uint8_t active_channel = frame[3] & 0x0F;
                    if (active_channel == 0)
                    {
                        // Podatak sa Kanala 0 (Uzorak / Merenje)
                        //adc_ch0_raw = adc_raw;
                    	raw_norm_ch0 = (float)adc_raw / 16777215.0f;
                    	//raw_norm_ch0 = (float)adc_raw / 1.0f;
                    	// 1. Filtriramo KANAL 0 zasebno
						if (!lpf_inited_ch0) {
							for (int i = 0; i < LPF_STAGES; ++i) lpf_states_ch0[i] = raw_norm_ch0;
							lpf_ch0_val = raw_norm_ch0;
							lpf_inited_ch0 = 1;
						} else {
							lpf_ch0_val = lpf_cascade_update(raw_norm_ch0, lpf_states_ch0, LPF_STAGES, lpf_alpha);
						}
						ch0_ready = 1;



                        ch0_updated = 1;
                        //adc_value_raw = adc_raw; // Update global variable for further processing
                    }
                    else if (active_channel == 1)
                    {
                        // Podatak sa Kanala 1 (Referentni zrak / Beam splitter)
                        //adc_ch1_raw = adc_raw;
                    	raw_norm_ch1 = (float)adc_raw / 16777215.0f;
                    	//raw_norm_ch1 = (float)adc_raw / 1.0f;
						// 1. Filtriramo KANAL 0 zasebno
                    	 if (!lpf_inited_ch1) {
							for (int i = 0; i < LPF_STAGES; ++i) lpf_states_ch1[i] = raw_norm_ch1;
							lpf_ch1_val = raw_norm_ch1;
							lpf_inited_ch1 = 1;
						} else {
							lpf_ch1_val = lpf_cascade_update(raw_norm_ch1, lpf_states_ch1, LPF_STAGES, lpf_alpha);
						}
						ch1_ready = 1;

                        ch1_updated = 1;
                        //adc_value_raw = adc_raw; // Update global variable for further processing
                    }
                    // Kada su oba kanala osvežena, možete ih poslati preko UART-a u Python
                    if (ch0_updated && ch1_updated)
                    {
                    	if (lpf_ch1_val > 0.0000f)
						{
                    		//clean_ratio = lpf_ch0_val / lpf_ch1_val;
						}

                        ch0_updated = 0;
                        ch1_updated = 0;
                        // npr: sprintf(uart_tx_buf, "%lu,%lu\r\n", adc_ch0_raw, adc_ch1_raw);
                        // HAL_UART_Transmit(&huart2, ...);
                    }
                }
                else
                {
                    // ADC Error flag detektovan
                }
			} else {
			        // CRC fail → odbaci uzorak
			        missed_drdy_count++;
			        crc_fail_count++;       // povećaj brojač CRC grešaka
			        continue; // preskoči obradu ovog uzorka
			    }
            // clear missed-DRDY counter because we successfully read a sample
            missed_drdy_count = 0;

			// Compute time delta since last sample using TIM3 as a free-running timer
        	now = __HAL_TIM_GET_COUNTER(&htim3);
			delta = (now >= last_time) ? (now - last_time) : (0x10000 + now - last_time);

			last_time = now;
        	delta_us = delta * 1.0f; // if PSC=83 → 1 tick = 1 µs




			if (adc_unipolar) {
				raw = ratio; // (float)adc_value_raw / 16777215.0f; // 2^24 - 1
				//raw = (float)adc_value_raw / 16777215.0f; // 2^24 - 1
			} else {
				adc_signed24 = (adc_value_raw & 0x800000) ? (int32_t)(adc_value_raw | 0xFF000000) : (int32_t)adc_value_raw;
				raw = (float)adc_signed24 / 8388608.0f; // 2^23
			}

			// clamp alpha
			if (lpf_alpha < 0.0f) lpf_alpha = 0.0f;
			if (lpf_alpha > 1.0f) lpf_alpha = 1.0f;


        }
        else {
            // if error, reset interface
            //AD7175_SoftwareReset(&hadc);
           //flag1 = 1;
        }
    }
    else {
		// no new sample ready; could do other processing here if needed
    	flag1 = 2;

    	// Increment missed-DRDY counter and only attempt reset after threshold
    	missed_drdy_count++;


	}


    if (uart_tx_pending) {
        // 1. Izračunavanje vrijednosti
        float theta_deg = atan2f(lpf_ch0_val, lpf_ch1_val) * (180.0f / 3.14159265f);
        float lpf_res   = sqrtf(lpf_ch0_val * lpf_ch0_val + lpf_ch1_val * lpf_ch1_val);
        lpf_ch0_val = lpf_ch0_val * 4.096f;
        lpf_ch1_val = lpf_ch1_val * 4.096f;
        lpf_res = lpf_res * 4.096f;

        // 2. Formatiranje svih 4 vrijednosti u jedan CSV string
        // Format: "lpf_res,theta_deg,lpf_ch0_val,lpf_ch1_val\r\n"
        int len = sprintf(uart_tx_buf, "%.6f,%.6f,%.6f,%.6f\r\n",
                          lpf_res * 4.096f,
                          theta_deg,
                          lpf_ch0_val * 4.096f,
                          lpf_ch1_val * 4.096f);
        //int len = sprintf(uart_tx_buf, "%.6f\r\n", lpf_res * 4.096f);

        // 3. Slanje preko UART DMA
        if (len > 0) {
            //if (HAL_UART_GetState(&huart2) == HAL_UART_STATE_READY) {
        	HAL_StatusTypeDef st =HAL_UART_Transmit_DMA(&huart2, (uint8_t*)uart_tx_buf, len);
           //}
        }

        uart_tx_pending = 0;
    }

    // optionally small delay or yield
    // HAL_Delay(1);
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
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
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */
  hspi1.Init.NSS = SPI_NSS_SOFT;
  /* USER CODE END SPI1_Init 2 */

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

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 8399 ;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 449;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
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
  htim3.Init.Prescaler = 83;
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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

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
  // PA6 is already configured as AF5 for SPI1_MISO.
   // Add EXTI config:
   HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
   HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

   __HAL_RCC_SYSCFG_CLK_ENABLE();
   // Connect EXTI line to PA6
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  //GPIO_InitTypeDef GPIO_InitStruct = {0};
  // Route PA6 to EXTI line 6
  SYSCFG->EXTICR[1] &= ~SYSCFG_EXTICR2_EXTI6;   // clear
  SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI6_PA; // map PA6
  // Configure EXTI line 6 for falling edge trigger (DRDY goes low when data ready)
  // Falling edge trigger
  EXTI->FTSR |= EXTI_FTSR_TR6;
  // Disable rising edge
  EXTI->RTSR &= ~EXTI_RTSR_TR6;
  // Unmask line 6
  EXTI->IMR |= EXTI_IMR_IM6;


  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2) {
        // ISR: keep minimal — only set pending flag and increment ticks
        uart_tx_pending = 1;
        tim_ticks++;
        // return quickly
    }
}
float lpf_update(float raw, float *lpf, float alpha) {
    // keep original single-pole available as helper
    *lpf += alpha * (raw - *lpf);
    return *lpf;
}

// EXTI callback for DRDY pin
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_6) {
        adc_data_ready = 1;

    }
}

// New: robust software reset for AD7175. Sends >=64 consecutive 1 bits (8 bytes 0xFF)
// while CS is low, waits for the device to return to POR defaults, and then
// re-configures the key registers (IFACE, MODE, SETUP0, CH0, FILTER) so the
// part is ready for continued operation.
void AD7175_SoftwareReset(AD7175_HandleTypeDef *dev)
{
    // Disable interrupts to avoid races with EXTI/DRDY ISR
    __disable_irq();

    // Drive CS low and clock out 8 bytes of 0xFF (64 ones) to trigger reset
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
    uint8_t ffbuf[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

    // Use a bounded timeout to avoid blocking forever if SPI is stuck
    HAL_StatusTypeDef st = HAL_SPI_Transmit(dev->hspi, ffbuf, sizeof(ffbuf), 100);

    // Release CS
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);

    // Small delay to allow device to complete reset and load default registers
    HAL_Delay(5);

    // If SPI peripheral is not in a ready state, re-init it to clear any stuck state
    if (HAL_SPI_GetState(dev->hspi) != HAL_SPI_STATE_READY) {
        HAL_SPI_DeInit(dev->hspi);
        HAL_Delay(2);
        HAL_SPI_Init(dev->hspi);
    }

    // Re-enable interrupts
    __enable_irq();

    // Reconfigure the AD7175 registers to the operational values used in main()
    // IFACE: 24-bit data, no CRC
    uint8_t if_mode[2] = {0x00, 0x00};
    AD7175_WriteReg(dev, AD7175_IFACE_MODE_REG, if_mode, 2);

    // MODE: continuous conversion
    uint8_t adc_mode[2] = {0x20, 0x00};
    AD7175_WriteReg(dev, AD7175_MODE_REG, adc_mode, 2);

    // SETUP0: external ref, all buffers, unipolar (same as before)
    uint16_t setup0 = 0x0F00;
    AD7175_SetupConfig(dev, 0, setup0);

    // CH0: enable channel 0 and select setup 0 (LSB = 0x00)
    uint8_t ch0_cfg[2] = {0x80, 0x01}; // note: LSB=0 selects setup0
    AD7175_WriteReg(dev, AD7175_CH_REG_BASE, ch0_cfg, 2);

    // Filter: SINC3 example used earlier
    uint8_t freg0[2] = {0x80, 0x0C};
    AD7175_WriteReg(dev, AD7175_FILTER_REG_BASE, freg0, 2);

    // Small settle delay before next operation
    HAL_Delay(10);

    // Optional: read back ID (reg 0x00) and print over UART for visibility
    uint8_t idbuf[3] = {0};
    if (AD7175_ReadReg(dev, AD7175_ID_REG, idbuf, 3) == HAL_OK) {
        int len = snprintf(msg, sizeof(msg), "AD7175 ID after reset: %02X %02X %02X\r\n", idbuf[0], idbuf[1], idbuf[2]);
        if (len > 0) HAL_UART_Transmit(&huart2, (uint8_t*)msg, len, HAL_MAX_DELAY);
    } else {
        int len = snprintf(msg, sizeof(msg), "AD7175 read ID failed after reset\r\n");
        HAL_UART_Transmit(&huart2, (uint8_t*)msg, len, HAL_MAX_DELAY);
    }
}




void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        // Store received byte
        if (rx_byte == '\n' || rx_byte == '\r') {
            rx_buffer[rx_index] = '\0'; // terminate string
            process_command(rx_buffer); // your custom parser
            rx_index = 0; // reset for next command
        } else {
            if (rx_index < sizeof(rx_buffer) - 1) {
                rx_buffer[rx_index++] = rx_byte;
            }
        }
        // Re-enable interrupt for next byte
        HAL_UART_Receive_IT(&huart2, (uint8_t *)&rx_byte, 1);
    }
}
void process_command(char *cmd) {
    if (strcmp(cmd, "LED_ON1") == 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
    } else if(strcmp(cmd, "LED_ON2") == 0) {
    	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
    	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    }
     else if (strcmp(cmd, "RESET_ADC") == 0) {
        AD7175_SoftwareReset(&hadc);
    }
    else {
        char msg[64];
        snprintf(msg, sizeof(msg), "Unknown cmd: %s\r\n", cmd);
        HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        uart_tx_pending = 0;
    }
}

uint8_t ad7175_crc8(uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x07;  // polinom x^8 + x^2 + x + 1
            else
                crc <<= 1;
        }
    }
    return crc;
}

void print_crc_stats(void) {
    memset(uart_tx_buf, 0, sizeof(uart_tx_buf));
    int len = snprintf(uart_tx_buf, sizeof(uart_tx_buf),
                       "CRC fails: %lu, Missed DRDY: %lu\r\n",
                       (unsigned long)crc_fail_count,
                       (unsigned long)missed_drdy_count);
    if (len > 0) {
        HAL_UART_Transmit_DMA(&huart2, (uint8_t*)uart_tx_buf, len);
    }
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
