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
#include <stdio.h>
#include <string.h>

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
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc3;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
#define QTR_N 8
/* ADC1 DMA writes S2..S8; ADC3 supplies S1 separately. */
#define QTR_ADC1_N (QTR_N - 1U)
/* Two full ADC1 scan frames; CPU reads the half not being written. */
static volatile uint16_t qtr_adc1[2U * QTR_ADC1_N];
static uint16_t qtr_raw[QTR_N];
static char tx[192];
static uint16_t sensorMin[QTR_N];
static uint16_t sensorMax[QTR_N];
static uint16_t calibrated[QTR_N];
#define QTR_CAL_MS 10000U
#define QTR_MIN_SPAN 100U
#define QTR_SURFACE_MS 3000U
#define QTR_SAMPLE_DELAY_MS 5U
static uint16_t whiteMin[QTR_N], whiteMax[QTR_N], whiteAvg[QTR_N];
static uint16_t blackMin[QTR_N], blackMax[QTR_N], blackAvg[QTR_N];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC3_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void QTR_Print(const char *msg)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)strlen(msg), 100);
}

/* Obtain all eight channels in physical OUT1..OUT8 order. */
static void QTR_ReadRaw(void)
{
  if (HAL_ADC_Start(&hadc3) != HAL_OK ||
      HAL_ADC_PollForConversion(&hadc3, 10U) != HAL_OK)
  {
    QTR_Print("ERROR: ADC3 PB1 conversion failed\r\n");
    Error_Handler();
  }
  qtr_raw[0] = (uint16_t)HAL_ADC_GetValue(&hadc3);
  if (HAL_ADC_Stop(&hadc3) != HAL_OK)
  {
    QTR_Print("ERROR: ADC3 stop failed\r\n");
    Error_Handler();
  }
  /* Read the last completed DMA frame. Retry if DMA crosses halves. */
  for (unsigned attempt = 0; attempt < 20U; ++attempt) {
    uint32_t before = __HAL_DMA_GET_COUNTER(hadc1.DMA_Handle);
    unsigned offset = before > QTR_ADC1_N ? QTR_ADC1_N : 0U;
    if (before == 0U) continue;
    for (unsigned i = 1; i < QTR_N; ++i)
      qtr_raw[i] = qtr_adc1[offset + i - 1U];
    uint32_t after = __HAL_DMA_GET_COUNTER(hadc1.DMA_Handle);
    if (after != 0U && after <= before &&
        ((before > QTR_ADC1_N) == (after > QTR_ADC1_N))) return;
  }
  QTR_Print("ERROR: ADC1 DMA snapshot failed\r\n");
  Error_Handler();
}

/* All samples use the final physical S1..S8 wiring. */
static void QTR_Countdown(const char *message, unsigned seconds)
{
  QTR_Print(message);
  for (unsigned remaining = seconds; remaining > 0; --remaining) {
    snprintf(tx, sizeof(tx), "%u...\r\n", remaining);
    QTR_Print(tx);
    HAL_Delay(1000);
  }
}

static void QTR_Collect(uint32_t duration, uint16_t *lo, uint16_t *hi,
                        uint16_t *avg)
{
  uint32_t sums[QTR_N] = {0};
  uint32_t count = 0;
  for (unsigned i = 0; i < QTR_N; ++i) {
    lo[i] = 4095U;
    hi[i] = 0U;
  }
  uint32_t start = HAL_GetTick();
  do {
    QTR_ReadRaw();
    for (unsigned i = 0; i < QTR_N; ++i) {
      uint16_t v = qtr_raw[i];
      if (v < lo[i]) lo[i] = v;
      if (v > hi[i]) hi[i] = v;
      sums[i] += v;
    }
    ++count;
    HAL_Delay(QTR_SAMPLE_DELAY_MS);
  } while ((uint32_t)(HAL_GetTick() - start) < duration);
  if (avg != NULL) {
    for (unsigned i = 0; i < QTR_N; ++i)
      avg[i] = (uint16_t)((sums[i] + count / 2U) / count);
  }
  snprintf(tx, sizeof(tx), "Samples: %lu\r\n", (unsigned long)count);
  QTR_Print(tx);
}

static void QTR_PrintSummary(void)
{
  QTR_Print("\r\n=== QTR RESULTS: RAW ADC COUNTS (0-4095) ===\r\n");
  QTR_Print("S1=PB1/ADC3_IN1; S2..S8=ADC1; TX=PA9 RX=PA10\r\n");
  for (unsigned i = 0; i < QTR_N; ++i) {
    unsigned span = sensorMax[i] - sensorMin[i];
    int32_t delta = (int32_t)blackAvg[i] - whiteAvg[i];
    unsigned contrast = (unsigned)(delta < 0 ? -delta : delta);
    unsigned midpoint = ((unsigned)whiteAvg[i] + blackAvg[i]) / 2U;
    const char *polarity = delta > 0 ? "HIGH" : delta < 0 ? "LOW" : "SAME";
    const char *quality;
    if (span < QTR_MIN_SPAN || contrast < QTR_MIN_SPAN)
      quality = "LOW CONTRAST";
    else if ((delta > 0 && blackMin[i] <= whiteMax[i]) ||
             (delta < 0 && whiteMin[i] <= blackMax[i]))
      quality = "OVERLAP";
    else
      quality = "OK";
    snprintf(tx, sizeof(tx),
             "S%u MIN:%u MAX:%u RANGE:%u WHITE:%u BLACK:%u THRESH:%u BLACK_IS:%s %s\r\n",
             i+1U, (unsigned)sensorMin[i], (unsigned)sensorMax[i], span,
             (unsigned)whiteAvg[i], (unsigned)blackAvg[i], midpoint,
             polarity, quality);
    QTR_Print(tx);
    snprintf(tx, sizeof(tx), "   WHITE_MIN:%u WHITE_MAX:%u BLACK_MIN:%u BLACK_MAX:%u\r\n",
             (unsigned)whiteMin[i], (unsigned)whiteMax[i],
             (unsigned)blackMin[i], (unsigned)blackMax[i]);
    QTR_Print(tx);
  }
  QTR_Print("=== END QTR RESULTS ===\r\n");
}

static void QTR_Calibrate(void)
{
  QTR_Countdown("\r\nSTEP 1: Put ALL sensors over WHITE. Hold at final mounting height.\r\n", 5U);
  QTR_Print("WHITE MEASURING: Hold still for 3 seconds.\r\n");
  QTR_Collect(QTR_SURFACE_MS, whiteMin, whiteMax, whiteAvg);
  QTR_Countdown("\r\nSTEP 2: Put ALL sensors over BLACK (wide tape patch). Same height.\r\n", 8U);
  QTR_Print("BLACK MEASURING: Hold still for 3 seconds.\r\n");
  QTR_Collect(QTR_SURFACE_MS, blackMin, blackMax, blackAvg);
  QTR_Countdown("\r\nSTEP 3: Get ready to sweep across the black line on white.\r\n", 5U);
  QTR_Print("START SWEEP: Move all 8 sensors over both surfaces for 10 seconds.\r\n");
  QTR_Collect(QTR_CAL_MS, sensorMin, sensorMax, NULL);
  /* Include static surface extrema as well as sweep extrema. */
  for (unsigned i = 0; i < QTR_N; ++i) {
    if (whiteMin[i] < sensorMin[i]) sensorMin[i] = whiteMin[i];
    if (blackMin[i] < sensorMin[i]) sensorMin[i] = blackMin[i];
    if (whiteMax[i] > sensorMax[i]) sensorMax[i] = whiteMax[i];
    if (blackMax[i] > sensorMax[i]) sensorMax[i] = blackMax[i];
  }
  QTR_Print("STOP: Calibration complete.\r\n");
  QTR_PrintSummary();
  QTR_Print("Live RAW and CAL readings follow. CAL: 0=low ADC, 1000=high ADC.\r\n");
}

static void QTR_PrintLive(void)
{
  QTR_ReadRaw();
  for (unsigned i = 0; i < QTR_N; ++i) {
    int32_t span = (int32_t)sensorMax[i] - sensorMin[i];
    int32_t v = (int32_t)qtr_raw[i] - sensorMin[i];
    if (span < QTR_MIN_SPAN || v <= 0) calibrated[i] = 0;
    else if (v >= span) calibrated[i] = 1000;
    else calibrated[i] = (uint16_t)((v * 1000) / span);
  }
  snprintf(tx, sizeof(tx),
           "RAW S1:%u S2:%u S3:%u S4:%u S5:%u S6:%u S7:%u S8:%u\r\n",
           (unsigned)qtr_raw[0], (unsigned)qtr_raw[1],
           (unsigned)qtr_raw[2], (unsigned)qtr_raw[3],
           (unsigned)qtr_raw[4], (unsigned)qtr_raw[5],
           (unsigned)qtr_raw[6], (unsigned)qtr_raw[7]);
  QTR_Print(tx);
  snprintf(tx, sizeof(tx),
           "CAL S1:%u S2:%u S3:%u S4:%u S5:%u S6:%u S7:%u S8:%u\r\n",
           (unsigned)calibrated[0], (unsigned)calibrated[1],
           (unsigned)calibrated[2], (unsigned)calibrated[3],
           (unsigned)calibrated[4], (unsigned)calibrated[5],
           (unsigned)calibrated[6], (unsigned)calibrated[7]);
  QTR_Print(tx);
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
  MX_ADC1_Init();
  MX_ADC3_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  QTR_Print("QTR calibration test starting (S1=PB1 ADC3)\r\n");
  if (hadc1.DMA_Handle == NULL ||
      hadc1.DMA_Handle->Init.Mode != DMA_CIRCULAR ||
      hadc1.DMA_Handle->Init.MemDataAlignment != DMA_MDATAALIGN_HALFWORD ||
      hadc1.DMA_Handle->Init.PeriphDataAlignment != DMA_PDATAALIGN_HALFWORD ||
      hadc1.DMA_Handle->Init.MemInc != DMA_MINC_ENABLE)
  {
    QTR_Print("ERROR: Check ADC1 DMA circular, halfword and memory increment settings\r\n");
    Error_Handler();
  }
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
    QTR_Print("ERROR: ADC calibration failed\r\n");
    Error_Handler();
  }
  if (HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED) != HAL_OK)
  {
    QTR_Print("ERROR: ADC3 calibration failed\r\n");
    Error_Handler();
  }
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)qtr_adc1, 2U * QTR_ADC1_N) != HAL_OK)
  {
    QTR_Print("ERROR: ADC DMA start failed\r\n");
    Error_Handler();
  }
  __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
  HAL_Delay(100);
  QTR_Calibrate();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    QTR_PrintLive();
    HAL_Delay(200);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 7;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_181CYCLES_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_7;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/* ADC3 single software-triggered conversion: PB1 = ADC3_IN1 (S1). */
static void MX_ADC3_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_MultiModeTypeDef multimode = {0};
  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc3.Init.ContinuousConvMode = DISABLE;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc3.Init.NbrOfConversion = 1;
  hadc3.Init.DMAContinuousRequests = DISABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc3.Init.LowPowerAutoWait = DISABLE;
  hadc3.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc3) != HAL_OK) Error_Handler();
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc3, &multimode) != HAL_OK)
    Error_Handler();
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_181CYCLES_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK) Error_Handler();
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00201D2B;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : CS_I2C_SPI_Pin LD4_Pin LD3_Pin LD5_Pin
                           LD7_Pin LD9_Pin LD10_Pin LD8_Pin
                           LD6_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : MEMS_INT3_Pin MEMS_INT4_Pin MEMS_INT1_Pin MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin|MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : DM_Pin DP_Pin */
  GPIO_InitStruct.Pin = DM_Pin|DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF14_USB;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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

