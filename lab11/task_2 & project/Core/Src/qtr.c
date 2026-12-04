#include "qtr.h"

#include "config.h"

#include <stddef.h>

#if QTR_SENSOR_COUNT != 8U
#error "This QTR module requires exactly eight sensors"
#endif

#define QTR_ADC_TIMEOUT_MS 2U

static ADC_HandleTypeDef adc1;
static ADC_HandleTypeDef adc3;
static uint32_t last_sample_tick;
static uint8_t have_sampled;
static uint8_t black_mask;

/* Sensor order is S1..S8 from the QTR test program. */
static const uint16_t sensor_min[QTR_SENSOR_COUNT] = {
  3223U, 3223U, 2969U, 3179U, 2961U, 3129U, 2863U, 2778U
};
static const uint16_t sensor_max[QTR_SENSOR_COUNT] = {
  4075U, 4072U, 4069U, 4069U, 4070U, 4069U, 4069U, 4073U
};

static const uint32_t adc1_channels[QTR_SENSOR_COUNT - 1U] = {
  ADC_CHANNEL_10, ADC_CHANNEL_3, ADC_CHANNEL_4, ADC_CHANNEL_5,
  ADC_CHANNEL_6, ADC_CHANNEL_7, ADC_CHANNEL_9
};

/* Updated in the main loop and read by the 100 Hz control interrupt. */
static volatile QTR_Reading latest_reading;

static void ConfigureAnalogPins(void) {
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;

  gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio.Pin = GPIO_PIN_1;
  HAL_GPIO_Init(GPIOB, &gpio);

  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_3;
  HAL_GPIO_Init(GPIOC, &gpio);

  gpio.Pin = GPIO_PIN_2 | GPIO_PIN_4;
  HAL_GPIO_Init(GPIOF, &gpio);
}

static HAL_StatusTypeDef ADC_Initialize(ADC_HandleTypeDef *handle,
                                        ADC_TypeDef *instance) {
  ADC_MultiModeTypeDef multimode = {0};

  handle->Instance = instance;
  handle->Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  handle->Init.Resolution = ADC_RESOLUTION_12B;
  handle->Init.ScanConvMode = ADC_SCAN_DISABLE;
  handle->Init.ContinuousConvMode = DISABLE;
  handle->Init.DiscontinuousConvMode = DISABLE;
  handle->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  handle->Init.ExternalTrigConv = ADC_SOFTWARE_START;
  handle->Init.DataAlign = ADC_DATAALIGN_RIGHT;
  handle->Init.NbrOfConversion = 1U;
  handle->Init.DMAContinuousRequests = DISABLE;
  handle->Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  handle->Init.LowPowerAutoWait = DISABLE;
  handle->Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;

  if (HAL_ADC_Init(handle) != HAL_OK) return HAL_ERROR;

  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(handle, &multimode) != HAL_OK)
    return HAL_ERROR;

  return HAL_ADCEx_Calibration_Start(handle, ADC_SINGLE_ENDED);
}

static HAL_StatusTypeDef ADC_Read(ADC_HandleTypeDef *handle,
                                  uint32_t channel, uint16_t *value) {
  ADC_ChannelConfTypeDef channel_config = {0};
  HAL_StatusTypeDef status;

  channel_config.Channel = channel;
  channel_config.Rank = ADC_REGULAR_RANK_1;
  channel_config.SingleDiff = ADC_SINGLE_ENDED;
  channel_config.SamplingTime = ADC_SAMPLETIME_181CYCLES_5;
  channel_config.OffsetNumber = ADC_OFFSET_NONE;
  channel_config.Offset = 0U;

  status = HAL_ADC_ConfigChannel(handle, &channel_config);
  if (status != HAL_OK) return status;

  status = HAL_ADC_Start(handle);
  if (status != HAL_OK) return status;

  status = HAL_ADC_PollForConversion(handle, QTR_ADC_TIMEOUT_MS);
  if (status == HAL_OK) *value = (uint16_t)HAL_ADC_GetValue(handle);

  if (HAL_ADC_Stop(handle) != HAL_OK) return HAL_ERROR;
  return status;
}

static void PublishReading(const QTR_Reading *reading) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  for (uint32_t i = 0U; i < QTR_SENSOR_COUNT; i++) {
    latest_reading.raw[i] = reading->raw[i];
    latest_reading.calibrated[i] = reading->calibrated[i];
  }
  latest_reading.line_position = reading->line_position;
  latest_reading.line_error = reading->line_error;
  latest_reading.black_mask = reading->black_mask;
  latest_reading.line_found = reading->line_found;
  latest_reading.valid = reading->valid;
  latest_reading.sample_tick = reading->sample_tick;
  latest_reading.last_line_tick = reading->last_line_tick;

  if (primask == 0U) __enable_irq();
}

HAL_StatusTypeDef QTR_Init(void) {
  QTR_Reading initial = {0};

  for (uint32_t i = 0U; i < QTR_SENSOR_COUNT; i++) {
    if (sensor_max[i] <= sensor_min[i] ||
        (sensor_max[i] - sensor_min[i]) < QTR_NOISE_THRESHOLD) {
      return HAL_ERROR;
    }
  }

  ConfigureAnalogPins();
  __HAL_RCC_ADC12_CLK_ENABLE();
  __HAL_RCC_ADC34_CLK_ENABLE();

  if (ADC_Initialize(&adc1, ADC1) != HAL_OK) return HAL_ERROR;
  if (ADC_Initialize(&adc3, ADC3) != HAL_OK) return HAL_ERROR;

  initial.line_position = QTR_LINE_CENTER;
  initial.sample_tick = HAL_GetTick();
  PublishReading(&initial);
  last_sample_tick = 0U;
  have_sampled = 0U;
  black_mask = 0U;
  return HAL_OK;
}

static HAL_StatusTypeDef ReadAllSensors(QTR_Reading *reading) {
  for (uint32_t i = 1U; i < QTR_SENSOR_COUNT; i++) {
    if (ADC_Read(&adc1, adc1_channels[i - 1U], &reading->raw[i]) != HAL_OK)
      return HAL_ERROR;
  }

  /* S1 is PB1/ADC3_IN1; S2..S8 use the seven ADC1 inputs above. */
  if (ADC_Read(&adc3, ADC_CHANNEL_1, &reading->raw[0]) != HAL_OK)
    return HAL_ERROR;

  return HAL_OK;
}

void QTR_Service(void) {
  QTR_Reading reading = {0};
  QTR_Reading previous;
  uint32_t now = HAL_GetTick();
  uint32_t weighted_sum = 0U;
  uint32_t signal_sum = 0U;

  if (have_sampled != 0U &&
      (uint32_t)(now - last_sample_tick) < QTR_SAMPLE_PERIOD_MS) {
    return;
  }

  last_sample_tick = now;
  have_sampled = 1U;
  QTR_GetReading(&previous);

  if (ReadAllSensors(&reading) != HAL_OK) {
    reading = previous;
    reading.valid = 0U;
    reading.line_found = 0U;
    reading.sample_tick = now;
    PublishReading(&reading);
    return;
  }

  for (uint32_t i = 0U; i < QTR_SENSOR_COUNT; i++) {
    uint32_t span = (uint32_t)sensor_max[i] - sensor_min[i];
    uint32_t raw_above_min = (reading.raw[i] > sensor_min[i])
                                 ? (uint32_t)reading.raw[i] - sensor_min[i]
                                 : 0U;
    uint32_t normalized = (raw_above_min * 1000U) / span;
    uint32_t signal;

    if (normalized > 1000U) normalized = 1000U;
    reading.calibrated[i] = (uint16_t)normalized;

    if (normalized >= QTR_BLACK_THRESHOLD) {
      black_mask |= (uint8_t)(1U << i);
    } else if (normalized <= QTR_WHITE_THRESHOLD) {
      black_mask &= (uint8_t)~(1U << i);
    }

    signal = (normalized > QTR_WHITE_THRESHOLD)
                 ? normalized - QTR_WHITE_THRESHOLD
                 : 0U;
    if (signal <= QTR_NOISE_THRESHOLD) signal = 0U;

#if QTR_REVERSE_ORDER
    weighted_sum += signal * ((QTR_SENSOR_COUNT - 1U - i) * 1000U);
#else
    weighted_sum += signal * (i * 1000U);
#endif
    signal_sum += signal;
  }

  if (signal_sum > 0U && black_mask != 0U)
    reading.line_position = (uint16_t)(weighted_sum / signal_sum);
  else
    reading.line_position = previous.line_position;

  reading.black_mask = black_mask;
  reading.line_found = (black_mask != 0U) ? 1U : 0U;
  if (reading.line_found != 0U) {
    reading.line_error = (int16_t)((int32_t)reading.line_position -
                                    (int32_t)QTR_LINE_CENTER);
    reading.last_line_tick = now;
  } else {
    reading.line_error = previous.line_error;
    reading.last_line_tick = previous.last_line_tick;
  }
  reading.valid = 1U;
  reading.sample_tick = now;
  PublishReading(&reading);
}

void QTR_GetReading(QTR_Reading *reading) {
  uint32_t primask;

  if (reading == NULL) return;

  primask = __get_PRIMASK();
  __disable_irq();
  for (uint32_t i = 0U; i < QTR_SENSOR_COUNT; i++) {
    reading->raw[i] = latest_reading.raw[i];
    reading->calibrated[i] = latest_reading.calibrated[i];
  }
  reading->line_position = latest_reading.line_position;
  reading->line_error = latest_reading.line_error;
  reading->black_mask = latest_reading.black_mask;
  reading->line_found = latest_reading.line_found;
  reading->valid = latest_reading.valid;
  reading->sample_tick = latest_reading.sample_tick;
  reading->last_line_tick = latest_reading.last_line_tick;
  if (primask == 0U) __enable_irq();

  if (reading->valid != 0U &&
      (uint32_t)(HAL_GetTick() - reading->sample_tick) > QTR_STALE_MS) {
    reading->valid = 0U;
    reading->line_found = 0U;
  }
}
