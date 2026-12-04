#ifndef QTR_H
#define QTR_H

#include "stm32f3xx_hal.h"
#include <stdint.h>

typedef struct {
  uint16_t raw[8];
  uint16_t calibrated[8];
  uint16_t line_position;
  int16_t line_error;
  uint8_t black_mask;
  uint8_t line_found;
  uint8_t valid;
  uint32_t sample_tick;
  uint32_t last_line_tick;
} QTR_Reading;

HAL_StatusTypeDef QTR_Init(void);
void QTR_Service(void);
void QTR_GetReading(QTR_Reading *reading);

#endif /* QTR_H */
