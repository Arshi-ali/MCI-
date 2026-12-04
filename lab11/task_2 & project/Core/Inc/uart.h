#ifndef UART_H
#define UART_H

#include "stm32f3xx_hal.h"
#include <stdint.h>

typedef struct {
  float accel_angle_deg;
  float gyro_rate_dps;
  float filtered_angle_deg;
  float error_deg;
  float p_term;
  float d_term;
  float i_term;
  float command;
  float line_turn;
  uint8_t controller_enabled;
  int16_t right_pwm;
  uint32_t i2c_errors;
  int16_t left_pwm;
  uint32_t mcu_tick_ms;
  uint8_t qtr_black_mask;
  uint16_t qtr_raw[8];
  uint16_t qtr_calibrated[8];
  uint16_t qtr_position;
  int16_t qtr_error;
  uint8_t qtr_line_found;
  uint8_t qtr_valid;
} RobotTelemetryFrame;

void RobotTelemetry_Init(UART_HandleTypeDef *uart);
void RobotTelemetry_Send(const RobotTelemetryFrame *frame);

#endif /* UART_H */
