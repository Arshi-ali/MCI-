#include "uart.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef *telemetry_uart;
static char telemetry_message[256];

void RobotTelemetry_Init(UART_HandleTypeDef *uart) {
  telemetry_uart = uart;
}

void RobotTelemetry_Send(const RobotTelemetryFrame *frame) {
  if (telemetry_uart == NULL || frame == NULL) return;

  (void)snprintf(telemetry_message, sizeof(telemetry_message),
      "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%d,%lu,%d,%lu,%u,%u,%u\r\n",
      (double)frame->accel_angle_deg,
      (double)frame->gyro_rate_dps,
      (double)frame->filtered_angle_deg,
      (double)frame->error_deg,
      (double)frame->p_term,
      (double)frame->d_term,
      (double)frame->i_term,
      (double)frame->command,
      (unsigned int)frame->controller_enabled,
      (int)frame->right_pwm,
      (unsigned long)frame->i2c_errors,
      (int)frame->left_pwm,
      (unsigned long)frame->mcu_tick_ms,
      (unsigned int)frame->qtr_black_mask,
      (unsigned int)frame->qtr_valid,
      (unsigned int)frame->qtr_line_found);

  (void)HAL_UART_Transmit(telemetry_uart,
      (uint8_t *)telemetry_message,
      (uint16_t)strlen(telemetry_message), 30U);
}
