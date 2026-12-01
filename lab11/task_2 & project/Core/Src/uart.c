#include "uart.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef *telemetry_uart;
static char telemetry_message[160];

void RobotTelemetry_Init(UART_HandleTypeDef *uart) {
  telemetry_uart = uart;
}

void RobotTelemetry_PrintUprightReference(float angle_deg) {
  if (telemetry_uart == NULL) return;

  (void)snprintf(telemetry_message, sizeof(telemetry_message),
                 "UPRIGHT_REFERENCE,%.2f\r\n", angle_deg);
  (void)HAL_UART_Transmit(telemetry_uart,
      (uint8_t *)telemetry_message,
      (uint16_t)strlen(telemetry_message), 30U);
}

void RobotTelemetry_Send(const RobotTelemetryFrame *frame) {
  if (telemetry_uart == NULL || frame == NULL) return;

  (void)snprintf(telemetry_message, sizeof(telemetry_message),
      "%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%u,%d,%lu,%d\r\n",
      frame->accel_angle_deg,
      frame->gyro_rate_dps,
      frame->filtered_angle_deg,
      frame->error_deg,
      frame->p_term,
      frame->d_term,
      frame->i_term,
      frame->command,
      (unsigned int)frame->controller_enabled,
      (int)frame->right_pwm,
      (unsigned long)frame->i2c_errors,
      (int)frame->left_pwm);

  (void)HAL_UART_Transmit(telemetry_uart,
      (uint8_t *)telemetry_message,
      (uint16_t)strlen(telemetry_message), 30U);
}
