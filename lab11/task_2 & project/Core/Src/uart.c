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
      "QTR RAW:%u,%u,%u,%u,%u,%u,%u,%u "
      "CAL:%u,%u,%u,%u,%u,%u,%u,%u "
      "POS:%u ERR:%d TURN:%.1f VALID:%u LINE:%u\r\n",
      (unsigned int)frame->qtr_raw[0],
      (unsigned int)frame->qtr_raw[1],
      (unsigned int)frame->qtr_raw[2],
      (unsigned int)frame->qtr_raw[3],
      (unsigned int)frame->qtr_raw[4],
      (unsigned int)frame->qtr_raw[5],
      (unsigned int)frame->qtr_raw[6],
      (unsigned int)frame->qtr_raw[7],
      (unsigned int)frame->qtr_calibrated[0],
      (unsigned int)frame->qtr_calibrated[1],
      (unsigned int)frame->qtr_calibrated[2],
      (unsigned int)frame->qtr_calibrated[3],
      (unsigned int)frame->qtr_calibrated[4],
      (unsigned int)frame->qtr_calibrated[5],
      (unsigned int)frame->qtr_calibrated[6],
      (unsigned int)frame->qtr_calibrated[7],
      (unsigned int)frame->qtr_position,
      (int)frame->qtr_error,
      frame->line_turn,
      (unsigned int)frame->qtr_valid,
      (unsigned int)frame->qtr_line_found);

  (void)HAL_UART_Transmit(telemetry_uart,
      (uint8_t *)telemetry_message,
      (uint16_t)strlen(telemetry_message), 30U);
}
