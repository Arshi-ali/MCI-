#ifndef BALANCE_H
#define BALANCE_H

#include "stm32f3xx_hal.h"

HAL_StatusTypeDef RobotControl_Init(I2C_HandleTypeDef *i2c,
                                    SPI_HandleTypeDef *spi,
                                    TIM_HandleTypeDef *motor_timer,
                                    UART_HandleTypeDef *uart);
void RobotControl_Tick(void);
void RobotControl_Service(void);

#endif /* BALANCE_H */
