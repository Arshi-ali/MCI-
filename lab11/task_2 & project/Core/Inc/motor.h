#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f3xx_hal.h"
#include <stdint.h>

void MotorDriver_Init(TIM_HandleTypeDef *timer);
HAL_StatusTypeDef MotorDriver_StartPWM(void);
void MotorDriver_Stop(void);
void MotorDriver_Drive(float command);
void MotorDriver_DriveDifferential(float left_command, float right_command);
void MotorDriver_GetAppliedPWM(int16_t *right_pwm, int16_t *left_pwm);

#endif /* MOTOR_H */
