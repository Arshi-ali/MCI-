#include "motor.h"
#include "config.h"

#include <math.h>
#include <stddef.h>

static TIM_HandleTypeDef *motor_timer;
static volatile int16_t applied_pwm_right;
static volatile int16_t applied_pwm_left;

static uint16_t NonlinearPWM(float magnitude) {
  if (magnitude > MAX_PWM) magnitude = MAX_PWM;

#if DEADBAND_COMP
  float compensation = PWM_M *
      (1.0f - expf(-magnitude / PWM_SMOOTH));
  magnitude += compensation * (1.0f - magnitude / MAX_PWM);
#endif

  if (magnitude > MAX_PWM) magnitude = MAX_PWM;
  return (uint16_t)magnitude;
}

static uint16_t CommandToPWM(float command) {
  float magnitude = fabsf(command);
  uint16_t pwm;

  if (!isfinite(command) || magnitude < PWM_ACTIVATION) return 0U;

  pwm = NonlinearPWM(magnitude);
  if (pwm < PWM_MIN) pwm = PWM_MIN;
  if (pwm > MAX_PWM) pwm = (uint16_t)MAX_PWM;
  return pwm;
}

void MotorDriver_Init(TIM_HandleTypeDef *timer) {
  motor_timer = timer;
  applied_pwm_right = 0;
  applied_pwm_left = 0;
}

HAL_StatusTypeDef MotorDriver_StartPWM(void) {
  HAL_StatusTypeDef status;

  if (motor_timer == NULL) return HAL_ERROR;

  status = HAL_TIM_PWM_Start(motor_timer, TIM_CHANNEL_1);
  if (status != HAL_OK) return status;

  status = HAL_TIM_PWM_Start(motor_timer, TIM_CHANNEL_2);
  if (status != HAL_OK) {
    (void)HAL_TIM_PWM_Stop(motor_timer, TIM_CHANNEL_1);
  }

  return status;
}

void MotorDriver_Stop(void) {
  if (motor_timer != NULL) {
    __HAL_TIM_SET_COMPARE(motor_timer, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(motor_timer, TIM_CHANNEL_2, 0U);
  }

  applied_pwm_right = 0;
  applied_pwm_left = 0;
}

void MotorDriver_Drive(float command) {
  float magnitude = fabsf(command);
  uint16_t pwm;
  uint8_t right_forward;
  uint8_t left_forward;

  if (motor_timer == NULL || !isfinite(command) ||
      magnitude < PWM_ACTIVATION) {
    MotorDriver_Stop();
    return;
  }

  pwm = NonlinearPWM(magnitude);
  if (pwm < PWM_MIN) pwm = PWM_MIN;
  if (pwm > MAX_PWM) pwm = (uint16_t)MAX_PWM;

  right_forward = (command > 0.0f) ^ RIGHT_MOTOR_REVERSED;
  left_forward = (command > 0.0f) ^ LEFT_MOTOR_REVERSED;

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2,
                    right_forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8,
                    right_forward ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1,
                    left_forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0,
                    left_forward ? GPIO_PIN_RESET : GPIO_PIN_SET);

  __HAL_TIM_SET_COMPARE(motor_timer, TIM_CHANNEL_1, pwm);
  __HAL_TIM_SET_COMPARE(motor_timer, TIM_CHANNEL_2, pwm);

  applied_pwm_right = (command > 0.0f) ? (int16_t)pwm : -(int16_t)pwm;
  applied_pwm_left = (command > 0.0f) ? (int16_t)pwm : -(int16_t)pwm;
}

void MotorDriver_DriveDifferential(float left_command, float right_command) {
  uint16_t right_pwm;
  uint16_t left_pwm;
  uint8_t right_forward;
  uint8_t left_forward;

  if (motor_timer == NULL || !isfinite(left_command) ||
      !isfinite(right_command)) {
    MotorDriver_Stop();
    return;
  }

  /* Preserve the original one-expf motor path while no steering is needed. */
  if (left_command == right_command) {
    MotorDriver_Drive(left_command);
    return;
  }

  right_pwm = CommandToPWM(right_command);
  left_pwm = CommandToPWM(left_command);
  if (right_pwm == 0U && left_pwm == 0U) {
    MotorDriver_Stop();
    return;
  }

  right_forward = (right_command > 0.0f) ^ RIGHT_MOTOR_REVERSED;
  left_forward = (left_command > 0.0f) ^ LEFT_MOTOR_REVERSED;

  if (right_pwm != 0U) {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2,
                      right_forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8,
                      right_forward ? GPIO_PIN_RESET : GPIO_PIN_SET);
  }
  if (left_pwm != 0U) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1,
                      left_forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0,
                      left_forward ? GPIO_PIN_RESET : GPIO_PIN_SET);
  }

  __HAL_TIM_SET_COMPARE(motor_timer, TIM_CHANNEL_1, right_pwm);
  __HAL_TIM_SET_COMPARE(motor_timer, TIM_CHANNEL_2, left_pwm);

  applied_pwm_right = (right_pwm == 0U) ? 0 :
      ((right_command > 0.0f) ? (int16_t)right_pwm : -(int16_t)right_pwm);
  applied_pwm_left = (left_pwm == 0U) ? 0 :
      ((left_command > 0.0f) ? (int16_t)left_pwm : -(int16_t)left_pwm);
}

void MotorDriver_GetAppliedPWM(int16_t *right_pwm, int16_t *left_pwm) {
  if (right_pwm != NULL) *right_pwm = applied_pwm_right;
  if (left_pwm != NULL) *left_pwm = applied_pwm_left;
}
