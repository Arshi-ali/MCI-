#include "balance.h"

#include "pid.h"
#include "imu.h"
#include "motor.h"
#include "config.h"
#include "uart.h"

#include <math.h>
#include <stddef.h>

typedef struct {
  volatile float accel_angle_deg;
  volatile float gyro_rate_dps;
  volatile float filtered_angle_deg;
  volatile float error_deg;
  volatile float p_term;
  volatile float d_term;
  volatile float i_term;
  volatile float command;
  volatile uint8_t controller_enabled;
  volatile uint8_t display_pending;
} RobotControlState;

static RobotControlState control_state;
static BalancePID_State pid_state;
static float upright_angle_deg;

HAL_StatusTypeDef RobotControl_Init(I2C_HandleTypeDef *i2c,
                                    SPI_HandleTypeDef *spi,
                                    TIM_HandleTypeDef *motor_timer,
                                    UART_HandleTypeDef *uart) {
  float accel_angle_deg;

  if (i2c == NULL || spi == NULL || motor_timer == NULL || uart == NULL)
    return HAL_ERROR;

  control_state.accel_angle_deg = 0.0f;
  control_state.gyro_rate_dps = 0.0f;
  control_state.filtered_angle_deg = 0.0f;
  control_state.error_deg = 0.0f;
  control_state.p_term = 0.0f;
  control_state.d_term = 0.0f;
  control_state.i_term = 0.0f;
  control_state.command = 0.0f;
  control_state.controller_enabled = 0U;
  control_state.display_pending = 0U;
  upright_angle_deg = 0.0f;
  BalancePID_Reset(&pid_state);

  RobotTelemetry_Init(uart);
  MotorDriver_Init(motor_timer);
  MotorDriver_Stop();

  IMU_Bind(i2c, spi);
  IMU_InitGyroscope();
  HAL_Delay(100U);
  IMU_InitAccelerometer();
  HAL_Delay(100U);
  IMU_CalibrateGyroscope(CAL_SAMPLES, 10U);

  if (!IMU_ReadAccelerometerAngle(&accel_angle_deg) ||
      IMU_GetI2CErrors() != 0U || !isfinite(accel_angle_deg)) {
    return HAL_ERROR;
  }

  upright_angle_deg = accel_angle_deg;
  control_state.accel_angle_deg = accel_angle_deg;
  control_state.filtered_angle_deg = accel_angle_deg;

  if (MotorDriver_StartPWM() != HAL_OK) return HAL_ERROR;

  MotorDriver_Stop();
  control_state.controller_enabled = ENABLE_MOTORS;
  return HAL_OK;
}

void RobotControl_Tick(void) {
  static uint8_t print_counter;
  float accel_angle_deg;
  float gyro_rate_dps;
  float filtered_angle_deg;
  float error_deg;
  float command = 0.0f;
  BalancePID_Terms terms = {0.0f, 0.0f, 0.0f};

  if (!IMU_ReadBalanceSample(&accel_angle_deg, &gyro_rate_dps)) {
    control_state.controller_enabled = 0U;
    BalancePID_Reset(&pid_state);
    control_state.p_term = 0.0f;
    control_state.d_term = 0.0f;
    control_state.i_term = 0.0f;
    control_state.command = 0.0f;
    MotorDriver_Stop();
    control_state.display_pending = 1U;
    return;
  }

  filtered_angle_deg = IMU_FilterAngle(
      control_state.filtered_angle_deg, gyro_rate_dps, accel_angle_deg);

  control_state.accel_angle_deg = accel_angle_deg;
  control_state.gyro_rate_dps = gyro_rate_dps;
  control_state.filtered_angle_deg = filtered_angle_deg;

  error_deg = BalancePID_AngleError(filtered_angle_deg, upright_angle_deg);
  if (!isfinite(filtered_angle_deg) || !isfinite(gyro_rate_dps) ||
      !isfinite(error_deg) || fabsf(error_deg) > FALL_ANGLE_DEG) {
    control_state.controller_enabled = 0U;
    BalancePID_Reset(&pid_state);
  }

  if (isfinite(filtered_angle_deg) && isfinite(gyro_rate_dps) &&
      isfinite(error_deg)) {
    command = BalancePID_Update(&pid_state, error_deg, gyro_rate_dps,
                                control_state.controller_enabled, &terms);
  }

  if (!isfinite(command)) {
    control_state.controller_enabled = 0U;
    BalancePID_Reset(&pid_state);
    terms.p_term = 0.0f;
    terms.d_term = 0.0f;
    terms.i_term = 0.0f;
    command = 0.0f;
  }

  control_state.error_deg = error_deg;
  control_state.p_term = terms.p_term;
  control_state.d_term = terms.d_term;
  control_state.i_term = terms.i_term;
  control_state.command = command;

  if (control_state.controller_enabled != 0U) {
    MotorDriver_Drive(command);
  } else {
    MotorDriver_Stop();
    BalancePID_Reset(&pid_state);
  }

  if (++print_counter >= UART_DIVIDER) {
    print_counter = 0U;
    control_state.display_pending = 1U;
  }
}

void RobotControl_Service(void) {
  RobotTelemetryFrame frame;
  int16_t right_pwm;
  int16_t left_pwm;

  if (control_state.display_pending == 0U) return;

  __disable_irq();
  if (control_state.display_pending == 0U) {
    __enable_irq();
    return;
  }

  control_state.display_pending = 0U;
  frame.accel_angle_deg = control_state.accel_angle_deg;
  frame.gyro_rate_dps = control_state.gyro_rate_dps;
  frame.filtered_angle_deg = control_state.filtered_angle_deg;
  frame.error_deg = control_state.error_deg;
  frame.p_term = control_state.p_term;
  frame.d_term = control_state.d_term;
  frame.i_term = control_state.i_term;
  frame.command = control_state.command;
  frame.controller_enabled = control_state.controller_enabled;
  frame.i2c_errors = IMU_GetI2CErrors();
  MotorDriver_GetAppliedPWM(&right_pwm, &left_pwm);
  frame.right_pwm = right_pwm;
  frame.left_pwm = left_pwm;
  __enable_irq();

  RobotTelemetry_Send(&frame);
}
