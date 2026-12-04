#include "balance.h"

#include "main.h"
#include "config.h"
#include "pid.h"
#include "imu.h"
#include "motor.h"
#include "motion.h"
#include "qtr.h"

#if ENABLE_TELEMETRY
#include "uart.h"
#endif

#include <math.h>
#include <stddef.h>

#if (UPRIGHT_AVERAGING != 0U) && (UPRIGHT_AVERAGING != 1U)
#error "UPRIGHT_AVERAGING must be 0 or 1"
#endif

typedef struct {
  volatile float accel_angle_deg;
  volatile float gyro_rate_dps;
  volatile float filtered_angle_deg;
  volatile float error_deg;
  volatile float p_term;
  volatile float d_term;
  volatile float i_term;
  volatile float command;
  volatile float line_turn;
  volatile uint8_t controller_enabled;
  volatile uint32_t mcu_tick_ms;
  volatile uint8_t qtr_black_mask;
  volatile uint16_t qtr_raw[QTR_SENSOR_COUNT];
  volatile uint16_t qtr_calibrated[QTR_SENSOR_COUNT];
  volatile uint16_t qtr_position;
  volatile int16_t qtr_error;
  volatile uint8_t qtr_line_found;
  volatile uint8_t qtr_valid;
#if ENABLE_TELEMETRY
  volatile uint8_t display_pending;
#endif
} RobotControlState;

static RobotControlState control_state;
static BalancePID_State pid_state;
static float upright_angle_deg;
static float line_integral;
static float previous_line_error;
static uint8_t line_error_initialized;

static void LineController_Reset(void) {
  line_integral = 0.0f;
  previous_line_error = 0.0f;
  line_error_initialized = 0U;
}

static float LineController_Update(float line_error, uint8_t line_found) {
  float derivative = 0.0f;
  float turn;

  if (line_found != 0U) line_integral += line_error * DT;
  if (line_integral > LINE_I_LIMIT) line_integral = LINE_I_LIMIT;
  if (line_integral < -LINE_I_LIMIT) line_integral = -LINE_I_LIMIT;

  if (line_error_initialized != 0U)
    derivative = (line_error - previous_line_error) / DT;
  previous_line_error = line_error;
  line_error_initialized = 1U;

  turn = LINE_STEERING_SIGN *
      (LINE_KP * line_error + LINE_KI * line_integral + LINE_KD * derivative);
  if (turn > LINE_TURN_LIMIT) turn = LINE_TURN_LIMIT;
  if (turn < -LINE_TURN_LIMIT) turn = -LINE_TURN_LIMIT;
  return turn;
}

#if UPRIGHT_AVERAGING == 1U
static void WaitForSamplePeriod(uint32_t sample_start, uint32_t period_ms) {
  uint32_t elapsed = HAL_GetTick() - sample_start;

  if (elapsed < period_ms) HAL_Delay(period_ms - elapsed);
}
#endif

static uint8_t CalibrateUprightReference(void) {
#if UPRIGHT_AVERAGING == 1U
  float accel_angle_deg;
  float gyro_rate_dps;
  float angle_sum = 0.0f;
  uint32_t total_samples = (uint32_t)SETPOINT_SETTLE + SETPOINT_SAMPLES;
  uint32_t initial_sample_start = HAL_GetTick();

  if (SETPOINT_SAMPLES == 0U ||
      !IMU_ReadBalanceSample(&accel_angle_deg, &gyro_rate_dps)) {
    return 0U;
  }

  /* Start the complementary filter from a valid accelerometer angle. */
  control_state.accel_angle_deg = accel_angle_deg;
  control_state.gyro_rate_dps = gyro_rate_dps;
  control_state.filtered_angle_deg = accel_angle_deg;
  WaitForSamplePeriod(initial_sample_start, SETPOINT_DELAY_MS);

  for (uint32_t i = 0U; i < total_samples; i++) {
    uint32_t sample_start = HAL_GetTick();

    if (!IMU_ReadBalanceSample(&accel_angle_deg, &gyro_rate_dps)) return 0U;

    control_state.accel_angle_deg = accel_angle_deg;
    control_state.gyro_rate_dps = gyro_rate_dps;
    control_state.filtered_angle_deg = IMU_FilterAngle(
        control_state.filtered_angle_deg, gyro_rate_dps, accel_angle_deg);
    if (!isfinite(control_state.filtered_angle_deg)) return 0U;

    if (i >= SETPOINT_SETTLE) {
      angle_sum += control_state.filtered_angle_deg;
    }

    WaitForSamplePeriod(sample_start, SETPOINT_DELAY_MS);
  }

  upright_angle_deg = angle_sum / (float)SETPOINT_SAMPLES;
#else
  if (!IMU_ReadAccelerometerAngle(&upright_angle_deg)) return 0U;
  control_state.accel_angle_deg = upright_angle_deg;
  control_state.filtered_angle_deg = upright_angle_deg;
#endif

  return isfinite(upright_angle_deg) ? 1U : 0U;
}

/* Use existing Discovery-board LEDs to show the controller state. */
static void Status_Update(void) {
  uint16_t status_leds = LD3_Pin | LD4_Pin | LD5_Pin | LD6_Pin;
  uint16_t active_led;

  if (control_state.controller_enabled == 0U) {
    active_led = LD3_Pin;
  } else {
    switch (Motion_GetState()) {
      case MOTION_STATE_WAITING:
        active_led = LD5_Pin;
        break;
      case MOTION_STATE_RAMPING:
      case MOTION_STATE_FOLLOWING:
        active_led = LD4_Pin;
        break;
      case MOTION_STATE_BALANCING:
      default:
        active_led = LD6_Pin;
        break;
    }
  }

  HAL_GPIO_WritePin(GPIOE, status_leds, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOE, active_led, GPIO_PIN_SET);
}

static void StopAfterFault(void) {
  control_state.controller_enabled = 0U;
  control_state.error_deg = 0.0f;
  control_state.p_term = 0.0f;
  control_state.d_term = 0.0f;
  control_state.i_term = 0.0f;
  control_state.command = 0.0f;
  Motion_Reset();
  BalancePID_Reset(&pid_state);
  MotorDriver_Stop();
  Status_Update();
#if ENABLE_TELEMETRY
  control_state.display_pending = 1U;
#endif
}

HAL_StatusTypeDef RobotControl_Init(I2C_HandleTypeDef *i2c,
                                    SPI_HandleTypeDef *spi,
                                    TIM_HandleTypeDef *motor_timer,
                                    UART_HandleTypeDef *uart) {
  if (i2c == NULL || spi == NULL || motor_timer == NULL)
    return HAL_ERROR;
#if ENABLE_TELEMETRY
  if (uart == NULL) return HAL_ERROR;
  RobotTelemetry_Init(uart);
#else
  (void)uart;
#endif

  control_state.accel_angle_deg = 0.0f;
  control_state.gyro_rate_dps = 0.0f;
  control_state.filtered_angle_deg = 0.0f;
  control_state.error_deg = 0.0f;
  control_state.p_term = 0.0f;
  control_state.d_term = 0.0f;
  control_state.i_term = 0.0f;
  control_state.command = 0.0f;
  control_state.line_turn = 0.0f;
  control_state.controller_enabled = 0U;
  control_state.mcu_tick_ms = 0U;
  control_state.qtr_black_mask = 0U;
  control_state.qtr_position = QTR_LINE_CENTER;
  control_state.qtr_error = 0;
  control_state.qtr_line_found = 0U;
  control_state.qtr_valid = 0U;
  for (uint32_t i = 0U; i < QTR_SENSOR_COUNT; i++) {
    control_state.qtr_raw[i] = 0U;
    control_state.qtr_calibrated[i] = 0U;
  }
#if ENABLE_TELEMETRY
  control_state.display_pending = 0U;
#endif
  Motion_Init();
  LineController_Reset();
  upright_angle_deg = 0.0f;
  BalancePID_Reset(&pid_state);

  MotorDriver_Init(motor_timer);
  MotorDriver_Stop();

  IMU_Bind(i2c, spi);
  if (!IMU_InitGyroscope()) return HAL_ERROR;
  HAL_Delay(100U);
  IMU_InitAccelerometer();
  HAL_Delay(100U);
  if (!IMU_CalibrateGyroscope(CAL_SAMPLES, 10U)) return HAL_ERROR;

  if (!CalibrateUprightReference()) return HAL_ERROR;

  if (MotorDriver_StartPWM() != HAL_OK) return HAL_ERROR;

  MotorDriver_Stop();
  control_state.controller_enabled = ENABLE_MOTORS;
  Status_Update();
  return HAL_OK;
}

void RobotControl_Tick(void) {
#if ENABLE_TELEMETRY
  static uint8_t print_counter;
#endif
  float accel_angle_deg;
  float gyro_rate_dps;
  float filtered_angle_deg;
  float upright_error_deg;
  float error_deg;
  float command = 0.0f;
  float turn = 0.0f;
  float left_command;
  float right_command;
  uint8_t line_found;
  uint8_t line_recent;
  QTR_Reading qtr_reading;
  BalancePID_Terms terms = {0.0f, 0.0f, 0.0f};

  if (!IMU_ReadBalanceSample(&accel_angle_deg, &gyro_rate_dps)) {
    StopAfterFault();
    return;
  }

  filtered_angle_deg = IMU_FilterAngle(
      control_state.filtered_angle_deg, gyro_rate_dps, accel_angle_deg);
  if (!isfinite(filtered_angle_deg)) {
    StopAfterFault();
    return;
  }

  control_state.accel_angle_deg = accel_angle_deg;
  control_state.gyro_rate_dps = gyro_rate_dps;
  control_state.filtered_angle_deg = filtered_angle_deg;

  QTR_GetReading(&qtr_reading);
  for (uint32_t i = 0U; i < QTR_SENSOR_COUNT; i++) {
    control_state.qtr_raw[i] = qtr_reading.raw[i];
    control_state.qtr_calibrated[i] = qtr_reading.calibrated[i];
  }
  control_state.qtr_position = qtr_reading.line_position;
  control_state.qtr_error = qtr_reading.line_error;
  control_state.qtr_line_found = qtr_reading.line_found;
  control_state.qtr_valid = qtr_reading.valid;
  control_state.qtr_black_mask = qtr_reading.black_mask;
  control_state.mcu_tick_ms = HAL_GetTick();
  line_found = (qtr_reading.valid != 0U && qtr_reading.line_found != 0U)
                   ? 1U
                   : 0U;
  line_recent = line_found;
  if (line_recent == 0U && qtr_reading.valid != 0U &&
      qtr_reading.last_line_tick != 0U &&
      (uint32_t)(HAL_GetTick() - qtr_reading.last_line_tick) <=
          QTR_LINE_LOST_MS) {
    line_recent = 1U;
  }

  upright_error_deg = BalancePID_AngleError(
      filtered_angle_deg, upright_angle_deg, 0.0f);
  if (!isfinite(upright_error_deg) ||
      fabsf(upright_error_deg) > FALL_ANGLE_DEG) {
    StopAfterFault();
    return;
  }

  if (control_state.controller_enabled != 0U) {
    Motion_Update(upright_error_deg, line_found, line_recent);
  } else {
    Motion_Reset();
  }
  Status_Update();

  error_deg = BalancePID_AngleError(filtered_angle_deg, upright_angle_deg,
                                    Motion_GetTiltDeg());
  if (!isfinite(error_deg)) {
    StopAfterFault();
    return;
  }

  command = BalancePID_Update(&pid_state, error_deg, gyro_rate_dps,
                              control_state.controller_enabled, &terms);
  if (!isfinite(command)) {
    StopAfterFault();
    return;
  }

  control_state.error_deg = error_deg;
  control_state.p_term = terms.p_term;
  control_state.d_term = terms.d_term;
  control_state.i_term = terms.i_term;
  control_state.command = command;

  if (control_state.controller_enabled != 0U &&
      Motion_GetState() == MOTION_STATE_FOLLOWING &&
      line_recent != 0U) {
    turn = LineController_Update((float)qtr_reading.line_error, line_found);
  } else {
    LineController_Reset();
  }
  control_state.line_turn = turn;

  if (control_state.controller_enabled != 0U) {
    left_command = command + turn;
    right_command = command - turn;
    MotorDriver_DriveDifferential(left_command, right_command);
  } else {
    MotorDriver_Stop();
    BalancePID_Reset(&pid_state);
  }

#if ENABLE_TELEMETRY
  if (++print_counter >= UART_DIVIDER) {
    print_counter = 0U;
    control_state.display_pending = 1U;
  }
#endif
}

void RobotControl_Service(void) {
#if ENABLE_TELEMETRY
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
  frame.line_turn = control_state.line_turn;
  frame.controller_enabled = control_state.controller_enabled;
  frame.mcu_tick_ms = control_state.mcu_tick_ms;
  frame.qtr_black_mask = control_state.qtr_black_mask;
  for (uint32_t i = 0U; i < QTR_SENSOR_COUNT; i++) {
    frame.qtr_raw[i] = control_state.qtr_raw[i];
    frame.qtr_calibrated[i] = control_state.qtr_calibrated[i];
  }
  frame.qtr_position = control_state.qtr_position;
  frame.qtr_error = control_state.qtr_error;
  frame.qtr_line_found = control_state.qtr_line_found;
  frame.qtr_valid = control_state.qtr_valid;
  frame.i2c_errors = IMU_GetI2CErrors();
  MotorDriver_GetAppliedPWM(&right_pwm, &left_pwm);
  frame.right_pwm = right_pwm;
  frame.left_pwm = left_pwm;
  __enable_irq();

  RobotTelemetry_Send(&frame);
#endif
}
