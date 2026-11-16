/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct {
  int16_t x_r, y_r, z_r;                 // raw counts
  float x, y, z;                         // scaled (g for accel, dps for gyro)
  float x_offset, y_offset, z_offset;    // calibration offsets
} sensor;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define DT            0.01f      // 100 Hz, must match TIM6 (PSC 479, ARR 999)
#define ALPHA         0.98f      // gyro weight in the complementary filter
#define RAD_TO_DEG    57.2958f
#define CAL_SAMPLES   100        // one startup calibration, approximately 1 second
#define CAL_STILL_DPS 12.0f      // maximum gyro rate spread during calibration
#define CAL_UPRIGHT_TOL_DEG 20.0f // reject startup if tilted too far from upright
#define CAL_GRAVITY_MIN_G 0.65f  // gravity magnitude sanity check
#define CAL_GRAVITY_MAX_G 1.35f
#define UART_DIVIDER  5          // 100 Hz / 5 = 20 Hz print rate

#define ACC_SCALE     0.0039f    // g per LSB (10-bit, 3.9 mg/LSB)
#define GYRO_SENS     0.0175f    // dps per LSB at 500 dps full scale
#define ACC_SIGN      1.0f       // flip to -1.0f if the angle sign is wrong
#define GYRO_SIGN     1.0f       // verify sign against accelerometer angle

// ---------------- Balance controller (PID) ----------------
//   command = KP * error  +  KI * (sum of error * DT)  +  KD * gyro_rate
//   error     = filtered angle - upright reference   (degrees)
//   gyro_rate = angular velocity from the gyro        (deg/s)  -> the D term
#define ENABLE_MOTORS  1         // 0 = monitor only, 1 = allow motors
#define MOTOR_SIGN     1.0f      // change to -1.0 if correction goes wrong way
#define KP             14.0f     // to try a stiffer Kp raise KD with it: KD = KP / 14
#define KD             1.0f      // (16 -> 1.15, 18 -> 1.3, 20 -> 1.45)
#define KI             0.0f      // tested: balances well
#define I_LIMIT        40.0f     // the I term can never exceed +-this (anti-windup)
#define I_ZONE_DEG     10.0f     // the I term only accumulates when |error| < this
#define MAX_PWM        650.0f    // PWM timer period is 999
#define MIN_PWM        140.0f    // lowest PWM at which the motors actually move
#define FALL_ANGLE_DEG 55.0f     // beyond this tilt the motors are switched off

/* Gyroscope (SPI) */
#define G_CTRL_REG1   0x20
#define G_CTRL_REG1_V 0xCF       // 760 Hz ODR, power on, XYZ enabled
#define G_CTRL_REG4   0x23
#define G_CTRL_REG4_V 0x10       // FS bits 01 -> +-500 dps (default 00 = +-245 dps)
#define G_OUT_X_L     0x28
#define G_OUT_X_H     0x29
#define G_OUT_Y_L     0x2A
#define G_OUT_Y_H     0x2B
#define G_OUT_Z_L     0x2C
#define G_OUT_Z_H     0x2D
#define SPI_READ_BIT  0x80       // bit 7 = 1 -> read, bit 6 = 0 -> no auto-increment
 
/* Accelerometer (I2C) */
#define LSM_W         0x32
#define LSM_R         0x33
#define A_CTRL_REG1   0x20
#define A_CTRL_REG4   0x23
#define A_OUT_X_L     0x28
#define A_OUT_X_H     0x29
#define A_OUT_Y_L     0x2A
#define A_OUT_Y_H     0x2B
#define A_OUT_Z_L     0x2C
#define A_OUT_Z_H     0x2D

#define RIGHT_MOTOR_REVERSED 0 // change to 1 if right wheel runs backwards
#define LEFT_MOTOR_REVERSED  0 // change to 1 if left wheel runs backwards
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

PCD_HandleTypeDef hpcd_USB_FS;

/* USER CODE BEGIN PV */

sensor acc  = {0};
sensor gyro = {0};

volatile float shared_angle = 0;         // filtered angle
volatile float shared_output = 0;        // requested PID output (for UART)
volatile float shared_integral = 0;      // I term (for UART)
volatile int16_t shared_applied_pwm = 0; // signed PWM actually sent to the motors
float upright_angle = 0;                 // reference measured at startup
volatile uint8_t controller_enabled = 0;
volatile float shared_acc   = 0;         // accelerometer angle
volatile float shared_gyro  = 0;         // gyro rate
volatile uint8_t  display_flag = 0;
volatile uint32_t i2c_errors   = 0;

char msg[128];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USB_PCD_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */

// Motor shield: D10=PC6 TIM3_CH1, D9=PC7 TIM3_CH2
// D8=PC2, D12=PC8, D7=PA1, D6=PB0

// void RightMotor_Forward(uint16_t speed);
// void RightMotor_Backward(uint16_t speed);

// void LeftMotor_Forward(uint16_t speed);
// void LeftMotor_Backward(uint16_t speed);

void Motors_Stop(void);  // Declare before Calibrate_Startup() calls it


static inline void cs_low(void)  { HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET); }
static inline void cs_high(void) { HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET); }
 
void gyro_write_reg(uint8_t reg, uint8_t val) {
  uint8_t tx[2] = { (uint8_t)(reg & 0x3F), val }; 
  uint8_t rx[2];
  cs_low();
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 10);
  cs_high();
}
 
// Read one register: transmit the address, then receive the value
uint8_t gyro_read_reg(uint8_t reg) {
  uint8_t cmd = SPI_READ_BIT | reg;
  uint8_t val = 0;
  cs_low();
  HAL_SPI_Transmit(&hspi1, &cmd, 1, 5);
  HAL_SPI_Receive(&hspi1, &val, 1, 5);
  cs_high();
  return val;
}
 
// Read a low/high register pair and merge into a signed 16-bit value
int16_t gyro_read_axis(uint8_t low_reg, uint8_t high_reg) {
  uint8_t low  = gyro_read_reg(low_reg);
  uint8_t high = gyro_read_reg(high_reg);
  return (int16_t)(((uint16_t)high << 8) | low);
}
 
void Init_Gyro(void) {
  cs_high();                                    // CS idles high
  gyro_write_reg(G_CTRL_REG4, G_CTRL_REG4_V);   // full scale +-500 dps
  gyro_write_reg(G_CTRL_REG1, G_CTRL_REG1_V);   // power on, enable XYZ
}
 
// Raw reads, scaled to dps, offset removed
void Read_Gyro(sensor *g) {
  g->x_r = gyro_read_axis(G_OUT_X_L, G_OUT_X_H);
  g->y_r = gyro_read_axis(G_OUT_Y_L, G_OUT_Y_H);
  g->z_r = gyro_read_axis(G_OUT_Z_L, G_OUT_Z_H);
  g->x = g->x_r * GYRO_SENS - g->x_offset;
  g->y = g->y_r * GYRO_SENS - g->y_offset;
  g->z = g->z_r * GYRO_SENS - g->z_offset;
}

/* ---------- Accelerometer (I2C): one register per read ---------- */
uint8_t lsm_read_reg(uint8_t reg) {
  uint8_t val = 0;
  if (HAL_I2C_Mem_Read(&hi2c1, LSM_R, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 5) != HAL_OK)
    i2c_errors++;
  return val;
}
 
void lsm_write_reg(uint8_t reg, uint8_t val) {
  HAL_I2C_Mem_Write(&hi2c1, LSM_W, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10);
}
 
// Low + high byte merged, shifted right 6 (10-bit left-justified data)
int16_t lsm_read_axis(uint8_t low_reg, uint8_t high_reg) {
  uint8_t low  = lsm_read_reg(low_reg);
  uint8_t high = lsm_read_reg(high_reg);
  return ((int16_t)(((uint16_t)high << 8) | low)) >> 6;
}
 
void Init_LSM(void) {
  lsm_write_reg(A_CTRL_REG1, 0x67);   // 200 Hz, normal mode, XYZ enabled
  lsm_write_reg(A_CTRL_REG4, 0x80);   // BDU on, +-2g
}
 
void Read_LSM(sensor *a) {
  a->x_r = lsm_read_axis(A_OUT_X_L, A_OUT_X_H);
  a->y_r = lsm_read_axis(A_OUT_Y_L, A_OUT_Y_H);
  a->z_r = lsm_read_axis(A_OUT_Z_L, A_OUT_Z_H);
  a->x = a->x_r * ACC_SCALE - a->x_offset;
  a->y = a->y_r * ACC_SCALE - a->y_offset;
  a->z = a->z_r * ACC_SCALE - a->z_offset;
}
 
/* ---------- Calibration (board flat and still) ---------- */
void Offset_Gyro(sensor *g) {
  float sx = 0, sy = 0, sz = 0;
  g->x_offset = g->y_offset = g->z_offset = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    Read_Gyro(g);
    sx += g->x; sy += g->y; sz += g->z;
    HAL_Delay(10);
  }
  g->x_offset = sx / CAL_SAMPLES;
  g->y_offset = sy / CAL_SAMPLES;
  g->z_offset = sz / CAL_SAMPLES;
}
 
void Offset_LSM(sensor *a) {
  float sx = 0, sy = 0, sz = 0;
  a->x_offset = a->y_offset = a->z_offset = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    Read_LSM(a);
    sx += a->x; sy += a->y; sz += a->z;
    HAL_Delay(10);
  }
  // Do not subtract gravity as an accelerometer bias: robot is upright.
  a->x_offset = a->y_offset = a->z_offset = 0.0f;
}
 
/* ---------- One-time startup calibration ---------- */
// Hold the robot physically upright and still while the red LED is on.
// Take one set of samples to calculate the gyro Y offset and upright reference.
// If the samples are not valid, do NOT arm the motors; reset to try again.
// This calibration is NOT repeated during balancing.
uint8_t Calibrate_Startup(void)
{
    float sum_gy = 0.0f;
    float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
    float gy_min = 1000.0f, gy_max = -1000.0f;

    Motors_Stop();
    HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_SET); // Red LED ON: keep still

    // Remove any previous bias before taking the gyro readings.
    gyro.x_offset = 0.0f;
    gyro.y_offset = 0.0f;
    gyro.z_offset = 0.0f;

    for (int i = 0; i < CAL_SAMPLES; i++) {
        Read_Gyro(&gyro);
        Read_LSM(&acc);

        if (i2c_errors != 0) {
            const char *error_msg = "CAL FAILED: sensor read error; reset board\r\n";
            HAL_UART_Transmit(&huart2, (uint8_t *)error_msg,
                              strlen(error_msg), 30);
            return 0; // Red LED stays ON, motors stay OFF
        }

        sum_gy += gyro.y;
        sum_ax += acc.x;
        sum_ay += acc.y;
        sum_az += acc.z;
        if (gyro.y < gy_min) gy_min = gyro.y;
        if (gyro.y > gy_max) gy_max = gyro.y;
        HAL_Delay(10);
    }

    float gyro_spread = gy_max - gy_min;
    float gyro_bias = sum_gy / CAL_SAMPLES;
    float gravity_g = sqrtf(sum_ax * sum_ax + sum_ay * sum_ay +
                            sum_az * sum_az) / CAL_SAMPLES;

    // Average the gravity vector BEFORE atan2f to avoid +/-180 deg wrap issues.
    float measured_upright = ACC_SIGN * atan2f(sum_ax, sum_az) * RAD_TO_DEG;

    // This mounting has the upright angle near +180 or -180 degrees.
    float from_upright = fabsf(180.0f - fabsf(measured_upright));

    uint8_t valid = isfinite(measured_upright) && isfinite(gyro_bias) &&
                    isfinite(gyro_spread) && isfinite(gravity_g) &&
                    gyro_spread < CAL_STILL_DPS &&
                    from_upright < CAL_UPRIGHT_TOL_DEG &&
                    gravity_g > CAL_GRAVITY_MIN_G &&
                    gravity_g < CAL_GRAVITY_MAX_G;

    if (!valid) {
        snprintf(msg, sizeof(msg),
                 "CAL FAILED: angle=%.2f spread=%.2f gravity=%.2f; reset upright\r\n",
                 measured_upright, gyro_spread, gravity_g);
        HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 30);
        return 0; // Do not accept a bad starting angle
    }

    gyro.y_offset = gyro_bias;
    upright_angle = measured_upright; // This stays fixed during balancing
    shared_angle = upright_angle;     // Initialize filter at same reference

    snprintf(msg, sizeof(msg),
             "CAL OK: upright=%.2f deg, gyro_bias=%.2f dps, spread=%.2f dps\r\n",
             upright_angle, gyro.y_offset, gyro_spread);
    HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 30);

    HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_RESET); // Red LED OFF: done
    return 1;
}

/* ---------- Angle math ---------- */
// Tilt about the Y axis: gravity moves between the X and Z axes
float Acc_Angle(const sensor *a) {
  return ACC_SIGN * atan2f(a->x, a->z) * RAD_TO_DEG;
}

// angle = 0.98 * (angle + gyro * dt) + 0.02 * acc
float Filter_Angle(float prev_angle, float gyro_rate, float acc_angle)
{
    float predicted = prev_angle + gyro_rate * DT;
    float difference = acc_angle - predicted;
    // Handle the transition between +180 and -180 degrees
    while (difference > 180.0f)
        difference -= 360.0f;
    while (difference < -180.0f)
        difference += 360.0f;
    return predicted + (1.0f - ALPHA) * difference;
}

// Angle error in degrees, wrapped to -180..180 (the angle sits near +-180 on this mounting).
float Angle_Error(float angle) {
  float error = angle - upright_angle;
  while (error > 180.0f) error -= 360.0f;
  while (error < -180.0f) error += 360.0f;
  return error;
}

void Motors_Stop(void) {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    shared_applied_pwm = 0;
}

// command is in "PWM-like" units. The motors do not move below MIN_PWM, so the output
// starts at MIN_PWM and grows with |command|, reaching MAX_PWM when |command| = MAX_PWM.
void Motors_Drive(float command)
{
    float magnitude = fabsf(command);
    if (!isfinite(command) || magnitude < 1.0f) {
        Motors_Stop();
        return;
    }

    magnitude = MIN_PWM + magnitude * (MAX_PWM - MIN_PWM) / MAX_PWM;
    if (magnitude > MAX_PWM) magnitude = MAX_PWM;
    uint16_t pwm = (uint16_t)magnitude;

    uint8_t right_forward = (command > 0.0f) ^ RIGHT_MOTOR_REVERSED;
    uint8_t left_forward  = (command > 0.0f) ^ LEFT_MOTOR_REVERSED;

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, right_forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, right_forward ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, left_forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, left_forward ? GPIO_PIN_RESET : GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm);
    shared_applied_pwm = (command > 0.0f) ? (int16_t)pwm : -(int16_t)pwm;
}

// Prints: accelerometer angle, gyro rate, filtered angle, PID output, enable flag,
// motor_on=1 when PWM is commanded, motor_on=0 when motors are commanded off.
// signed PWM sent to motors and I term. 0 PWM after a fall is intentional.
void Print_Angle(float acc_a, float gyro_r, float angle, float output, int enable, int motor_on, int applied, float integral)
{
    snprintf(msg, sizeof(msg), "%.2f,%.2f,%.2f,%.1f,%d,%d,%d,%.1f\r\n",
             acc_a, gyro_r, angle, output, enable, motor_on, applied, integral);
    HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 30);
}

// Runs every 10 ms (TIM6 interrupt): read sensors -> angle -> PID -> motors.
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM6) return;

  static uint8_t counter = 0;
  static float integral = 0.0f;   // the I term, in the same units as the PID output

  // Step 1: read sensors
  uint32_t errors_before = i2c_errors;
  Read_LSM(&acc);
  Read_Gyro(&gyro);
  if (i2c_errors != errors_before) {
    controller_enabled = 0; // sensor fault: stop, needs reset to retry
    Motors_Stop();
    return;
  }

  // Step 2: angle from accel, rate from gyro (Y axis), complementary filter
  float acc_angle  = Acc_Angle(&acc);
  float gyro_rate  = GYRO_SIGN * gyro.y;
  float new_angle  = Filter_Angle(shared_angle, gyro_rate, acc_angle);

  // Step 3: publish shared values
  shared_acc   = acc_angle;
  shared_gyro  = gyro_rate;
  shared_angle = new_angle;

  // Step 4: PID
  float error = Angle_Error(new_angle);

  // I term: adds up the error over time, so a constant lean (wrong balance point)
  // slowly builds a correction. Only near upright, and clamped (anti-windup).
  if (fabsf(error) < I_ZONE_DEG) {
    integral += KI * error * DT;
    if (integral >  I_LIMIT) integral =  I_LIMIT;
    if (integral < -I_LIMIT) integral = -I_LIMIT;
  }

  float command = MOTOR_SIGN * (KP * error + integral + KD * gyro_rate);

  if (!isfinite(new_angle) || !isfinite(command) || fabsf(error) > FALL_ANGLE_DEG) {
    controller_enabled = 0; // fallen or invalid reading; reset to re-arm
  }
  shared_output   = command;   // show the PID command even in monitor-only mode
  shared_integral = integral;
  if (controller_enabled) Motors_Drive(command);
  else { Motors_Stop(); integral = 0.0f; }

  // Step 5: slow down UART rate (100 Hz / 5 = 20 Hz)
  if (++counter >= UART_DIVIDER) {
    counter = 0;
    display_flag = 1;
  }
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// /* =============== RIGHT MOTOR =============== */
// void RightMotor_Forward(uint16_t speed)
// {
//     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET);    // D8 = PC2
//     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);  // D12 = PC8
//     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, speed);  // D10 = PC6
// }

// void RightMotor_Backward(uint16_t speed)
// {
//     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);  // D8 = PC2
//     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_SET);    // D12 = PC8
//     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, speed);  // D10 = PC6
// }

// /* ================ LEFT MOTOR ================ */
// void LeftMotor_Forward(uint16_t speed)
// {
//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);    // D7 = PA1
//     HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);  // D6 = PB0
//     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, speed);  // D9 = PC7
// }

// void LeftMotor_Backward(uint16_t speed)
// {
//     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);  // D7 = PA1
//     HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);    // D6 = PB0
//     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, speed);  // D9 = PC7
// }

// void Motors_Stop(void)
// {
//     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
//     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
// }

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USB_PCD_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */

  // Keep motors stopped during initialization
  Motors_Stop();

  // Initialize sensors first
  Init_Gyro();
  HAL_Delay(100);

  Init_LSM();
  HAL_Delay(100);

  // Open COM7 and press RESET with the robot held upright and still.
  // Calibrate ONCE, before enabling PWM or the control timer.
  const char *cal_start = "CAL: hold robot upright and STILL for 1 second\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)cal_start, strlen(cal_start), 30);
  if (!Calibrate_Startup()) {
      Motors_Stop();
      Error_Handler();        // Do not enable motors after a bad calibration
  }

  // CSV columns for all subsequent measurements, at about 20 lines/second.
  const char *csv_header = "acc_deg,gyro_dps,filtered_deg,pid_command,enabled,motor_on,applied_pwm,i_term\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)csv_header, strlen(csv_header), 30);

  // Start both PWM channels
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
      Error_Handler();

  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK)
      Error_Handler();

  Motors_Stop();

  // Enable controller only after everything is ready
  controller_enabled = ENABLE_MOTORS;

  // Start the 100 Hz control timer LAST
  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
      Error_Handler();

/* USER CODE END 2 */


  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    if (display_flag)
    {
      display_flag = 0;
      __disable_irq();                // copy the shared values without the interrupt changing them
      float a = shared_acc;
      float g = shared_gyro;
      float f = shared_angle;
      float u = shared_output;
      int enabled = controller_enabled;
      int applied = shared_applied_pwm;
      float i_term = shared_integral;
      __enable_irq();
      int motor_on = (applied != 0);  // 1: nonzero PWM commanded; 0: stopped
      Print_Angle(a, g, f, u, enabled, motor_on, applied, i_term);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB|RCC_PERIPHCLK_USART2
                              |RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00201D2B;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 47;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 479;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USB Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_PCD_Init(void)
{

  /* USER CODE BEGIN USB_Init 0 */

  /* USER CODE END USB_Init 0 */

  /* USER CODE BEGIN USB_Init 1 */

  /* USER CODE END USB_Init 1 */
  hpcd_USB_FS.Instance = USB;
  hpcd_USB_FS.Init.dev_endpoints = 8;
  hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_FS.Init.battery_charging_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_Init 2 */

  /* USER CODE END USB_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2|GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pins : DRDY_Pin MEMS_INT3_Pin MEMS_INT4_Pin MEMS_INT1_Pin
                           MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = DRDY_Pin|MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin
                          |MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PE3 LD4_Pin LD3_Pin LD5_Pin
                           LD7_Pin LD9_Pin LD10_Pin LD8_Pin
                           LD6_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_3|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PC2 PC8 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */