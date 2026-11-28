#include "imu.h"
#include "config.h"

#include <math.h>
#include <stddef.h>

typedef struct {
  int16_t x_raw;
  int16_t y_raw;
  int16_t z_raw;
  float x;
  float y;
  float z;
  float x_offset;
  float y_offset;
  float z_offset;
} IMU_Sensor;

static I2C_HandleTypeDef *imu_i2c;
static SPI_HandleTypeDef *imu_spi;
static IMU_Sensor accelerometer;
static IMU_Sensor gyroscope;
static volatile uint32_t i2c_errors;

static void GyroChipSelectLow(void) {
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);
}

static void GyroChipSelectHigh(void) {
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);
}

static void GyroWriteRegister(uint8_t reg, uint8_t value) {
  uint8_t tx[2] = {(uint8_t)(reg & 0x3FU), value};
  uint8_t rx[2];

  if (imu_spi == NULL) return;

  GyroChipSelectLow();
  (void)HAL_SPI_TransmitReceive(imu_spi, tx, rx, 2U, 10U);
  GyroChipSelectHigh();
}

static uint8_t GyroReadRegister(uint8_t reg) {
  uint8_t command = (uint8_t)(SPI_READ_BIT | reg);
  uint8_t value = 0U;

  if (imu_spi == NULL) return value;

  GyroChipSelectLow();
  (void)HAL_SPI_Transmit(imu_spi, &command, 1U, 5U);
  (void)HAL_SPI_Receive(imu_spi, &value, 1U, 5U);
  GyroChipSelectHigh();
  return value;
}

static int16_t GyroReadAxis(uint8_t low_reg, uint8_t high_reg) {
  uint8_t low = GyroReadRegister(low_reg);
  uint8_t high = GyroReadRegister(high_reg);
  return (int16_t)(((uint16_t)high << 8) | low);
}

static void ReadGyroscope(IMU_Sensor *gyro) {
  gyro->x_raw = GyroReadAxis(G_OUT_X_L, G_OUT_X_H);
  gyro->y_raw = GyroReadAxis(G_OUT_Y_L, G_OUT_Y_H);
  gyro->z_raw = GyroReadAxis(G_OUT_Z_L, G_OUT_Z_H);

  gyro->x = gyro->x_raw * GYRO_SENS - gyro->x_offset;
  gyro->y = gyro->y_raw * GYRO_SENS - gyro->y_offset;
  gyro->z = gyro->z_raw * GYRO_SENS - gyro->z_offset;
}

static uint8_t AccelerometerReadRegister(uint8_t reg) {
  uint8_t value = 0U;

  if (imu_i2c == NULL ||
      HAL_I2C_Mem_Read(imu_i2c, LSM_R, reg, I2C_MEMADD_SIZE_8BIT,
                       &value, 1U, 5U) != HAL_OK) {
    i2c_errors++;
  }

  return value;
}

static void AccelerometerWriteRegister(uint8_t reg, uint8_t value) {
  if (imu_i2c == NULL) return;

  (void)HAL_I2C_Mem_Write(imu_i2c, LSM_W, reg,
                          I2C_MEMADD_SIZE_8BIT, &value, 1U, 10U);
}

static int16_t AccelerometerReadAxis(uint8_t low_reg, uint8_t high_reg) {
  uint8_t low = AccelerometerReadRegister(low_reg);
  uint8_t high = AccelerometerReadRegister(high_reg);
  return (int16_t)(((uint16_t)high << 8) | low) >> 6;
}

static void ReadAccelerometer(IMU_Sensor *accel) {
  accel->x_raw = AccelerometerReadAxis(A_OUT_X_L, A_OUT_X_H);
  accel->y_raw = AccelerometerReadAxis(A_OUT_Y_L, A_OUT_Y_H);
  accel->z_raw = AccelerometerReadAxis(A_OUT_Z_L, A_OUT_Z_H);

  accel->x = accel->x_raw * ACC_SCALE - accel->x_offset;
  accel->y = accel->y_raw * ACC_SCALE - accel->y_offset;
  accel->z = accel->z_raw * ACC_SCALE - accel->z_offset;
}

static float AccelerometerAngle(const IMU_Sensor *accel) {
  return ACC_SIGN * atan2f(accel->x, accel->z) * RAD_TO_DEG;
}

void IMU_Bind(I2C_HandleTypeDef *i2c, SPI_HandleTypeDef *spi) {
  imu_i2c = i2c;
  imu_spi = spi;
}

void IMU_InitGyroscope(void) {
  GyroChipSelectHigh();
  GyroWriteRegister(G_CTRL_REG4, G_CTRL_REG4_V);
  GyroWriteRegister(G_CTRL_REG1, G_CTRL_REG1_V);
}

void IMU_InitAccelerometer(void) {
  AccelerometerWriteRegister(A_CTRL_REG1, 0x67U);
  AccelerometerWriteRegister(A_CTRL_REG4, 0x80U);
}

void IMU_CalibrateGyroscope(uint16_t samples, uint32_t sample_delay_ms) {
  float sum_x = 0.0f;
  float sum_y = 0.0f;
  float sum_z = 0.0f;

  gyroscope.x_offset = 0.0f;
  gyroscope.y_offset = 0.0f;
  gyroscope.z_offset = 0.0f;

  if (samples == 0U) return;

  for (uint16_t i = 0U; i < samples; i++) {
    ReadGyroscope(&gyroscope);
    sum_x += gyroscope.x;
    sum_y += gyroscope.y;
    sum_z += gyroscope.z;
    HAL_Delay(sample_delay_ms);
  }

  gyroscope.x_offset = sum_x / samples;
  gyroscope.y_offset = sum_y / samples;
  gyroscope.z_offset = sum_z / samples;
}

uint8_t IMU_ReadAccelerometerAngle(float *angle_deg) {
  uint32_t errors_before;

  if (angle_deg == NULL || imu_i2c == NULL) return 0U;

  errors_before = i2c_errors;
  ReadAccelerometer(&accelerometer);
  if (i2c_errors != errors_before) return 0U;

  *angle_deg = AccelerometerAngle(&accelerometer);
  return isfinite(*angle_deg) ? 1U : 0U;
}

uint8_t IMU_ReadBalanceSample(float *accel_angle_deg, float *gyro_rate_dps) {
  uint32_t errors_before;

  if (accel_angle_deg == NULL || gyro_rate_dps == NULL ||
      imu_i2c == NULL || imu_spi == NULL) {
    return 0U;
  }

  errors_before = i2c_errors;
  ReadAccelerometer(&accelerometer);
  ReadGyroscope(&gyroscope);
  if (i2c_errors != errors_before) return 0U;

  *accel_angle_deg = AccelerometerAngle(&accelerometer);
  *gyro_rate_dps = GYRO_SIGN * gyroscope.y;
  return (isfinite(*accel_angle_deg) && isfinite(*gyro_rate_dps)) ? 1U : 0U;
}

float IMU_FilterAngle(float previous_angle, float gyro_rate_dps,
                      float accel_angle_deg) {
  float predicted = previous_angle + gyro_rate_dps * DT;
  float difference = accel_angle_deg - predicted;

  while (difference > 180.0f) difference -= 360.0f;
  while (difference < -180.0f) difference += 360.0f;

  return predicted + (1.0f - ALPHA) * difference;
}

uint32_t IMU_GetI2CErrors(void) {
  return i2c_errors;
}
