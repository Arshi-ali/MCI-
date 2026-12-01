#include "imu.h"
#include "config.h"

#include <math.h>
#include <stddef.h>

#define G_WHO_AM_I_REG      0x0FU
#define G_WHO_AM_I_L3GD20   0xD4U
#define G_WHO_AM_I_I3G4250D 0xD3U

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
static volatile uint8_t gyro_faulted;

#if (GYRO_BURST_READ != 0U) && (GYRO_BURST_READ != 1U)
#error "GYRO_BURST_READ must be 0 or 1"
#endif
#if (ACCEL_BURST_READ != 0U) && (ACCEL_BURST_READ != 1U)
#error "ACCEL_BURST_READ must be 0 or 1"
#endif

static void WaitForSamplePeriod(uint32_t sample_start, uint32_t period_ms) {
  uint32_t elapsed = HAL_GetTick() - sample_start;

  if (elapsed < period_ms) HAL_Delay(period_ms - elapsed);
}

static void GyroSetFault(void) {
  gyro_faulted = 1U;
}

static void GyroChipSelectLow(void) {
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);
}

static void GyroChipSelectHigh(void) {
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);
}

static uint8_t GyroWriteRegister(uint8_t reg, uint8_t value) {
  uint8_t tx[2] = {(uint8_t)(reg & 0x3FU), value};
  uint8_t rx[2];
  HAL_StatusTypeDef status;

  if (gyro_faulted != 0U) return 0U;
  if (imu_spi == NULL) {
    GyroSetFault();
    return 0U;
  }

  GyroChipSelectLow();
  status = HAL_SPI_TransmitReceive(imu_spi, tx, rx, 2U, 10U);
  GyroChipSelectHigh();

  if (status != HAL_OK) {
    GyroSetFault();
    return 0U;
  }
  return 1U;
}

static uint8_t GyroReadRegister(uint8_t reg, uint8_t *value) {
  uint8_t command = (uint8_t)(SPI_READ_BIT | reg);
  uint8_t received = 0U;
  HAL_StatusTypeDef status;

  if (gyro_faulted != 0U) return 0U;
  if (imu_spi == NULL || value == NULL) {
    GyroSetFault();
    return 0U;
  }

  GyroChipSelectLow();
  status = HAL_SPI_Transmit(imu_spi, &command, 1U, 5U);
  if (status == HAL_OK) {
    status = HAL_SPI_Receive(imu_spi, &received, 1U, 5U);
  }
  GyroChipSelectHigh();

  if (status != HAL_OK) {
    GyroSetFault();
    return 0U;
  }

  *value = received;
  return 1U;
}

static uint8_t GyroCheckID(void) {
  uint8_t id;

  if (!GyroReadRegister(G_WHO_AM_I_REG, &id)) return 0U;
  if (id != G_WHO_AM_I_L3GD20 && id != G_WHO_AM_I_I3G4250D) {
    GyroSetFault();
    return 0U;
  }
  return 1U;
}

#if GYRO_BURST_READ == 0U
static uint8_t GyroReadAxis(uint8_t low_reg, uint8_t high_reg,
                            int16_t *raw_value) {
  uint8_t low;
  uint8_t high;

  if (raw_value == NULL ||
      !GyroReadRegister(low_reg, &low) ||
      !GyroReadRegister(high_reg, &high)) {
    return 0U;
  }

  *raw_value = (int16_t)(((uint16_t)high << 8) | low);
  return 1U;
}
#endif

static uint8_t ReadGyroscope(IMU_Sensor *gyro) {
  int16_t x_raw;
  int16_t y_raw;
  int16_t z_raw;

  if (gyro == NULL || imu_spi == NULL || gyro_faulted != 0U) return 0U;

#if GYRO_BURST_READ == 1U
  uint8_t tx[7] = {
      (uint8_t)(G_OUT_X_L | SPI_READ_BIT | 0x40U),
      0U, 0U, 0U, 0U, 0U, 0U};
  uint8_t rx[7] = {0U};
  HAL_StatusTypeDef status;

  GyroChipSelectLow();
  status = HAL_SPI_TransmitReceive(imu_spi, tx, rx, 7U, 5U);
  GyroChipSelectHigh();

  if (status != HAL_OK) {
    GyroSetFault();
    return 0U;
  }

  x_raw = (int16_t)(((uint16_t)rx[2] << 8) | rx[1]);
  y_raw = (int16_t)(((uint16_t)rx[4] << 8) | rx[3]);
  z_raw = (int16_t)(((uint16_t)rx[6] << 8) | rx[5]);
#else
  if (!GyroReadAxis(G_OUT_X_L, G_OUT_X_H, &x_raw) ||
      !GyroReadAxis(G_OUT_Y_L, G_OUT_Y_H, &y_raw) ||
      !GyroReadAxis(G_OUT_Z_L, G_OUT_Z_H, &z_raw)) {
    return 0U;
  }
#endif

  gyro->x_raw = x_raw;
  gyro->y_raw = y_raw;
  gyro->z_raw = z_raw;

  gyro->x = gyro->x_raw * GYRO_SENS - gyro->x_offset;
  gyro->y = gyro->y_raw * GYRO_SENS - gyro->y_offset;
  gyro->z = gyro->z_raw * GYRO_SENS - gyro->z_offset;
  return 1U;
}

#if ACCEL_BURST_READ == 0U
static uint8_t AccelerometerReadRegister(uint8_t reg, uint8_t *value) {
  if (imu_i2c == NULL || value == NULL ||
      __HAL_I2C_GET_FLAG(imu_i2c, I2C_FLAG_BUSY) == SET ||
      HAL_I2C_Mem_Read(imu_i2c, LSM_R, reg, I2C_MEMADD_SIZE_8BIT,
                       value, 1U, 5U) != HAL_OK) {
    i2c_errors++;
    return 0U;
  }

  return 1U;
}
#endif

static void AccelerometerWriteRegister(uint8_t reg, uint8_t value) {
  if (imu_i2c == NULL) return;

  (void)HAL_I2C_Mem_Write(imu_i2c, LSM_W, reg,
                          I2C_MEMADD_SIZE_8BIT, &value, 1U, 10U);
}

#if ACCEL_BURST_READ == 0U
static uint8_t AccelerometerReadAxis(uint8_t low_reg, uint8_t high_reg,
                                     int16_t *raw_value) {
  uint8_t low;
  uint8_t high;

  if (raw_value == NULL ||
      !AccelerometerReadRegister(low_reg, &low) ||
      !AccelerometerReadRegister(high_reg, &high)) {
    return 0U;
  }

  *raw_value = (int16_t)(((uint16_t)high << 8) | low) >> 6;
  return 1U;
}
#endif

static uint8_t ReadAccelerometer(IMU_Sensor *accel) {
  int16_t x_raw;
  int16_t y_raw;
  int16_t z_raw;

  if (accel == NULL) return 0U;

#if ACCEL_BURST_READ == 1U
  uint8_t data[6];

  if (imu_i2c == NULL ||
      __HAL_I2C_GET_FLAG(imu_i2c, I2C_FLAG_BUSY) == SET ||
      HAL_I2C_Mem_Read(imu_i2c, LSM_R,
                       (uint8_t)(A_OUT_X_L | 0x80U),
                       I2C_MEMADD_SIZE_8BIT, data, 6U, 5U) != HAL_OK) {
    i2c_errors++;
    return 0U;
  }

  x_raw = (int16_t)(((uint16_t)data[1] << 8) | data[0]) >> 6;
  y_raw = (int16_t)(((uint16_t)data[3] << 8) | data[2]) >> 6;
  z_raw = (int16_t)(((uint16_t)data[5] << 8) | data[4]) >> 6;
#else
  if (!AccelerometerReadAxis(A_OUT_X_L, A_OUT_X_H, &x_raw) ||
      !AccelerometerReadAxis(A_OUT_Y_L, A_OUT_Y_H, &y_raw) ||
      !AccelerometerReadAxis(A_OUT_Z_L, A_OUT_Z_H, &z_raw)) {
    return 0U;
  }
#endif

  accel->x_raw = x_raw;
  accel->y_raw = y_raw;
  accel->z_raw = z_raw;

  accel->x = accel->x_raw * ACC_SCALE - accel->x_offset;
  accel->y = accel->y_raw * ACC_SCALE - accel->y_offset;
  accel->z = accel->z_raw * ACC_SCALE - accel->z_offset;
  return 1U;
}

static float AccelerometerAngle(const IMU_Sensor *accel) {
  return ACC_SIGN * atan2f(accel->x, accel->z) * RAD_TO_DEG;
}

void IMU_Bind(I2C_HandleTypeDef *i2c, SPI_HandleTypeDef *spi) {
  imu_i2c = i2c;
  imu_spi = spi;
  i2c_errors = 0U;
  gyro_faulted = 0U;
}

uint8_t IMU_InitGyroscope(void) {
  GyroChipSelectHigh();
  if (!GyroCheckID()) return 0U;
  if (!GyroWriteRegister(G_CTRL_REG4, G_CTRL_REG4_V)) return 0U;
  if (!GyroWriteRegister(G_CTRL_REG1, G_CTRL_REG1_V)) return 0U;
  return 1U;
}

void IMU_InitAccelerometer(void) {
  AccelerometerWriteRegister(A_CTRL_REG1, 0x67U);
  AccelerometerWriteRegister(A_CTRL_REG4, 0x80U);
}

uint8_t IMU_CalibrateGyroscope(uint16_t samples, uint32_t sample_delay_ms) {
  float sum_x = 0.0f;
  float sum_y = 0.0f;
  float sum_z = 0.0f;

  gyroscope.x_offset = 0.0f;
  gyroscope.y_offset = 0.0f;
  gyroscope.z_offset = 0.0f;

  if (samples == 0U) return 0U;

  for (uint16_t i = 0U; i < samples; i++) {
    uint32_t sample_start = HAL_GetTick();

    if (!ReadGyroscope(&gyroscope)) return 0U;
    sum_x += gyroscope.x;
    sum_y += gyroscope.y;
    sum_z += gyroscope.z;
    WaitForSamplePeriod(sample_start, sample_delay_ms);
  }

  gyroscope.x_offset = sum_x / samples;
  gyroscope.y_offset = sum_y / samples;
  gyroscope.z_offset = sum_z / samples;
  return 1U;
}

uint8_t IMU_ReadAccelerometerAngle(float *angle_deg) {
  if (angle_deg == NULL || imu_i2c == NULL) return 0U;

  if (!ReadAccelerometer(&accelerometer)) return 0U;

  *angle_deg = AccelerometerAngle(&accelerometer);
  return isfinite(*angle_deg) ? 1U : 0U;
}

uint8_t IMU_ReadBalanceSample(float *accel_angle_deg, float *gyro_rate_dps) {
  if (accel_angle_deg == NULL || gyro_rate_dps == NULL ||
      imu_i2c == NULL || imu_spi == NULL || gyro_faulted != 0U) {
    return 0U;
  }

  if (!ReadAccelerometer(&accelerometer) ||
      !ReadGyroscope(&gyroscope)) {
    return 0U;
  }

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
