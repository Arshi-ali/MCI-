#ifndef IMU_H
#define IMU_H

#include "stm32f3xx_hal.h"
#include <stdint.h>

void IMU_Bind(I2C_HandleTypeDef *i2c, SPI_HandleTypeDef *spi);
uint8_t IMU_InitGyroscope(void);
void IMU_InitAccelerometer(void);
uint8_t IMU_CalibrateGyroscope(uint16_t samples, uint32_t sample_delay_ms);
uint8_t IMU_ReadAccelerometerAngle(float *angle_deg);
uint8_t IMU_ReadBalanceSample(float *accel_angle_deg, float *gyro_rate_dps);
float IMU_FilterAngle(float previous_angle, float gyro_rate_dps,
                      float accel_angle_deg);
uint32_t IMU_GetI2CErrors(void);

#endif /* IMU_H */
