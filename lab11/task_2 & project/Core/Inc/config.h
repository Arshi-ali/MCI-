#ifndef CONFIG_H
#define CONFIG_H

/* Control timing and sensor conversion */
#define DT                    0.01f
#define ALPHA                 0.98f
#define RAD_TO_DEG            57.2958f
#define CAL_SAMPLES           50U
#define UART_DIVIDER          5U
#define ACC_SCALE             0.0039f
#define GYRO_SENS             0.0175f
#define ACC_SIGN              1.0f
#define GYRO_SIGN             1.0f

/* Balance controller settings */
#define ENABLE_MOTORS         1U
#define MOTOR_SIGN            -1.0f
#define KP                    22.0f
#define KD                    1.4f
#define KI                    0.05f
#define ANGLE_TRIM_DEG        0.0f
#define I_LIMIT               100.0f
#define I_ZONE_DEG            10.0f
#define FALL_ANGLE_DEG        45.0f

/* Motor output settings */
#define DEADBAND_COMP         1
#define PWM_MIN               70U
#define PWM_M                 90.0f
#define PWM_SMOOTH            11.5f
#define PWM_ACTIVATION        3.0f
#define MAX_PWM               650.0f
#define RIGHT_MOTOR_REVERSED  0U
#define LEFT_MOTOR_REVERSED   0U

/* Gyroscope register settings (SPI) */
#define G_CTRL_REG1           0x20U
#define G_CTRL_REG1_V         0xCFU
#define G_CTRL_REG4           0x23U
#define G_CTRL_REG4_V         0x10U
#define G_OUT_X_L             0x28U
#define G_OUT_X_H             0x29U
#define G_OUT_Y_L             0x2AU
#define G_OUT_Y_H             0x2BU
#define G_OUT_Z_L             0x2CU
#define G_OUT_Z_H             0x2DU
#define SPI_READ_BIT          0x80U

/* Accelerometer register settings (I2C) */
#define LSM_W                 0x32U
#define LSM_R                 0x33U
#define A_CTRL_REG1           0x20U
#define A_CTRL_REG4           0x23U
#define A_OUT_X_L             0x28U
#define A_OUT_X_H             0x29U
#define A_OUT_Y_L             0x2AU
#define A_OUT_Y_H             0x2BU
#define A_OUT_Z_L             0x2CU
#define A_OUT_Z_H             0x2DU

#endif /* CONFIG_H */
