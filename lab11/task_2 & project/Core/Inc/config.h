#ifndef CONFIG_H
#define CONFIG_H

/* Control timing and sensor conversion */
#define DT                    0.01f
#define ALPHA                 0.98f
#define RAD_TO_DEG            57.2958f
#define CAL_SAMPLES           200U   // 2 s gyro-bias average at 10 ms/sample
#define UPRIGHT_AVERAGING     1U
#define SETPOINT_SETTLE       100U
#define SETPOINT_SAMPLES      180U
#define SETPOINT_DELAY_MS     10U
#define UART_DIVIDER          5U
#define ACC_SCALE             0.0039f
#define GYRO_SENS             0.0175f
#define ACC_SIGN              1.0f
#define GYRO_SIGN             1.0f

/* Balance controller settings */
#define ENABLE_MOTORS         1U
#define MOTOR_SIGN            -1.0f
#define KP                    28.0f
#define KD                    1.35f
#define KI                    2.0f
#define ANGLE_TRIM_DEG        0.0f
#define ENABLE_TELEMETRY      1U      // 1 = print diagnostics on USART1
#define MOTION_TILT_DEG       4.0f    // forward lean target for straight motion
#define MOTION_MAX_TILT_DEG   4.0f    // limit the commanded lean
#define MOTION_RAMP_DEG_SEC   0.5f    // ramp the lean in gradually
#define MOTION_FORWARD_SIGN   1.0f    // set -1.0f if the robot leans backward
#define MOTION_START_DELAY_MS 2000U   // require this long of stable balancing
#define MOTION_STABLE_DEG     2.0f    // upright angle window for starting
#define MOTION_DEBOUNCE_MS    50U     // ignore button contact bounce

/* QTR-8RC analog sensor input and line steering settings */
#define QTR_SENSOR_COUNT      8U
#define QTR_SAMPLE_PERIOD_MS  10U
#define QTR_STALE_MS          100U
#define QTR_LINE_LOST_MS      250U
#define QTR_BLACK_THRESHOLD   600U
#define QTR_WHITE_THRESHOLD   400U
#define QTR_NOISE_THRESHOLD   100U
#define QTR_LINE_CENTER       3500U
#define QTR_REVERSE_ORDER     0U      // set 1 if S1 is physically on the right
#define LINE_KP               0.04f
#define LINE_KI               0.0f    // start with PD steering; tune only after floor tests
#define LINE_KD               0.0005f
#define LINE_I_LIMIT          1000.0f
#define LINE_TURN_LIMIT       180.0f
#define LINE_STEERING_SIGN    1.0f    // set -1 if it steers away from the line

#define I_LIMIT               20.0f    // unweighted integral accumulator limit
#define FALL_ANGLE_DEG        45.0f

/* Motor output settings */
#define DEADBAND_COMP         1
#define PWM_MIN               70U
#define PWM_M                 80.0f
#define PWM_SMOOTH            11.5f
#define PWM_ACTIVATION        3.0f
#define MAX_PWM               1000.0f
#define RIGHT_MOTOR_REVERSED  0U
#define LEFT_MOTOR_REVERSED   0U

/* Gyroscope register settings (SPI) */
#define GYRO_BURST_READ       1U      // 0 = individual register reads; 1 = six-byte burst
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
#define ACCEL_BURST_READ      1U      // 0 = individual register reads; 1 = six-byte burst

#endif /* CONFIG_H */
