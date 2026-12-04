# Self-balancing robot

STM32F3 Discovery firmware for the two-wheel self-balancing robot. It uses the onboard IMU for balance control and the eight QTR sensors for line detection and steering.

## Live plots

The firmware sends one numeric CSV row every 50 ms over USART1 at 115200 baud. The row order must stay the same as the plot script:

```text
accel_angle_deg,gyro_rate_dps,filtered_angle_deg,error_deg,p_term,d_term,i_term,command,controller_enabled,right_pwm,i2c_errors,left_pwm,mcu_tick_ms,qtr_black_mask,qtr_valid,qtr_line_found
```

The stream contains data rows only (no header), which is what `plot_all_qtr.py` reads. USART1 uses PA9 for TX and PA10 for RX. For a USB-UART adapter, connect adapter RX to PA9, adapter TX to PA10, and connect the grounds. The script's default port is COM11; change it to the COM port shown by Windows.

Install the Python packages if needed:

```powershell
py -m pip install pyserial matplotlib numpy
```

From the project folder, close VS Code's Serial Monitor or any other program using the same COM port, then run the plotter from PowerShell:

```powershell
py "$env:USERPROFILE\Downloads\plot_all_qtr.py" --port COM11 --baud 115200 --duration 30 --output results
```

Set `--duration 0` to keep plotting until you close the window. Press **D** while the plot window is focused to mark a push during a disturbance-recovery run. When the window closes, the script saves a CSV capture and a PNG containing six plots in the `results` folder. It also saves disturbance marker times when any were recorded.

## What the plots show

1. Accelerometer angle and complementary-filter angle.
2. Gyroscope angular velocity.
3. Inferred balance setpoint and filtered angle.
4. Signed left/right PWM and the controller command before PWM mapping.
5. Angle recovery; press **D** when applying a push to mark it.
6. QTR black/white state for S1–S8. White means no black line detected, black means detected, and gray means the QTR sample was invalid or stale.

The status line shows the controller enable state, I2C error count, skipped telemetry lines, and QTR validity/line detection. The plotter discards malformed or partial serial lines, including the first line received after opening the port.
