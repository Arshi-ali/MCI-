#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct {
  float integral_output;
} BalancePID_State;

typedef struct {
  float p_term;
  float d_term;
  float i_term;
} BalancePID_Terms;

void BalancePID_Reset(BalancePID_State *state);
float BalancePID_AngleError(float angle_deg, float upright_angle_deg,
                            float motion_tilt_deg);
float BalancePID_Update(BalancePID_State *state, float error_deg,
                        float gyro_rate_dps, uint8_t allow_integral,
                        BalancePID_Terms *terms);

#endif /* PID_H */
