#include "pid.h"
#include "config.h"

void BalancePID_Reset(BalancePID_State *state) {
  if (state != 0) state->integral_output = 0.0f;
}

float BalancePID_AngleError(float angle_deg, float upright_angle_deg,
                            float motion_tilt_deg) {
  float error = angle_deg - (upright_angle_deg + ANGLE_TRIM_DEG +
                             motion_tilt_deg);

  while (error > 180.0f) error -= 360.0f;
  while (error < -180.0f) error += 360.0f;

  return error;
}

float BalancePID_Update(BalancePID_State *state, float error_deg,
                        float gyro_rate_dps, uint8_t allow_integral,
                        BalancePID_Terms *terms) {
  terms->p_term = KP * error_deg;
  terms->d_term = KD * gyro_rate_dps;

  if (allow_integral && error_deg < I_ZONE_DEG &&
      error_deg > -I_ZONE_DEG) {
    state->integral_output += KI * error_deg * DT;

    if (state->integral_output > I_LIMIT)
      state->integral_output = I_LIMIT;
    if (state->integral_output < -I_LIMIT)
      state->integral_output = -I_LIMIT;
  } else {
    BalancePID_Reset(state);
  }

  terms->i_term = state->integral_output;
  return MOTOR_SIGN *
      (terms->p_term + terms->d_term + terms->i_term);
}
