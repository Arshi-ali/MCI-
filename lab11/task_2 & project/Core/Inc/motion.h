#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>

typedef enum {
  MOTION_STATE_BALANCING = 0,
  MOTION_STATE_WAITING,
  MOTION_STATE_RAMPING,
  MOTION_STATE_FOLLOWING
} Motion_State;

void Motion_Init(void);
void Motion_Reset(void);
void Motion_Update(float upright_error_deg, uint8_t line_found,
                   uint8_t line_recent);
float Motion_GetTiltDeg(void);
Motion_State Motion_GetState(void);

#endif /* MOTION_H */
