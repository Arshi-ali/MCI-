#include "motion.h"

#include "main.h"
#include "config.h"

#include <math.h>

typedef struct {
  GPIO_PinState raw_state;
  GPIO_PinState stable_state;
  uint32_t last_change_tick;
  uint8_t initialized;
  uint8_t armed;
} ButtonDebounce;

typedef struct {
  Motion_State state;
  uint32_t stable_start_tick;
  uint8_t stability_timing;
  float tilt_deg;
  ButtonDebounce button;
} MotionControl;

static MotionControl motion;

static uint8_t Button_PressedEvent(void) {
  uint32_t now = HAL_GetTick();
  GPIO_PinState raw = HAL_GPIO_ReadPin(USER_BUTTON_GPIO_Port,
                                      USER_BUTTON_Pin);

  if (motion.button.initialized == 0U) {
    motion.button.raw_state = raw;
    motion.button.stable_state = raw;
    motion.button.last_change_tick = now;
    motion.button.initialized = 1U;
    motion.button.armed = (raw == GPIO_PIN_RESET) ? 1U : 0U;
    return 0U;
  }

  if (raw != motion.button.raw_state) {
    motion.button.raw_state = raw;
    motion.button.last_change_tick = now;
  }

  if (raw != motion.button.stable_state &&
      (uint32_t)(now - motion.button.last_change_tick) >=
          MOTION_DEBOUNCE_MS) {
    motion.button.stable_state = raw;

    if (raw == GPIO_PIN_RESET) {
      motion.button.armed = 1U;
    } else if (motion.button.armed != 0U) {
      motion.button.armed = 0U;
      return 1U;
    }
  }

  return 0U;
}

void Motion_Init(void) {
  motion.state = MOTION_STATE_BALANCING;
  motion.stable_start_tick = 0U;
  motion.stability_timing = 0U;
  motion.tilt_deg = 0.0f;
  motion.button.raw_state = GPIO_PIN_RESET;
  motion.button.stable_state = GPIO_PIN_RESET;
  motion.button.last_change_tick = 0U;
  motion.button.initialized = 0U;
  motion.button.armed = 0U;
}

void Motion_Reset(void) {
  motion.state = MOTION_STATE_BALANCING;
  motion.stable_start_tick = 0U;
  motion.stability_timing = 0U;
  motion.tilt_deg = 0.0f;
}

static float Motion_TargetTilt(void) {
  float target = MOTION_FORWARD_SIGN * MOTION_TILT_DEG;

  if (target > MOTION_MAX_TILT_DEG) target = MOTION_MAX_TILT_DEG;
  if (target < -MOTION_MAX_TILT_DEG) target = -MOTION_MAX_TILT_DEG;
  return target;
}

static uint8_t Motion_RampToward(float target) {
  float step = MOTION_RAMP_DEG_SEC * DT;
  float difference = target - motion.tilt_deg;

  if (difference > step) {
    motion.tilt_deg += step;
    return 0U;
  }
  if (difference < -step) {
    motion.tilt_deg -= step;
    return 0U;
  }

  motion.tilt_deg = target;
  return 1U;
}

void Motion_Update(float upright_error_deg, uint8_t line_found,
                   uint8_t line_recent) {
  uint32_t now = HAL_GetTick();
  uint8_t pressed = Button_PressedEvent();

  switch (motion.state) {
    case MOTION_STATE_BALANCING:
      motion.tilt_deg = 0.0f;
      if (pressed != 0U) {
        motion.state = MOTION_STATE_WAITING;
        motion.stability_timing = 0U;
      }
      break;

    case MOTION_STATE_WAITING:
      /* Keep balancing at the upright reference while waiting for stability. */
      motion.tilt_deg = 0.0f;
      if (line_found != 0U &&
          fabsf(upright_error_deg) <= MOTION_STABLE_DEG) {
        if (motion.stability_timing == 0U) {
          motion.stability_timing = 1U;
          motion.stable_start_tick = now;
        } else if ((uint32_t)(now - motion.stable_start_tick) >=
                   MOTION_START_DELAY_MS) {
          motion.state = MOTION_STATE_RAMPING;
          motion.stability_timing = 0U;
        }
      } else {
        motion.stability_timing = 0U;
      }
      break;

    case MOTION_STATE_RAMPING:
      if (line_found != 0U) {
        if (Motion_RampToward(Motion_TargetTilt()) != 0U)
          motion.state = MOTION_STATE_FOLLOWING;
      } else {
        motion.tilt_deg = 0.0f;
      }
      break;

    case MOTION_STATE_FOLLOWING:
      /* Keep following the last seen direction briefly, then return upright. */
      motion.tilt_deg = (line_recent != 0U) ? Motion_TargetTilt() : 0.0f;
      break;

    default:
      Motion_Reset();
      break;
  }
}

float Motion_GetTiltDeg(void) {
  return motion.tilt_deg;
}

Motion_State Motion_GetState(void) {
  return motion.state;
}
