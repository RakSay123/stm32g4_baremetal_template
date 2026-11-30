#pragma once

#include <stdint.h>

typedef struct {
    float rpm;
    uint16_t pwm;
} MOTOR_FEEDFORWARD_Point_t;

typedef struct {
    const MOTOR_FEEDFORWARD_Point_t *points;
    uint32_t count;
    uint32_t first_reliable_index;
} MOTOR_FEEDFORWARD_LUT_t;

typedef enum {
    MOTOR_FEEDFORWARD_OK,
    MOTOR_FEEDFORWARD_ERR
} MOTOR_FEEDFORWARD_Status_t;

/* The original provisional calibration, including its skipped first point. */
extern const MOTOR_FEEDFORWARD_LUT_t motor_feedforward_default_lut;

/* Linear interpolation within the measured reliable range; no extrapolation.
 * Zero RPM always returns zero for a valid table. Output is compare counts. */
MOTOR_FEEDFORWARD_Status_t motor_feedforward_get_pwm_from_lut(const MOTOR_FEEDFORWARD_LUT_t *lut, float target_rpm, float *output_pwm);

/* Backward-compatible lookup using motor_feedforward_default_lut. */
MOTOR_FEEDFORWARD_Status_t motor_feedforward_get_pwm(float target_rpm, float *output_pwm);
