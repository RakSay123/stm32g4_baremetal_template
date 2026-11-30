#pragma once

#include <stdint.h>

typedef enum {
    MOTOR_FEEDFORWARD_OK,
    MOTOR_FEEDFORWARD_ERR
} MOTOR_FEEDFORWARD_Status_t;

typedef struct {
    float rpm;
    uint16_t pwm;
} MotorFFPoint;

typedef struct {
    const MotorFFPoint *points;
    uint32_t count;
    uint32_t first_reliable_index;
} MOTOR_FEEDFORWARD_LUT_t;

MOTOR_FEEDFORWARD_Status_t motor_feedforward_get_pwm(
    const MOTOR_FEEDFORWARD_LUT_t *lut,
    float target_rpm,
    float *output_pwm
);
