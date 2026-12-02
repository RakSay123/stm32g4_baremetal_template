/* PROVISIONAL characterization data. Verify before enabling feedforward. */
#pragma once
#include <stdint.h>

#ifndef MOTOR_FF_CAL_POINT_DEFINED
#define MOTOR_FF_CAL_POINT_DEFINED
typedef struct { float rpm; uint16_t pwm; } MotorFFCalPoint;
#endif

static const MotorFFCalPoint motor_ff_left_reverse_lut[] = {
    { 24.81f, 100U },
    { 36.93f, 125U },
    { 48.91f, 150U },
    { 61.00f, 175U },
    { 72.79f, 200U },
    { 84.83f, 225U },
    { 96.36f, 250U },
    { 108.07f, 275U },
    { 119.98f, 300U },
    { 131.83f, 325U },
    { 143.74f, 350U },
    { 155.33f, 375U },
    { 167.19f, 400U },
    { 179.21f, 425U },
    { 190.81f, 450U },
    { 202.52f, 475U },
    { 214.36f, 500U },
    { 226.31f, 525U },
    { 238.22f, 550U },
    { 249.98f, 575U },
    { 262.02f, 600U },
    { 273.64f, 625U },
    { 286.14f, 650U },
    { 298.29f, 675U },
    { 310.71f, 700U },
    { 322.43f, 725U },
    { 335.90f, 750U },
    { 347.05f, 775U },
    { 359.42f, 800U },
    { 371.95f, 825U },
    { 383.95f, 850U },
    { 394.74f, 875U },
    { 408.31f, 900U },
    { 415.93f, 925U },
    { 432.14f, 950U },
    { 442.48f, 975U },
    { 452.64f, 999U },
};
static const uint32_t motor_ff_left_reverse_lut_count = sizeof(motor_ff_left_reverse_lut) / sizeof(motor_ff_left_reverse_lut[0]);
