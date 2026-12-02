/* PROVISIONAL characterization data. Verify before enabling feedforward. */
#pragma once
#include <stdint.h>

#ifndef MOTOR_FF_CAL_POINT_DEFINED
#define MOTOR_FF_CAL_POINT_DEFINED
typedef struct { float rpm; uint16_t pwm; } MotorFFCalPoint;
#endif

static const MotorFFCalPoint motor_ff_right_forward_lut[] = {
    { 18.19f, 125U },
    { 23.52f, 150U },
    { 51.74f, 175U },
    { 61.64f, 200U },
    { 72.55f, 225U },
    { 83.76f, 250U },
    { 93.90f, 275U },
    { 104.88f, 300U },
    { 115.83f, 325U },
    { 127.95f, 350U },
    { 139.29f, 375U },
    { 150.07f, 400U },
    { 161.57f, 425U },
    { 174.31f, 450U },
    { 183.88f, 475U },
    { 196.31f, 500U },
    { 208.22f, 525U },
    { 219.95f, 550U },
    { 231.79f, 575U },
    { 242.86f, 600U },
    { 257.17f, 625U },
    { 268.00f, 650U },
    { 276.50f, 675U },
    { 291.07f, 700U },
    { 300.10f, 725U },
    { 312.71f, 750U },
    { 324.45f, 775U },
    { 332.98f, 800U },
    { 351.62f, 825U },
    { 360.02f, 850U },
    { 367.74f, 875U },
    { 379.93f, 900U },
    { 398.26f, 925U },
    { 405.48f, 950U },
    { 422.29f, 975U },
    { 437.83f, 999U },
};
static const uint32_t motor_ff_right_forward_lut_count = sizeof(motor_ff_right_forward_lut) / sizeof(motor_ff_right_forward_lut[0]);
