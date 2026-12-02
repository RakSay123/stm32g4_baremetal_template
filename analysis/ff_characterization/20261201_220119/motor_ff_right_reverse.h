/* PROVISIONAL characterization data. Verify before enabling feedforward. */
#pragma once
#include <stdint.h>

#ifndef MOTOR_FF_CAL_POINT_DEFINED
#define MOTOR_FF_CAL_POINT_DEFINED
typedef struct { float rpm; uint16_t pwm; } MotorFFCalPoint;
#endif

static const MotorFFCalPoint motor_ff_right_reverse_lut[] = {
    { 24.52f, 100U },
    { 35.66f, 125U },
    { 46.72f, 150U },
    { 57.71f, 175U },
    { 69.03f, 200U },
    { 80.52f, 225U },
    { 91.84f, 250U },
    { 103.21f, 275U },
    { 114.65f, 300U },
    { 126.29f, 325U },
    { 137.69f, 350U },
    { 149.02f, 375U },
    { 160.81f, 400U },
    { 172.12f, 425U },
    { 183.52f, 450U },
    { 195.10f, 475U },
    { 207.24f, 500U },
    { 219.15f, 525U },
    { 231.05f, 550U },
    { 243.57f, 575U },
    { 254.62f, 600U },
    { 266.74f, 625U },
    { 278.83f, 650U },
    { 290.07f, 675U },
    { 297.36f, 700U },
    { 310.55f, 725U },
    { 325.24f, 750U },
    { 335.19f, 775U },
    { 347.81f, 800U },
    { 357.83f, 825U },
    { 370.41f, 850U },
    { 381.00f, 875U },
    { 393.17f, 900U },
    { 404.71f, 925U },
    { 416.48f, 950U },
    { 427.95f, 975U },
    { 442.57f, 999U },
};
static const uint32_t motor_ff_right_reverse_lut_count = sizeof(motor_ff_right_reverse_lut) / sizeof(motor_ff_right_reverse_lut[0]);
