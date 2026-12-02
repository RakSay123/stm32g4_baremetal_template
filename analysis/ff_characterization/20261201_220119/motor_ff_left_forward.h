/* PROVISIONAL characterization data. Verify before enabling feedforward. */
#pragma once
#include <stdint.h>

#ifndef MOTOR_FF_CAL_POINT_DEFINED
#define MOTOR_FF_CAL_POINT_DEFINED
typedef struct { float rpm; uint16_t pwm; } MotorFFCalPoint;
#endif

static const MotorFFCalPoint motor_ff_left_forward_lut[] = {
    { 12.79f, 100U },
    { 18.79f, 125U },
    { 24.69f, 150U },
    { 30.47f, 175U },
    { 36.19f, 200U },
    { 41.83f, 225U },
    { 90.17f, 250U },
    { 98.50f, 275U },
    { 111.62f, 300U },
    { 122.95f, 325U },
    { 134.00f, 350U },
    { 145.31f, 375U },
    { 156.45f, 400U },
    { 167.57f, 425U },
    { 178.93f, 450U },
    { 190.36f, 475U },
    { 202.05f, 500U },
    { 213.76f, 525U },
    { 225.57f, 550U },
    { 237.50f, 575U },
    { 249.55f, 600U },
    { 261.67f, 625U },
    { 273.38f, 650U },
    { 285.33f, 675U },
    { 298.02f, 700U },
    { 310.29f, 725U },
    { 329.38f, 750U },
    { 341.00f, 775U },
    { 353.31f, 800U },
    { 364.91f, 825U },
    { 374.76f, 850U },
    { 388.22f, 875U },
    { 398.55f, 900U },
    { 413.36f, 925U },
    { 427.19f, 950U },
    { 439.36f, 975U },
    { 451.17f, 999U },
};
static const uint32_t motor_ff_left_forward_lut_count = sizeof(motor_ff_left_forward_lut) / sizeof(motor_ff_left_forward_lut[0]);
