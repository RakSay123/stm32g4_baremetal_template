#include "motor_feedforward.h"
#include "motor_ff_lut.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>


#define MOTOR_FF_FIRST_RELIABLE_INDEX 1U

const MOTOR_FEEDFORWARD_LUT_t motor_feedforward_default_lut = {
    .points = motor_ff_lut,
    .count = sizeof(motor_ff_lut) / sizeof(motor_ff_lut[0]),
    .first_reliable_index = MOTOR_FF_FIRST_RELIABLE_INDEX
};

MOTOR_FEEDFORWARD_Status_t motor_feedforward_get_pwm_from_lut(const MOTOR_FEEDFORWARD_LUT_t *lut, float target_rpm, float *output_pwm)
{
    if (output_pwm == NULL || !isfinite(target_rpm) || target_rpm < 0.0f) return MOTOR_FEEDFORWARD_ERR;
    if (lut == NULL || lut->points == NULL || lut->first_reliable_index >= lut->count) return MOTOR_FEEDFORWARD_ERR;

    const MOTOR_FEEDFORWARD_Point_t *points = lut->points;
    const uint32_t first = lut->first_reliable_index;
    /* Validate the entire reliable range before accepting any interpolation. */
    for (uint32_t i = first; i < lut->count; ++i)
    {
        if (!isfinite(points[i].rpm) || points[i].rpm < 0.0f) return MOTOR_FEEDFORWARD_ERR;
        if (i > first && (!(points[i].rpm > points[i - 1U].rpm) || points[i].pwm < points[i - 1U].pwm)) return MOTOR_FEEDFORWARD_ERR;
    }

    if (target_rpm == 0.0f)
    {
        *output_pwm = 0.0f;
        return MOTOR_FEEDFORWARD_OK;
    }

    if (target_rpm < points[first].rpm || target_rpm > points[lut->count - 1U].rpm) return MOTOR_FEEDFORWARD_ERR;

    if (target_rpm == points[first].rpm)
    {
        *output_pwm = (float)points[first].pwm;
        return MOTOR_FEEDFORWARD_OK;
    }

    for (uint32_t i = first + 1U; i < lut->count; ++i)
    {
        const float low_rpm  = points[i - 1U].rpm;
        const float high_rpm = points[i].rpm;
        if (target_rpm <= high_rpm)
        {
            const float fraction = (target_rpm - low_rpm) / (high_rpm - low_rpm);
            *output_pwm = (float)points[i - 1U].pwm + fraction * ((float)points[i].pwm - (float)points[i - 1U].pwm);
            return MOTOR_FEEDFORWARD_OK;
        }
    }

    return MOTOR_FEEDFORWARD_ERR;
}

MOTOR_FEEDFORWARD_Status_t motor_feedforward_get_pwm(float target_rpm, float *output_pwm)
{
    return motor_feedforward_get_pwm_from_lut(&motor_feedforward_default_lut, target_rpm, output_pwm);
}
