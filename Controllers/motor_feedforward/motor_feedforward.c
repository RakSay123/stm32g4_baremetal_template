#include "motor_feedforward.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

MOTOR_FEEDFORWARD_Status_t motor_feedforward_get_pwm(
    const MOTOR_FEEDFORWARD_LUT_t *lut,
    float target_rpm,
    float *output_pwm)
{
    if (lut == NULL || lut->points == NULL || output_pwm == NULL || !isfinite(target_rpm) || target_rpm < 0.0f) return MOTOR_FEEDFORWARD_ERR;

    if (target_rpm == 0.0f)
    {
        *output_pwm = 0.0f;
        return MOTOR_FEEDFORWARD_OK;
    }

    if (lut->count < 2U || lut->first_reliable_index >= lut->count - 1U) return MOTOR_FEEDFORWARD_ERR;

    const MotorFFPoint *points = lut->points;
    const uint32_t first = lut->first_reliable_index;
    const uint32_t last = lut->count - 1U;

    for (uint32_t i = first; i <= last; ++i)
    {
        if (!isfinite(points[i].rpm) || points[i].rpm <= 0.0f) return MOTOR_FEEDFORWARD_ERR;
        if (i > first && points[i].rpm <= points[i - 1U].rpm) return MOTOR_FEEDFORWARD_ERR;
    }

    if (target_rpm < points[first].rpm || target_rpm > points[last].rpm) return MOTOR_FEEDFORWARD_ERR;

    if (target_rpm == points[first].rpm)
    {
        *output_pwm = (float)points[first].pwm;
        return MOTOR_FEEDFORWARD_OK;
    }

    for (uint32_t i = first + 1U; i <= last; ++i)
    {
        if (target_rpm <= points[i].rpm)
        {
            const float fraction = (target_rpm - points[i - 1U].rpm) / (points[i].rpm - points[i - 1U].rpm);
            *output_pwm = (float)points[i - 1U].pwm + fraction * ((float)points[i].pwm - (float)points[i - 1U].pwm);
            return MOTOR_FEEDFORWARD_OK;
        }
    }

    return MOTOR_FEEDFORWARD_ERR;
}
