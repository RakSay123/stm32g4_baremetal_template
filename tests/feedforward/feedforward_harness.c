#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motor_feedforward/motor_feedforward.h"
#include "motor_controller/motor_controller.h"
#include "motor_feedforward/motor_ff_lut.h"

typedef struct {
    MOTOR_DRIVER_Direction_t direction;
    uint32_t output;
    unsigned brakes;
} Actuator;

static MOTOR_DRIVER_Status_t set_direction(void *context, uint8_t channel, MOTOR_DRIVER_Direction_t direction)
{
    (void)channel;
    ((Actuator *)context)->direction = direction;
    return MOTOR_DRIVER_OK;
}

static MOTOR_DRIVER_Status_t set_output(void *context, uint8_t channel, uint32_t output)
{
    (void)channel;
    ((Actuator *)context)->output = output;
    return MOTOR_DRIVER_OK;
}

static MOTOR_DRIVER_Status_t brake(void *context, uint8_t channel)
{
    (void)channel;
    ((Actuator *)context)->brakes++;
    return MOTOR_DRIVER_OK;
}

static const MOTOR_DRIVER_Ops_t ops = {
    .set_direction = set_direction,
    .set_output = set_output,
    .brake = brake
};

ROTARY_ENCODER_Status_t rotary_encoder_init(ROTARY_ENCODER_t *encoder)
{
    encoder->rpm = 0.0f;
    return ROTARY_ENCODER_OK;
}

ROTARY_ENCODER_Status_t rotary_encoder_update_distance(ROTARY_ENCODER_t *encoder)
{
    (void)encoder;
    return ROTARY_ENCODER_OK;
}

ROTARY_ENCODER_Status_t rotary_encoder_update_velocity(ROTARY_ENCODER_t *encoder, uint32_t now_ms)
{
    (void)encoder;
    (void)now_ms;
    return ROTARY_ENCODER_OK;
}

float rotary_encoder_get_rpm(ROTARY_ENCODER_t *encoder) { return encoder->rpm; }

static void legacy_calibration(void)
{
    static const float expected_rpm[] = {
        8.57f, 29.14f, 41.62f, 53.90f, 66.08f, 77.90f, 90.00f,
        102.05f, 113.79f, 125.83f, 137.88f, 149.57f, 161.57f,
        173.50f, 185.24f, 197.88f, 210.07f, 222.64f, 235.29f,
        247.91f, 260.71f, 273.12f, 286.00f, 299.36f, 312.91f,
        324.90f, 338.69f, 351.76f, 362.14f, 374.43f, 387.95f,
        402.02f, 414.62f, 426.78f, 438.07f, 451.24f, 464.05f, 475.83f
    };
    assert(motor_ff_lut_count == 38U);
    assert(motor_feedforward_default_lut.count == motor_ff_lut_count);
    assert(motor_feedforward_default_lut.first_reliable_index == 1U);
    for (unsigned i = 0; i < motor_ff_lut_count; ++i)
    {
        const uint16_t expected_pwm = i == 37U ? 999U : (uint16_t)(75U + 25U * i);
        assert(motor_ff_lut[i].rpm == expected_rpm[i]);
        assert(motor_ff_lut[i].pwm == expected_pwm);
        assert(motor_feedforward_default_lut.points[i].rpm == expected_rpm[i]);
        assert(motor_feedforward_default_lut.points[i].pwm == expected_pwm);
        if (i > 0U)
        {
            float output = -1.0f;
            assert(motor_feedforward_get_pwm(expected_rpm[i], &output) == MOTOR_FEEDFORWARD_OK);
            assert(output == (float)expected_pwm);
        }
    }
}

static void interpolation(void)
{
    float output = -1.0f;
    assert(motor_feedforward_get_pwm(0.0f, &output) == MOTOR_FEEDFORWARD_OK && output == 0.0f);
    assert(motor_feedforward_get_pwm((29.14f + 41.62f) / 2.0f, &output) == MOTOR_FEEDFORWARD_OK);
    assert(fabsf(output - 112.5f) < 0.001f);
    assert(motor_feedforward_get_pwm(8.57f, &output) == MOTOR_FEEDFORWARD_ERR);
    assert(motor_feedforward_get_pwm(29.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    assert(motor_feedforward_get_pwm(476.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    assert(motor_feedforward_get_pwm(-1.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    assert(motor_feedforward_get_pwm(NAN, &output) == MOTOR_FEEDFORWARD_ERR);
    assert(motor_feedforward_get_pwm(INFINITY, &output) == MOTOR_FEEDFORWARD_ERR);
    assert(motor_feedforward_get_pwm(50.0f, NULL) == MOTOR_FEEDFORWARD_ERR);
    const MOTOR_FEEDFORWARD_Point_t points[] = {{10.0f, 40U}, {20.0f, 60U}, {30.0f, 80U}};
    const MOTOR_FEEDFORWARD_LUT_t lut = {points, 3U, 0U};
    assert(motor_feedforward_get_pwm_from_lut(&lut, 15.0f, &output) == MOTOR_FEEDFORWARD_OK && output == 50.0f);
    assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_OK && output == 40.0f);
    assert(motor_feedforward_get_pwm_from_lut(&lut, 30.0f, &output) == MOTOR_FEEDFORWARD_OK && output == 80.0f);
    assert(motor_feedforward_get_pwm_from_lut(&lut, 9.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    assert(motor_feedforward_get_pwm_from_lut(&lut, 31.0f, &output) == MOTOR_FEEDFORWARD_ERR);
}

static void malformed_tables(void)
{
    MOTOR_FEEDFORWARD_Point_t points[] = {{10.0f, 40U}, {20.0f, 60U}, {30.0f, 80U}};
    MOTOR_FEEDFORWARD_LUT_t lut = {points, 3U, 0U};
    float output = 123.0f;
    assert(motor_feedforward_get_pwm_from_lut(NULL, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    lut.points = NULL;
    assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    lut.points = points;
    lut.count = 0U;
    assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    lut.count = 3U;
    lut.first_reliable_index = 3U;
    assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    lut.first_reliable_index = 0U;
    for (unsigned i = 0; i < 3; ++i)
    {
        const float old_rpm = points[i].rpm;
        points[i].rpm = NAN;
        assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
        points[i].rpm = INFINITY;
        assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
        points[i].rpm = -1.0f;
        assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
        points[i].rpm = old_rpm;
    }
    points[2].rpm = 20.0f;
    assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    points[2].rpm = 15.0f;
    assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    points[2].rpm = 30.0f;
    points[2].pwm = 59U;
    assert(motor_feedforward_get_pwm_from_lut(&lut, 10.0f, &output) == MOTOR_FEEDFORWARD_ERR);
    assert(output == 123.0f); /* Failed validation must not overwrite the output. */
}

static void independent_controllers(void)
{
    const MOTOR_FEEDFORWARD_Point_t left_points[] = {{10.0f, 40U}, {20.0f, 60U}};
    const MOTOR_FEEDFORWARD_Point_t right_points[] = {{10.0f, 80U}, {20.0f, 100U}};
    const MOTOR_FEEDFORWARD_LUT_t left_lut = {left_points, 2U, 0U};
    const MOTOR_FEEDFORWARD_LUT_t right_lut = {right_points, 2U, 0U};
    Actuator actuators[2] = {{0}, {0}};
    MOTOR_DRIVER_t drivers[2] = {{&actuators[0], &ops}, {&actuators[1], &ops}};
    DC_MOTOR_t motors[2] = {{.motor_driver = &drivers[0]}, {.motor_driver = &drivers[1]}};
    ROTARY_ENCODER_t encoders[2] = {{0}, {0}};
    MOTOR_CONTROLLER_t controllers[2] = {
        {.motor = &motors[0], .encoder = &encoders[0], .feedforward_lut = &left_lut},
        {.motor = &motors[1], .encoder = &encoders[1], .feedforward_lut = &right_lut, .encoder_inverted = true}
    };
    for (unsigned i = 0; i < 2; ++i)
    {
        assert(motor_controller_init(&controllers[i], 0, 0, 0, 0, 999) == MOTOR_CONTROLLER_OK);
        assert(motor_controller_set_feedforward(&controllers[i], true) == MOTOR_CONTROLLER_OK);
        assert(motor_controller_set_rpm(&controllers[i], 15.0f) == MOTOR_CONTROLLER_OK);
        encoders[i].rpm = i == 0U ? 15.0f : -15.0f;
        assert(motor_controller_update(&controllers[i], 100, 0.1f) == MOTOR_CONTROLLER_OK);
        assert(controllers[i].measured_rpm == 15.0f);
        assert(actuators[i].direction == MOTOR_DRIVER_FORWARD);
    }
    assert(controllers[0].feedforward_lut == &left_lut);
    assert(controllers[1].feedforward_lut == &right_lut);
    assert(controllers[1].encoder_inverted);
    assert(actuators[0].output == 50U && actuators[1].output == 90U);
    assert(motor_controller_set_rpm(&controllers[0], 25.0f) == MOTOR_CONTROLLER_ERR);
    assert(controllers[0].target_rpm == 15.0f);
    assert(motor_controller_set_rpm(&controllers[1], -15.0f) == MOTOR_CONTROLLER_OK);
    encoders[1].rpm = 15.0f;
    assert(motor_controller_update(&controllers[1], 200, 0.1f) == MOTOR_CONTROLLER_OK);
    assert(controllers[1].measured_rpm == -15.0f);
    assert(actuators[1].direction == MOTOR_DRIVER_REVERSE && actuators[1].output == 90U);
    /* NULL reference uses the original calibration through every public path. */
    controllers[0].feedforward_lut = NULL;
    assert(motor_controller_set_rpm(&controllers[0], 90.0f) == MOTOR_CONTROLLER_OK);
    assert(motor_controller_update(&controllers[0], 200, 0.1f) == MOTOR_CONTROLLER_OK);
    assert(actuators[0].output == 225U);
}

static void polarity(void)
{
    Actuator actuator = {0};
    MOTOR_DRIVER_t driver = {&actuator, &ops};
    DC_MOTOR_t motor = {.motor_driver = &driver};
    assert(dc_motor_set_direction(&motor, MOTOR_DRIVER_FORWARD) == DC_MOTOR_OK);
    assert(actuator.direction == MOTOR_DRIVER_FORWARD);
    assert(dc_motor_set_direction(&motor, MOTOR_DRIVER_REVERSE) == DC_MOTOR_OK);
    assert(actuator.direction == MOTOR_DRIVER_REVERSE);
    motor.direction_inverted = true;
    assert(dc_motor_set_direction(&motor, MOTOR_DRIVER_FORWARD) == DC_MOTOR_OK);
    assert(actuator.direction == MOTOR_DRIVER_REVERSE);
    assert(dc_motor_set_speed_and_direction(&motor, MOTOR_DRIVER_REVERSE, 123U) == DC_MOTOR_OK);
    assert(actuator.direction == MOTOR_DRIVER_FORWARD && actuator.output == 123U);
    assert(dc_motor_set_direction(&motor, (MOTOR_DRIVER_Direction_t)99) == DC_MOTOR_ERR);
    assert(dc_motor_set_direction(NULL, MOTOR_DRIVER_FORWARD) == DC_MOTOR_ERR);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (strcmp(argv[1], "legacy") == 0) legacy_calibration();
    else if (strcmp(argv[1], "interpolation") == 0) interpolation();
    else if (strcmp(argv[1], "malformed") == 0) malformed_tables();
    else if (strcmp(argv[1], "controllers") == 0) independent_controllers();
    else if (strcmp(argv[1], "polarity") == 0) polarity();
    else return 2;
    puts("PASS");
    return 0;
}
