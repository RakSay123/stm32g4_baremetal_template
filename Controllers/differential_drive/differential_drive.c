#include "differential_drive.h"
#include <math.h>
#include <stddef.h>

#define PI_F                3.14159265f
#define DEG_TO_RAD          (PI_F / 180.0f)

/* How long a move may take to close the last bit of error before it is a fault */
#define SETTLE_TIMEOUT_S    1.0f

static float clamp_magnitude(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static bool is_positive(float value)
{
    return isfinite(value) && value > 0.0f;
}

/* Wheel travel in mm for one degree of robot rotation */
static float wheel_mm_per_degree(const DIFFERENTIAL_DRIVE_t *drive)
{
    return drive->cfg->track_width_mm * 0.5f * DEG_TO_RAD;
}

static float encoder_travel_mm(const ROTARY_ENCODER_t *encoder, int32_t start_count)
{
    const float revolutions = (float)(encoder->total_count - start_count) / (float)encoder->counts_per_revolution;
    return revolutions * 2.0f * PI_F * encoder->radius_mm;
}

static DIFFERENTIAL_DRIVE_Status_t update_odometry(DIFFERENTIAL_DRIVE_t *drive)
{
    ROTARY_ENCODER_t *left = drive->motors->left->encoder;
    ROTARY_ENCODER_t *right = drive->motors->right->encoder;

    if (rotary_encoder_update_distance(left) != ROTARY_ENCODER_OK) return DIFFERENTIAL_DRIVE_ERR;
    if (rotary_encoder_update_distance(right) != ROTARY_ENCODER_OK) return DIFFERENTIAL_DRIVE_ERR;

    const float left_mm = encoder_travel_mm(left, drive->left_start_count);
    const float right_mm = encoder_travel_mm(right, drive->right_start_count);

    const float distance_mm = (left_mm + right_mm) * 0.5f;
    const float heading_deg = (right_mm - left_mm) * 0.5f / wheel_mm_per_degree(drive);

    /* Use the heading halfway through the step, so arcs add up correctly */
    const float step_mm = distance_mm - drive->measured_distance_mm;
    const float middle_rad = (drive->pose.heading_deg + heading_deg) * 0.5f * DEG_TO_RAD;

    drive->pose.x_mm += step_mm * cosf(middle_rad);
    drive->pose.y_mm += step_mm * sinf(middle_rad);
    drive->pose.heading_deg = heading_deg;
    drive->measured_distance_mm = distance_mm;

    return DIFFERENTIAL_DRIVE_OK;
}

static void hold_axis(DIFFERENTIAL_DRIVE_Axis_t *axis, float position)
{
    *axis = (DIFFERENTIAL_DRIVE_Axis_t){ .target = position, .position = position };
}

/* Aims both axes at where the robot actually is, dropping any leftover error */
static void hold_current_position(DIFFERENTIAL_DRIVE_t *drive)
{
    hold_axis(&drive->distance, drive->measured_distance_mm);
    hold_axis(&drive->heading, drive->pose.heading_deg);
}

/* Moves the plan toward the target: speed up, cruise, slow down, stop on it */
static void plan_to_target(DIFFERENTIAL_DRIVE_Axis_t *axis, float max_velocity, float acceleration, float dt)
{
    const float remaining = axis->target - axis->position;
    const float distance = fabsf(remaining);

    float speed = fabsf(axis->velocity) + acceleration * dt;
    speed = fminf(speed, max_velocity);
    speed = fminf(speed, sqrtf(2.0f * acceleration * distance));    /* Can still stop in time */

    if (speed * dt >= distance)
    {
        hold_axis(axis, axis->target);
        return;
    }

    axis->velocity = copysignf(speed, remaining);
    axis->position += axis->velocity * dt;
}

static void plan_to_velocity(DIFFERENTIAL_DRIVE_Axis_t *axis, float acceleration, float dt)
{
    axis->velocity += clamp_magnitude(axis->requested_velocity - axis->velocity, acceleration * dt);
    axis->position += axis->velocity * dt;
    axis->target = axis->position;
}

/* The feedforward table has no entries near zero, so a wheel is either stopped
 * or turning at min_wheel_rpm or faster.
 */
static float apply_min_rpm(float rpm, float min_rpm)
{
    if (fabsf(rpm) < min_rpm * 0.5f) return 0.0f;
    if (fabsf(rpm) < min_rpm) return copysignf(min_rpm, rpm);
    return rpm;
}

static DIFFERENTIAL_DRIVE_Status_t set_wheel_speeds(DIFFERENTIAL_DRIVE_t *drive, float speed_mm_s, float turn_deg_s)
{
    const float turn_mm_s = turn_deg_s * wheel_mm_per_degree(drive);

    float left_rpm = (speed_mm_s - turn_mm_s) * 60.0f / (2.0f * PI_F * drive->motors->left->encoder->radius_mm);
    float right_rpm = (speed_mm_s + turn_mm_s) * 60.0f / (2.0f * PI_F * drive->motors->right->encoder->radius_mm);

    /* Too fast: slow both wheels by the same ratio, so the robot keeps its curve */
    const float fastest = fmaxf(fabsf(left_rpm), fabsf(right_rpm));
    if (fastest > drive->cfg->max_wheel_rpm)
    {
        left_rpm *= drive->cfg->max_wheel_rpm / fastest;
        right_rpm *= drive->cfg->max_wheel_rpm / fastest;
    }

    /* Clamp again, as rounding could leave the result just over the limit */
    left_rpm = clamp_magnitude(apply_min_rpm(left_rpm, drive->cfg->min_wheel_rpm), drive->cfg->max_wheel_rpm);
    right_rpm = clamp_magnitude(apply_min_rpm(right_rpm, drive->cfg->min_wheel_rpm), drive->cfg->max_wheel_rpm);

    if (dual_motor_controller_set_rpm(drive->motors, left_rpm, right_rpm) != DUAL_MOTOR_CONTROLLER_OK) return DIFFERENTIAL_DRIVE_ERR;

    return DIFFERENTIAL_DRIVE_OK;
}

static DIFFERENTIAL_DRIVE_Status_t enter_fault(DIFFERENTIAL_DRIVE_t *drive)
{
    drive->state = DIFFERENTIAL_DRIVE_FAULT;
    (void)dual_motor_controller_disable(drive->motors);
    return DIFFERENTIAL_DRIVE_ERR;
}

/* Runs once the plan has reached the target but the robot may not have. Outside
 * the tolerance it creeps at no less than the slowest wheel speed, so small
 * errors still get closed. Inside it brakes, and the move is finished once the
 * wheels have actually stopped there.
 */
static bool settle(DIFFERENTIAL_DRIVE_t *drive, float error, float tolerance, float min_velocity, float *velocity, float *other_velocity, float dt)
{
    drive->settle_time_s += dt;

    if (fabsf(error) > tolerance)
    {
        if (fabsf(*velocity) < min_velocity) *velocity = copysignf(min_velocity, error);
        return false;
    }

    *velocity = 0.0f;
    *other_velocity = 0.0f;

    const float stopped_rpm = drive->cfg->min_wheel_rpm * 0.5f;
    return fabsf(drive->motors->left->measured_rpm) < stopped_rpm && fabsf(drive->motors->right->measured_rpm) < stopped_rpm;
}

DIFFERENTIAL_DRIVE_Status_t differential_drive_init(DIFFERENTIAL_DRIVE_t *drive, DUAL_MOTOR_CONTROLLER_t *motors, const DIFFERENTIAL_DRIVE_Config_t *cfg)
{
    if (drive == NULL || motors == NULL || motors->left == NULL || motors->right == NULL || cfg == NULL) return DIFFERENTIAL_DRIVE_ERR;

    const ROTARY_ENCODER_t *left = motors->left->encoder;
    const ROTARY_ENCODER_t *right = motors->right->encoder;

    if (left == NULL || right == NULL) return DIFFERENTIAL_DRIVE_ERR;
    if (!is_positive(left->radius_mm) || !is_positive(right->radius_mm)) return DIFFERENTIAL_DRIVE_ERR;

    if (!is_positive(cfg->track_width_mm) || !is_positive(cfg->min_wheel_rpm) || !is_positive(cfg->max_wheel_rpm) ||
        !is_positive(cfg->max_speed_mm_s) || !is_positive(cfg->max_accel_mm_s2) ||
        !is_positive(cfg->max_turn_deg_s) || !is_positive(cfg->max_turn_accel_deg_s2) ||
        !is_positive(cfg->distance_kp) || !is_positive(cfg->heading_kp) ||
        !is_positive(cfg->distance_tolerance_mm) || !is_positive(cfg->heading_tolerance_deg) ||
        !is_positive(cfg->max_following_error_mm)) return DIFFERENTIAL_DRIVE_ERR;

    if (cfg->min_wheel_rpm >= cfg->max_wheel_rpm) return DIFFERENTIAL_DRIVE_ERR;

    *drive = (DIFFERENTIAL_DRIVE_t){
        .motors = motors,
        .cfg = cfg,
        .left_start_count = left->total_count,
        .right_start_count = right->total_count
    };

    return differential_drive_stop(drive);
}

static DIFFERENTIAL_DRIVE_Status_t start_move(DIFFERENTIAL_DRIVE_t *drive, DIFFERENTIAL_DRIVE_State_t state, float distance_mm, float angle_deg)
{
    if (drive == NULL || drive->cfg == NULL || !isfinite(distance_mm) || !isfinite(angle_deg)) return DIFFERENTIAL_DRIVE_ERR;
    if (drive->state == DIFFERENTIAL_DRIVE_FAULT) return DIFFERENTIAL_DRIVE_ERR;
    if (drive->state != DIFFERENTIAL_DRIVE_IDLE) return DIFFERENTIAL_DRIVE_BUSY;

    /* Plan from where the last move should have ended, so small errors are
     * corrected instead of adding up. A large one means the robot was picked up
     * or pushed, so start from where it is now.
     */
    const float distance_error = drive->distance.position - drive->measured_distance_mm;
    const float heading_error_mm = (drive->heading.position - drive->pose.heading_deg) * wheel_mm_per_degree(drive);

    if (fabsf(distance_error) + fabsf(heading_error_mm) > drive->cfg->max_following_error_mm * 0.5f) hold_current_position(drive);

    drive->distance.target = drive->distance.position + distance_mm;
    drive->heading.target = drive->heading.position + angle_deg;
    drive->settle_time_s = 0.0f;
    drive->state = state;

    return DIFFERENTIAL_DRIVE_OK;
}

DIFFERENTIAL_DRIVE_Status_t differential_drive_move(DIFFERENTIAL_DRIVE_t *drive, float distance_mm)
{
    return start_move(drive, DIFFERENTIAL_DRIVE_MOVING, distance_mm, 0.0f);
}

DIFFERENTIAL_DRIVE_Status_t differential_drive_turn(DIFFERENTIAL_DRIVE_t *drive, float angle_deg)
{
    return start_move(drive, DIFFERENTIAL_DRIVE_TURNING, 0.0f, angle_deg);
}

DIFFERENTIAL_DRIVE_Status_t differential_drive_set_velocity(DIFFERENTIAL_DRIVE_t *drive, float speed_mm_s, float turn_deg_s)
{
    if (drive == NULL || drive->cfg == NULL || !isfinite(speed_mm_s) || !isfinite(turn_deg_s)) return DIFFERENTIAL_DRIVE_ERR;

    if (drive->state != DIFFERENTIAL_DRIVE_VELOCITY)
    {
        const DIFFERENTIAL_DRIVE_Status_t status = start_move(drive, DIFFERENTIAL_DRIVE_VELOCITY, 0.0f, 0.0f);
        if (status != DIFFERENTIAL_DRIVE_OK) return status;
    }

    drive->distance.requested_velocity = clamp_magnitude(speed_mm_s, drive->cfg->max_speed_mm_s);
    drive->heading.requested_velocity = clamp_magnitude(turn_deg_s, drive->cfg->max_turn_deg_s);

    return DIFFERENTIAL_DRIVE_OK;
}

DIFFERENTIAL_DRIVE_Status_t differential_drive_stop(DIFFERENTIAL_DRIVE_t *drive)
{
    if (drive == NULL || drive->motors == NULL) return DIFFERENTIAL_DRIVE_ERR;

    /* Brakes both motors now, instead of at the next update */
    if (dual_motor_controller_disable(drive->motors) != DUAL_MOTOR_CONTROLLER_OK) return enter_fault(drive);
    if (update_odometry(drive) != DIFFERENTIAL_DRIVE_OK) return enter_fault(drive);
    if (dual_motor_controller_set_rpm(drive->motors, 0.0f, 0.0f) != DUAL_MOTOR_CONTROLLER_OK) return enter_fault(drive);
    if (dual_motor_controller_enable(drive->motors) != DUAL_MOTOR_CONTROLLER_OK) return enter_fault(drive);

    hold_current_position(drive);
    drive->state = DIFFERENTIAL_DRIVE_IDLE;

    return DIFFERENTIAL_DRIVE_OK;
}

DIFFERENTIAL_DRIVE_Status_t differential_drive_update(DIFFERENTIAL_DRIVE_t *drive, uint32_t current_ms, float dt_seconds)
{
    if (drive == NULL || drive->cfg == NULL || !is_positive(dt_seconds)) return DIFFERENTIAL_DRIVE_ERR;

    const DIFFERENTIAL_DRIVE_Config_t *cfg = drive->cfg;

    if (update_odometry(drive) != DIFFERENTIAL_DRIVE_OK) return enter_fault(drive);
    if (drive->state == DIFFERENTIAL_DRIVE_FAULT) return DIFFERENTIAL_DRIVE_ERR;

    float speed_mm_s = 0.0f;
    float turn_deg_s = 0.0f;

    if (drive->state != DIFFERENTIAL_DRIVE_IDLE)
    {
        if (drive->state == DIFFERENTIAL_DRIVE_VELOCITY)
        {
            plan_to_velocity(&drive->distance, cfg->max_accel_mm_s2, dt_seconds);
            plan_to_velocity(&drive->heading, cfg->max_turn_accel_deg_s2, dt_seconds);
        }
        else
        {
            plan_to_target(&drive->distance, cfg->max_speed_mm_s, cfg->max_accel_mm_s2, dt_seconds);
            plan_to_target(&drive->heading, cfg->max_turn_deg_s, cfg->max_turn_accel_deg_s2, dt_seconds);
        }

        const float distance_error = drive->distance.position - drive->measured_distance_mm;
        const float heading_error = drive->heading.position - drive->pose.heading_deg;

        if (fabsf(distance_error) + fabsf(heading_error) * wheel_mm_per_degree(drive) > cfg->max_following_error_mm) return enter_fault(drive);

        /* Planned speed, plus a correction for being ahead or behind */
        speed_mm_s = drive->distance.velocity + cfg->distance_kp * distance_error;
        turn_deg_s = drive->heading.velocity + cfg->heading_kp * heading_error;

        const float min_speed_mm_s = cfg->min_wheel_rpm * 2.0f * PI_F * drive->motors->left->encoder->radius_mm / 60.0f;
        const bool plan_finished = drive->distance.velocity == 0.0f && drive->heading.velocity == 0.0f;
        bool finished = false;

        if (plan_finished)
        {
            if (drive->state == DIFFERENTIAL_DRIVE_MOVING)
            {
                finished = settle(drive, distance_error, cfg->distance_tolerance_mm, min_speed_mm_s, &speed_mm_s, &turn_deg_s, dt_seconds);
            }
            else if (drive->state == DIFFERENTIAL_DRIVE_TURNING)
            {
                finished = settle(drive, heading_error, cfg->heading_tolerance_deg, min_speed_mm_s / wheel_mm_per_degree(drive), &turn_deg_s, &speed_mm_s, dt_seconds);
            }
            else
            {
                finished = drive->distance.requested_velocity == 0.0f && drive->heading.requested_velocity == 0.0f;
            }

            if (!finished && drive->settle_time_s > SETTLE_TIMEOUT_S) return enter_fault(drive);
        }

        if (finished)
        {
            drive->state = DIFFERENTIAL_DRIVE_IDLE;
            speed_mm_s = 0.0f;
            turn_deg_s = 0.0f;
        }
    }

    if (set_wheel_speeds(drive, speed_mm_s, turn_deg_s) != DIFFERENTIAL_DRIVE_OK) return enter_fault(drive);
    if (dual_motor_controller_update(drive->motors, current_ms, dt_seconds) != DUAL_MOTOR_CONTROLLER_OK) return enter_fault(drive);

    return DIFFERENTIAL_DRIVE_OK;
}

bool differential_drive_is_busy(const DIFFERENTIAL_DRIVE_t *drive)
{
    if (drive == NULL) return false;

    return drive->state == DIFFERENTIAL_DRIVE_MOVING || drive->state == DIFFERENTIAL_DRIVE_TURNING || drive->state == DIFFERENTIAL_DRIVE_VELOCITY;
}
