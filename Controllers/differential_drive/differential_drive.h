#pragma once

#include "dual_motor_controller/dual_motor_controller.h"
#include <stdbool.h>
#include <stdint.h>

/* Moves a two-wheeled robot by distance and angle, using the wheel encoders.
 *
 * Signs: forward is positive, turning left (counter-clockwise) is positive.
 * Both motors and both encoders must read positive when the robot drives
 * forward. Fix a mirrored side with its wiring or encoder polarity.
 */

typedef enum {
    DIFFERENTIAL_DRIVE_OK,
    DIFFERENTIAL_DRIVE_BUSY,    /* Still finishing the previous move */
    DIFFERENTIAL_DRIVE_ERR
} DIFFERENTIAL_DRIVE_Status_t;

typedef enum {
    DIFFERENTIAL_DRIVE_IDLE,
    DIFFERENTIAL_DRIVE_MOVING,
    DIFFERENTIAL_DRIVE_TURNING,
    DIFFERENTIAL_DRIVE_VELOCITY,
    DIFFERENTIAL_DRIVE_FAULT    /* Motors off until differential_drive_stop() */
} DIFFERENTIAL_DRIVE_State_t;

typedef struct {
    float track_width_mm;           /* Between the two wheel contact points */

    /* Slowest speed the wheels turn reliably, and the fastest allowed. Keep both
     * inside the motor feedforward table, which rejects anything outside it.
     */
    float min_wheel_rpm;
    float max_wheel_rpm;

    float max_speed_mm_s;
    float max_accel_mm_s2;
    float max_turn_deg_s;
    float max_turn_accel_deg_s2;

    /* Correction speed per unit of error: (mm/s) per mm and (deg/s) per degree */
    float distance_kp;
    float heading_kp;

    /* A move is finished within these */
    float distance_tolerance_mm;
    float heading_tolerance_deg;

    /* Falling further behind than this, at the wheels, is a fault (blocked or slipping) */
    float max_following_error_mm;
} DIFFERENTIAL_DRIVE_Config_t;

/* Where the robot is, relative to where it was initialized: x forward, y left */
typedef struct {
    float x_mm;
    float y_mm;
    float heading_deg;              /* Not wrapped: two left turns around read 720 */
} DIFFERENTIAL_DRIVE_Pose_t;

/* Planned motion along one axis: distance in mm or heading in degrees */
typedef struct {
    float target;
    float position;
    float velocity;
    float requested_velocity;
} DIFFERENTIAL_DRIVE_Axis_t;

typedef struct {
    DUAL_MOTOR_CONTROLLER_t *motors;
    const DIFFERENTIAL_DRIVE_Config_t *cfg;

    DIFFERENTIAL_DRIVE_State_t state;

    DIFFERENTIAL_DRIVE_Axis_t distance;
    DIFFERENTIAL_DRIVE_Axis_t heading;
    float settle_time_s;

    int32_t left_start_count;
    int32_t right_start_count;
    float measured_distance_mm;
    DIFFERENTIAL_DRIVE_Pose_t pose;
} DIFFERENTIAL_DRIVE_t;

/* The motor controllers and the dual controller must already be initialized. */
DIFFERENTIAL_DRIVE_Status_t differential_drive_init(DIFFERENTIAL_DRIVE_t *drive, DUAL_MOTOR_CONTROLLER_t *motors, const DIFFERENTIAL_DRIVE_Config_t *cfg);

/* Both start a move and return at once. Wait for differential_drive_is_busy() to go false. */
DIFFERENTIAL_DRIVE_Status_t differential_drive_move(DIFFERENTIAL_DRIVE_t *drive, float distance_mm);
DIFFERENTIAL_DRIVE_Status_t differential_drive_turn(DIFFERENTIAL_DRIVE_t *drive, float angle_deg);

/* Drives at a steady speed and turn rate until changed. (0, 0) slows to a stop. */
DIFFERENTIAL_DRIVE_Status_t differential_drive_set_velocity(DIFFERENTIAL_DRIVE_t *drive, float speed_mm_s, float turn_deg_s);

/* Brakes immediately, drops the current move and clears a fault. */
DIFFERENTIAL_DRIVE_Status_t differential_drive_stop(DIFFERENTIAL_DRIVE_t *drive);

/* Call at a steady rate, e.g. every 10 ms. This also updates the motors and
 * encoders, so do not call dual_motor_controller_update() as well.
 * Returns an error while in the fault state.
 */
DIFFERENTIAL_DRIVE_Status_t differential_drive_update(DIFFERENTIAL_DRIVE_t *drive, uint32_t current_ms, float dt_seconds);

bool differential_drive_is_busy(const DIFFERENTIAL_DRIVE_t *drive);
