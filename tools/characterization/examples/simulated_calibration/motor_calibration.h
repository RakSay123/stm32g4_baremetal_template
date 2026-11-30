/* Generated from SIMULATED measurements; NOT hardware calibration. */
#pragma once
#include "motor_feedforward/motor_feedforward.h"

/* No extrapolation; zero is handled by the runtime lookup API.
 * Knots use continuous descending data: breakaway may require more PWM.
 * Install only after reviewing direction, load, voltage, and quality. */
static const MOTOR_FEEDFORWARD_Point_t left_forward_points[] = {
    { 14.333267f, 75U },
    { 26.547700f, 100U },
    { 38.476067f, 125U },
    { 50.452333f, 150U },
    { 62.285800f, 175U },
    { 74.619000f, 200U },
    { 86.476367f, 225U },
    { 98.380767f, 250U },
    { 110.333267f, 275U },
    { 122.500000f, 300U },
};
static const MOTOR_FEEDFORWARD_LUT_t left_forward_lut = {
    .points = left_forward_points,
    .count = 10U,
    .first_reliable_index = 0U
};

static const MOTOR_FEEDFORWARD_Point_t left_reverse_points[] = {
    { 14.023700f, 75U },
    { 25.595233f, 100U },
    { 37.428600f, 125U },
    { 49.190400f, 150U },
    { 60.809500f, 175U },
    { 72.452400f, 200U },
    { 84.428600f, 225U },
    { 96.119133f, 250U },
    { 107.880867f, 275U },
    { 119.309600f, 300U },
};
static const MOTOR_FEEDFORWARD_LUT_t left_reverse_lut = {
    .points = left_reverse_points,
    .count = 10U,
    .first_reliable_index = 0U
};

static const MOTOR_FEEDFORWARD_Point_t right_forward_points[] = {
    { 13.785600f, 75U },
    { 25.000100f, 100U },
    { 36.476300f, 125U },
    { 47.690433f, 150U },
    { 59.261833f, 175U },
    { 70.452367f, 200U },
    { 81.904833f, 225U },
    { 93.237900f, 250U },
    { 104.738067f, 275U },
    { 116.095300f, 300U },
};
static const MOTOR_FEEDFORWARD_LUT_t right_forward_lut = {
    .points = right_forward_points,
    .count = 10U,
    .first_reliable_index = 0U
};

static const MOTOR_FEEDFORWARD_Point_t right_reverse_points[] = {
    { 13.142767f, 75U },
    { 24.595200f, 100U },
    { 35.333333f, 125U },
    { 46.642967f, 150U },
    { 57.547600f, 175U },
    { 68.738000f, 200U },
    { 79.833333f, 225U },
    { 90.619033f, 250U },
    { 102.095333f, 275U },
    { 112.880833f, 300U },
};
static const MOTOR_FEEDFORWARD_LUT_t right_reverse_lut = {
    .points = right_reverse_points,
    .count = 10U,
    .first_reliable_index = 0U
};

/* Explicit magnitude-table policy: forward measurements only. */
#define runtime_left_lut left_forward_lut
#define runtime_right_lut right_forward_lut
