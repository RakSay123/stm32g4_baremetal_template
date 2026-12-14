#pragma once

#define BOARD_FCLK_HZ                 16000000U
#define BOARD_SYSTICK_HZ              1000U
#define BAUD_RATE 					  115200U

/* PLACEHOLDERS from the old robot: replace with measurements of this one.
 * Distances and turns will be off until then.
 */
#define BOARD_WHEEL_RADIUS_MM         12.0f   /* PLACEHOLDER */
#define BOARD_TRACK_WIDTH_MM          72.0f   /* PLACEHOLDER: between the centers of the two wheels */

/* 840 counts per wheel turn, as the timers count all 4 edges of each pulse */
#define BOARD_ENCODER_PULSES_PER_REV  210U

/* The motor feedforward table was measured in counts out of this period */
#define BOARD_MOTOR_PWM_PERIOD        999U

/* Run the wheel test (console: g, then w) and set these from what it shows.
 * A motor is reversed if its wheel rolls backward during the test.
 * An encoder is reversed if its count goes down while the wheel rolls forward.
 */
#define BOARD_LEFT_MOTOR_REVERSED     false
#define BOARD_RIGHT_MOTOR_REVERSED    false
#define BOARD_LEFT_ENCODER_REVERSED   false
#define BOARD_RIGHT_ENCODER_REVERSED  false
