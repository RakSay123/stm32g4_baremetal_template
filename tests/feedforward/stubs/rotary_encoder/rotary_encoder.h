#pragma once
#include <stdint.h>

/* Only encoder I/O is substituted. The real PID, motor controller, generic
 * motor driver, DC motor, and LUT implementations are compiled by the tests. */
typedef enum { ROTARY_ENCODER_OK, ROTARY_ENCODER_ERR } ROTARY_ENCODER_Status_t;
typedef struct { float rpm; } ROTARY_ENCODER_t;
ROTARY_ENCODER_Status_t rotary_encoder_init(ROTARY_ENCODER_t *encoder);
ROTARY_ENCODER_Status_t rotary_encoder_update_distance(ROTARY_ENCODER_t *encoder);
ROTARY_ENCODER_Status_t rotary_encoder_update_velocity(ROTARY_ENCODER_t *encoder, uint32_t now_ms);
float rotary_encoder_get_rpm(ROTARY_ENCODER_t *encoder);
