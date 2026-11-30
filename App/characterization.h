#pragma once
#include <stdint.h>

/* Exclusive open-loop application. Never calls motor_controller_update(). */
void characterization_init(void);
void characterization_update(uint32_t now_ms);
