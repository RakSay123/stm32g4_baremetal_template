#pragma once

#include "console/console.h"
#include "differential_drive/differential_drive.h"
#include <stdbool.h>
#include <stdint.h>

/* Console commands for trying out the drive: press g for the list. */

void drive_test_init(CONSOLE_t *console, DIFFERENTIAL_DRIVE_t *drive, GPIO_Pin_t *motor_power);

/* Call on every pass of the main loop. Runs the drive at a steady rate. */
void drive_test_update(uint32_t current_ms);

/* Returns false if the character is not a drive command. */
bool drive_test_command(char character);
