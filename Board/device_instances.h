#pragma once

#include "board_config.h"

#include "gpio/gpio.h"
#include "uart/uart.h"

#include "led/led.h"
#include "console/console.h"
#include "ir_reflectance/ir_reflectance.h"

#include "motor_controller/motor_controller.h"
#include "dual_motor_controller/dual_motor_controller.h"
#include "differential_drive/differential_drive.h"
#include "tb6612fng/tb6612fng_motor_driver.h"
#include <stdbool.h>

LED_t* board_get_status_led(void);

CONSOLE_t* board_get_console(void);

IR_Array_t *board_get_ir_array(void);

const IR_Array_Config_t *board_get_ir_array_config(void);

TB6612FNG_t *board_get_motor_driver_chip(void);

MOTOR_DRIVER_t *board_get_motor_driver(void);

MOTOR_CONTROLLER_t *board_get_left_motor(void);

MOTOR_CONTROLLER_t *board_get_right_motor(void);

DUAL_MOTOR_CONTROLLER_t *board_get_motors(void);

DIFFERENTIAL_DRIVE_t *board_get_drive(void);

const DIFFERENTIAL_DRIVE_Config_t *board_get_drive_config(void);

/* Pin that switches the motor battery on (high) */
GPIO_Pin_t *board_get_motor_power_pin(void);
