#pragma once

#include "board_config.h"

#include "gpio/gpio.h"
#include "uart/uart.h"

#include "led/led.h"
#include "console/console.h"
#include "ir_reflectance/ir_reflectance.h"

LED_t* board_get_status_led(void);

CONSOLE_t* board_get_console(void);

IR_Array_t *board_get_ir_array(void);

const IR_Array_Config_t *board_get_ir_array_config(void);
