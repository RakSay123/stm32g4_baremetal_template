#include "board_init.h"

#include <stdint.h>
#include <stddef.h>

#include "board_config.h"
#include "device_instances.h"

#include "systick/systick.h"

#include "led/led.h"
#include "console/console.h"
#include "ir_reflectance/ir_reflectance.h"

#define MOTOR_KP  1.0f
#define MOTOR_KI  10.0f
#define MOTOR_KD  0.0f

static BOARD_Status_t board_init_motor(MOTOR_CONTROLLER_t *motor)
{
    if (motor_controller_init(motor, MOTOR_KP, MOTOR_KI, MOTOR_KD, 0.0f, (float)BOARD_MOTOR_PWM_PERIOD) != MOTOR_CONTROLLER_OK) return BOARD_STATUS_MOTOR_ERROR;
    if (motor_controller_set_feedforward(motor, true) != MOTOR_CONTROLLER_OK) return BOARD_STATUS_MOTOR_ERROR;

    return BOARD_STATUS_OK;
}

static BOARD_Status_t board_init_drive(void)
{
    /* Keep the motor battery off until it is asked for */
    const GPIO_Pin_t *power = board_get_motor_power_pin();
    GPIO_Config_t power_cfg = { .port = power->port, .pin = power->pin, .mode = GPIO_MODE_OUTPUT, .otype = GPIO_PUSH_PULL, .speed = GPIO_SPEED_LOW, .pull = GPIO_NO_PULL };
    if (gpio_init(&power_cfg) != GPIO_OK) return BOARD_STATUS_GPIO_ERROR;
    if (gpio_write(board_get_motor_power_pin(), GPIO_LOW) != GPIO_OK) return BOARD_STATUS_GPIO_ERROR;

    /* The PWM and encoder drivers expect their timers to be running already */
    const TIM_Config_t pwm_timer = { .TIMx = TIM1, .arr = BOARD_MOTOR_PWM_PERIOD };
    const TIM_Config_t left_encoder_timer = { .TIMx = TIM2, .arr = 0xFFFFU };
    const TIM_Config_t right_encoder_timer = { .TIMx = TIM3, .arr = 0xFFFFU };

    if (timer_init(&pwm_timer) != TIM_OK) return BOARD_STATUS_MOTOR_ERROR;
    if (timer_init(&left_encoder_timer) != TIM_OK) return BOARD_STATUS_MOTOR_ERROR;
    if (timer_init(&right_encoder_timer) != TIM_OK) return BOARD_STATUS_MOTOR_ERROR;

    if (tb6612fng_init(board_get_motor_driver_chip()) != TB6612FNG_OK) return BOARD_STATUS_MOTOR_ERROR;
    if (tb6612fng_motor_driver_bind(board_get_motor_driver(), board_get_motor_driver_chip()) != MOTOR_DRIVER_OK) return BOARD_STATUS_MOTOR_ERROR;

    if (board_init_motor(board_get_left_motor()) != BOARD_STATUS_OK) return BOARD_STATUS_MOTOR_ERROR;
    if (board_init_motor(board_get_right_motor()) != BOARD_STATUS_OK) return BOARD_STATUS_MOTOR_ERROR;

    if (dual_motor_controller_init(board_get_motors(), board_get_left_motor(), board_get_right_motor()) != DUAL_MOTOR_CONTROLLER_OK) return BOARD_STATUS_MOTOR_ERROR;
    if (differential_drive_init(board_get_drive(), board_get_motors(), board_get_drive_config()) != DIFFERENTIAL_DRIVE_OK) return BOARD_STATUS_MOTOR_ERROR;

    return BOARD_STATUS_OK;
}

BOARD_Status_t board_init(void)
{
    LED_t *status_led = board_get_status_led();
    if (status_led == NULL) return BOARD_STATUS_LED_ERROR;

    CONSOLE_t *console = board_get_console();
    if (console == NULL) return BOARD_STATUS_CONSOLE_ERROR;

    SYSTICK_Config_t systick_cfg = {
        .clock_hz = BOARD_FCLK_HZ,
        .timebase = SYSTICK_TIMEBASE_1MS
    };
    if (systick_init(&systick_cfg) != SYSTICK_OK) return BOARD_STATUS_SYSTICK_ERROR;

    if (led_init(status_led) != LED_OK) return BOARD_STATUS_LED_ERROR;

    if (console_init(console) != CONSOLE_OK) return BOARD_STATUS_CONSOLE_ERROR;

    IR_Status_t ir_status = ir_array_init(board_get_ir_array(), board_get_ir_array_config());

    if (ir_status != IR_OK) return BOARD_STATUS_IR_ERROR;

    return board_init_drive();
}