#include <stdint.h>
#include <stdbool.h>

#include "app.h"
#include "app_config.h"
#include "device_instances.h"

#include "systick/systick.h"
#include "console/console.h"
#include "dual_motor_controller/dual_motor_controller.h"
#include "dc_motor/dc_motor.h"
#include "motor_driver/motor_driver.h"
#include "rotary_encoder/rotary_encoder.h"

#define DEBUG_PWM             200U
#define DEBUG_PHASE_MS        2000U
#define DEBUG_PRINT_MS       100U
#define DEBUG_CONTROL_MS      20U
#define DEBUG_PHASE_COUNT      8U

static LED_t *led;
static DUAL_MOTOR_CONTROLLER_t *dual;
static CONSOLE_t *console;

static uint32_t previous_toggle_ms;
static uint32_t previous_print_ms;
static uint32_t previous_encoder_ms;
static uint32_t phase_start_ms;

static uint32_t current_phase;
static bool test_running;

static void app_stop_motors(void)
{
    if (dual == NULL) return;

    dc_motor_brake(dual->left->motor);
    dc_motor_brake(dual->right->motor);
}

static void app_print_phase(void)
{
    console_print(console, "\r\n[DEBUG] Phase ");
    console_print_int(console, current_phase + 1U);
    console_println(console, "");

    switch (current_phase)
    {
        case 0:
            console_println(console, "LEFT FORWARD");
            break;

        case 1:
            console_println(console, "BOTH STOPPED");
            break;

        case 2:
            console_println(console, "LEFT REVERSE");
            break;

        case 3:
            console_println(console, "BOTH STOPPED");
            break;

        case 4:
            console_println(console, "RIGHT FORWARD");
            break;

        case 5:
            console_println(console, "BOTH STOPPED");
            break;

        case 6:
            console_println(console, "RIGHT REVERSE");
            break;

        case 7:
            console_println(console, "BOTH STOPPED");
            break;
    }
}

static bool app_apply_phase(void)
{
    app_stop_motors();

    DC_MOTOR_Status_t status = DC_MOTOR_OK;

    switch (current_phase)
    {
        case 0:
            status = dc_motor_set_speed_and_direction(dual->left->motor, MOTOR_DRIVER_FORWARD, DEBUG_PWM);
            break;

        case 2:
            status = dc_motor_set_speed_and_direction(dual->left->motor, MOTOR_DRIVER_REVERSE, DEBUG_PWM);
            break;

        case 4:
            status = dc_motor_set_speed_and_direction(dual->right->motor, MOTOR_DRIVER_FORWARD, DEBUG_PWM);
            break;

        case 6:
            status = dc_motor_set_speed_and_direction(dual->right->motor, MOTOR_DRIVER_REVERSE, DEBUG_PWM);
            break;

        default:
            break;
    }

    if (status != DC_MOTOR_OK)
    {
        app_stop_motors();
        console_println(console, "[ERROR] Motor command failed!");
        test_running = false;
        return false;
    }

    app_print_phase();
    return true;
}

static void app_update_encoders(uint32_t current_ms)
{
    uint32_t elapsed_ms = current_ms - previous_encoder_ms;

    if (elapsed_ms < DEBUG_CONTROL_MS) return;

    previous_encoder_ms = current_ms;

    ROTARY_ENCODER_t *left = dual->left->encoder;
    ROTARY_ENCODER_t *right = dual->right->encoder;

    if (rotary_encoder_update_distance(left) != ROTARY_ENCODER_OK ||
        rotary_encoder_update_velocity(left, current_ms) != ROTARY_ENCODER_OK ||
        rotary_encoder_update_distance(right) != ROTARY_ENCODER_OK ||
        rotary_encoder_update_velocity(right, current_ms) != ROTARY_ENCODER_OK)
    {
        app_stop_motors();
        test_running = false;
        console_println(console, "[ERROR] Encoder update failed!");
    }
}

static void app_update_print(uint32_t current_ms)
{
    if (current_ms - previous_print_ms < DEBUG_PRINT_MS)
        return;

    previous_print_ms = current_ms;

    float left_rpm =
        rotary_encoder_get_rpm(dual->left->encoder);

    float right_rpm =
        rotary_encoder_get_rpm(dual->right->encoder);

    console_print(console, "[DEBUG] Phase: ");
    console_print_int(console, current_phase + 1U);

    console_print(console, " | L RPM: ");
    console_print_float(console, left_rpm, 2);

    console_print(console, " | R RPM: ");
    console_print_float(console, right_rpm, 2);

    console_println(console, "");
}

static void app_update_status_led(uint32_t current_ms)
{
    if (current_ms - previous_toggle_ms <
        APP_STATUS_LED_PERIOD_MS)
        return;

    previous_toggle_ms = current_ms;
    led_toggle(led);
}

void app_init(void)
{
    led = board_get_status_led();
    dual = board_get_dual_motor_controller();
    console = board_get_console();

    if (led == NULL || dual == NULL || console == NULL)
        return;

    app_stop_motors();

    console_println(console,
        "\r\n------ OPEN LOOP MOTOR DIAGNOSTIC ------");

    uint32_t current_ms = systick_get_ms();

    previous_toggle_ms = current_ms;
    previous_print_ms = current_ms;
    previous_encoder_ms = current_ms;
    phase_start_ms = current_ms;

    current_phase = 0U;
    test_running = true;

    app_apply_phase();

    RCC->AHB2ENR |= (1U << 1);
    GPIOB->MODER = (GPIOB->MODER & ~(3U << (2 * 15))) | (1U << (2 * 15));
}

void app_update(void)
{
    uint32_t current_ms = systick_get_ms();

    if (test_running)
    {
        if (current_ms - phase_start_ms >= DEBUG_PHASE_MS)
        {
            current_phase++;
            phase_start_ms = current_ms;

            if (current_phase >= DEBUG_PHASE_COUNT)
            {
                app_stop_motors();
                test_running = false;
                console_println(console,
                    "\r\n[DEBUG] Test complete.");
            }
            else
            {
                app_apply_phase();
            }
        }

        if (test_running)
        {
            app_update_encoders(current_ms);

            if (test_running)
                app_update_print(current_ms);
        }
    }

    app_update_status_led(current_ms);
    console_process(console);

    if (!test_running) GPIOB->ODR |= (1U << 15);
}
