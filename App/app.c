#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "app.h"
#include "app_config.h"
#include "device_instances.h"

#include "systick/systick.h"
#include "adc/adc.h"
#include "gpio/gpio.h"

#include "console/console.h"
#include "led/led.h"
#include "ir_reflectance/ir_reflectance.h"

/* =========================================================
 * Device Instances
 * ========================================================= */

static LED_t *led;
static CONSOLE_t *console;
static IR_Array_t *ir_array;

static bool app_ready = false;

/* =========================================================
 * Runtime State
 * ========================================================= */

static uint32_t previous_toggle_ms;
static uint32_t previous_adc_ms;

/* ADC state */
static bool adc_waiting = false;
static bool adc_result_valid = false;
static bool adc_sample_available = false;

static uint16_t latest_adc_code = 0U;

/* Emitter state */
static bool emitter_enabled = false;
static bool emitter_change_pending = false;
static bool requested_emitter_state = false;

/* Console state */
static bool telemetry_enabled = false;
static uint32_t uart_rx_errors = 0U;

/* Status LED state */
static bool heartbeat_enabled = true;

/* =========================================================
 * Hardware and Conversion Helpers
 * ========================================================= */

static float app_get_adc_voltage(uint16_t adc_code)
{
    return ((float)adc_code / ADC_MAX_CODE)
           * ADC_VREF_VOLTAGE;
}

static void app_update_status_led(uint32_t current_ms)
{
    if (!heartbeat_enabled) return;

    if (current_ms - previous_toggle_ms <
        APP_STATUS_LED_PERIOD_MS) return;

    previous_toggle_ms = current_ms;

    led_toggle(led);
}

static bool app_set_emitter(bool enabled)
{
    const IR_Emitter_Config_t *emitter =
        &ir_array->cfg->emitters[0];

    GPIO_Pin_t gpio = emitter->gpio;

    GPIO_State_t state =
        (enabled == emitter->active_high)
        ? GPIO_HIGH
        : GPIO_LOW;

    if (gpio_write(&gpio, state) != GPIO_OK)
    {
        console_println(console, "[ERR] Emitter GPIO");
        return false;
    }

    emitter_enabled = enabled;

    console_println(console,
        enabled ? "[OK] Emitter ON"
                : "[OK] Emitter OFF");

    return true;
}

/* =========================================================
 * Console Formatting
 * ========================================================= */

static void app_print_banner(void)
{
    console_println(console, "");

    console_println(console,
        "========================================");

    console_println(console,
        "  STM32G474 | IR REFLECTANCE TEST");

    console_println(console,
        "========================================");

    console_println(console, "");
}

static void app_print_help(void)
{
    console_println(console, "");
    console_println(console, "COMMANDS");
    console_println(console, "----------------------------------------");

    console_println(console, "  e  Enable emitter");
    console_println(console, "  d  Disable emitter");
    console_println(console, "  l  Toggle status LED");
    console_println(console, "  b  Toggle LED heartbeat");
    console_println(console, "  s  Display sensor status");
    console_println(console, "  p  Enable telemetry");
    console_println(console, "  q  Disable telemetry");
    console_println(console, "  r  Display UART RX errors");
    console_println(console, "  h  Display help");

    console_println(console, "----------------------------------------");
    console_println(console, "");
}

static void app_print_sensor_status(void)
{
    console_println(console, "");
    console_println(console, "SENSOR STATUS");
    console_println(console, "----------------------------------------");

    console_print(console, "  Emitter   : ");
    console_println(console,
        emitter_enabled ? "ON" : "OFF");

    console_print(console, "  Telemetry : ");
    console_println(console,
        telemetry_enabled ? "ON" : "OFF");

    if (emitter_change_pending)
    {
        console_print(console, "  Requested : ");
        console_println(console,
            requested_emitter_state ? "ON" : "OFF");
    }

    if (adc_sample_available)
    {
        console_print(console, "  ADC       : ");
        console_print_uint(console, latest_adc_code);
        console_print(console, " / ");
        console_print_uint(console, ADC_MAX_CODE);
        console_println(console, "");

        console_print(console, "  Voltage   : ");

        console_print_float(
            console,
            app_get_adc_voltage(latest_adc_code),
            3U
        );

        console_println(console, " V");
    }
    else
    {
        console_println(console,
            "  ADC       : Waiting for sample");
    }

    console_print(console, "  RX errors : ");
    console_print_uint(console, uart_rx_errors);
    console_println(console, "");

    console_println(console, "----------------------------------------");
    console_println(console, "");
}

/* =========================================================
 * Sensor Acquisition
 * ========================================================= */

static void app_update_adc(uint32_t current_ms)
{
    ADC_TypeDef *ADCx =
        ir_array->cfg->adc_groups[0].instance;

    if (!adc_waiting)
    {
        if (current_ms - previous_adc_ms <
            APP_STATUS_PRINT_PERIOD_MS) return;

        previous_adc_ms = current_ms;

        ADC_Status_t status = adc_start(ADCx);

        if (status != ADC_OK)
        {
            adc_sample_available = false;

            console_println(console,
                "[ERR] ADC start failed");

            return;
        }

        adc_waiting = true;

        return;
    }

    ADC_Status_t status =
        adc_get_result(ADCx, &latest_adc_code);

    if (status == ADC_PENDING) return;

    adc_waiting = false;

    if (status != ADC_OK)
    {
        adc_sample_available = false;

        console_println(console,
            "[ERR] ADC result failed");

        return;
    }

    adc_result_valid = true;
    adc_sample_available = true;
}

static void app_update_print(void)
{
    if (!adc_result_valid) return;

    adc_result_valid = false;

    if (!telemetry_enabled) return;

    console_print(console, "[IR] ");

    console_print(console,
        emitter_enabled ? "ON " : "OFF");

    console_print(console, " | ADC: ");
    console_print_uint(console, latest_adc_code);

    console_print(console, " | Voltage: ");

    console_print_float(
        console,
        app_get_adc_voltage(latest_adc_code),
        3U
    );

    console_println(console, " V");
}

static void app_update_emitter(void)
{
    if (!emitter_change_pending) return;
    if (adc_waiting) return;

    emitter_change_pending = false;

    if (requested_emitter_state == emitter_enabled)
    {
        console_println(console,
            emitter_enabled
            ? "[OK] Emitter already ON"
            : "[OK] Emitter already OFF");

        return;
    }

    if (!app_set_emitter(requested_emitter_state))
        return;

    /* Invalidate samples from the previous emitter state. */

    adc_sample_available = false;
    adc_result_valid = false;

    /* Delay the next scheduled conversion. */

    previous_adc_ms = systick_get_ms();
}

/* =========================================================
 * Command Processing
 * ========================================================= */

static void app_handle_command(char character)
{
    switch (character)
    {
        case 'e':
            requested_emitter_state = true;
            emitter_change_pending = true;
            break;

        case 'd':
            requested_emitter_state = false;
            emitter_change_pending = true;
            break;

        case 'l':
            heartbeat_enabled = false;

            led_toggle(led);

            console_println(console,
                "[OK] LED toggled (heartbeat OFF)");

            break;

        case 'b':
            heartbeat_enabled = !heartbeat_enabled;

            previous_toggle_ms = systick_get_ms();

            console_println(console,
                heartbeat_enabled
                ? "[OK] Heartbeat ON"
                : "[OK] Heartbeat OFF");

            break;

        case 's':
            app_print_sensor_status();
            break;

        case 'p':
            telemetry_enabled = true;

            console_println(console,
                "[OK] Telemetry enabled");

            break;

        case 'q':
            telemetry_enabled = false;

            console_println(console,
                "[OK] Telemetry disabled");

            break;

        case 'r':
            console_print(console, "[UART] RX errors: ");
            console_print_uint(console, uart_rx_errors);
            console_println(console, "");
            break;

        case 'h':
            app_print_help();
            break;

        default:
            console_println(console,
                "[ERR] Unknown command. Type h for help.");

            break;
    }
}

static void app_process_rx(void)
{
    for (uint32_t i = 0U;
         i < APP_RX_BYTES_PER_UPDATE;
         i++)
    {
        char character;

        CONSOLE_Status_t status =
            console_read_char(console, &character);

        if (status == CONSOLE_NO_DATA)
            return;

        if (status != CONSOLE_OK)
        {
            uart_rx_errors++;
            return;
        }

        /* Ignore non-printable characters. */

        if ((uint8_t)character < 32U ||
            (uint8_t)character > 126U)
        {
            continue;
        }

        char command_line[] = {
            ' ', '>', ' ', character,
            '\r', '\n', '\0'
        };

        console_print(console, command_line);

        app_handle_command(character);
    }
}

/* =========================================================
 * Application Interface
 * ========================================================= */

void app_init(void)
{
    app_ready = false;

    led = board_get_status_led();
    console = board_get_console();
    ir_array = board_get_ir_array();

    if (console == NULL) return;

    console_set_echo(console, false);

    app_print_banner();

    if (led == NULL ||
        ir_array == NULL ||
        !ir_array->initialized ||
        ir_array->cfg == NULL)
    {
        console_println(console,
            "[ERR] Application initialization failed");

        return;
    }

    /* This application supports one emitter and receiver. */

    if (ir_array->cfg->emitter_count != 1U ||
        ir_array->cfg->adc_group_count != 1U ||
        ir_array->cfg->adc_groups[0].receiver_count != 1U)
    {
        console_println(console,
            "[ERR] Unsupported IR test configuration");

        return;
    }

    uint32_t current_ms = systick_get_ms();

    previous_toggle_ms = current_ms;
    previous_adc_ms = current_ms;

    adc_waiting = false;
    adc_result_valid = false;
    adc_sample_available = false;

    latest_adc_code = 0U;

    emitter_enabled = false;
    emitter_change_pending = false;
    requested_emitter_state = false;

    telemetry_enabled = false;
    heartbeat_enabled = true;

    uart_rx_errors = 0U;

    /* Explicitly establish the initial emitter state. */

    if (!app_set_emitter(false)) return;

    previous_adc_ms = systick_get_ms();

    app_ready = true;

    console_println(console, "[OK] IR array initialized");
    console_println(console, "[OK] Console ready");
    console_println(console, "");
    console_println(console, "Type h for commands.");
    console_println(console, "");
}

void app_update(void)
{
    if (app_ready)
    {
        app_process_rx();

        app_update_emitter();

        uint32_t current_ms = systick_get_ms();

        app_update_status_led(current_ms);

        app_update_adc(current_ms);
        app_update_print();
    }

    /* Service TX even if application initialization failed. */

    if (console != NULL)
    {
        for (uint32_t i = 0U;
             i < APP_TX_SERVICE_CALLS;
             i++)
        {
            console_process(console);
        }
    }
}