#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "app.h"
#include "app_config.h"
#include "device_instances.h"
#include "drive_test.h"

#include "systick/systick.h"

#include "console/console.h"
#include "led/led.h"
#include "ir_reflectance/ir_reflectance.h"

static LED_t *led;
static CONSOLE_t *console;
static IR_Array_t *ir_array;

static bool app_ready = false;

static uint32_t previous_toggle_ms;
static uint32_t previous_frame_ms;
static uint32_t previous_print_ms;

static bool heartbeat_enabled = true;
static bool telemetry_enabled = false;

static bool acquisition_enabled = false;
static bool acquisition_active = false;

static bool sample_available = false;

static IR_Reading_t latest_readings[IR_MAX_RECEIVERS];
static bool sensor_available[IR_MAX_RECEIVERS];

static uint32_t latest_sequence_number;
static uint32_t latest_timestamp_ms;

static uint32_t uart_rx_errors = 0U;

static void app_update_status_led(uint32_t current_ms)
{
    if (!heartbeat_enabled) return;

    if (current_ms - previous_toggle_ms < APP_STATUS_LED_PERIOD_MS) return;

    previous_toggle_ms = current_ms;

    led_toggle(led);
}

static void app_print_banner(void)
{
    console_println(console, "");
    console_println(console, "========================================");

    console_println(console, "  STM32G474 | IR ARRAY TEST");

    console_println(console, "========================================");

    console_println(console, "");
}

static void app_print_help(void)
{
    console_println(console, "");
    console_println(console, "COMMANDS");
    console_println(console, "----------------------------------------");

    console_println(console, "  e  Enable IR acquisition");
    console_println(console, "  d  Disable IR acquisition");
    console_println(console, "  s  Display sensor readings");
    console_println(console, "  p  Enable telemetry");
    console_println(console, "  q  Disable telemetry");
    console_println(console, "  l  Toggle status LED");
    console_println(console, "  b  Toggle heartbeat");
    console_println(console, "  r  Display UART RX errors");
    console_println(console, "  g  Drive commands");
    console_println(console, "  h  Display help");

    console_println(console, "----------------------------------------");

    console_println(console, "");
}

static void app_print_reading(uint8_t sensor_index)
{
    const IR_Reading_t *reading = &latest_readings[sensor_index];

    console_print(console, "[IR] S");
    console_print_uint(console, sensor_index);

    console_print(console, " | OFF: ");
    console_print_uint(console, reading->ambient_adc);

    console_print(console, " | ON: ");
    console_print_uint(console, reading->illuminated_adc);

    console_print(console, " | Signal: ");
    console_print_int(console, reading->signal);

    console_println(console, "");
}

static void app_print_frame(void)
{
    if (!sample_available)
    {
        console_println(console, "[IR] No completed frame");
        return;
    }

    console_print(console, "[FRAME] ");
    console_print_uint(console, latest_sequence_number);

    console_print(console, " | Time: ");
    console_print_uint(console, latest_timestamp_ms);

    console_println(console, " ms");

    for (uint8_t i = 0U; i < IR_MAX_RECEIVERS; i++)
    {
        if (sensor_available[i]) app_print_reading(i);
    }
}

static void app_print_sensor_status(void)
{
    console_println(console, "");
    console_println(console, "SENSOR STATUS");
    console_println(console, "----------------------------------------");

    console_print(console, "  Acquisition: ");
    console_println(console, acquisition_enabled ? "ON" : "OFF");

    console_print(console, "  ADC groups : ");
    console_print_uint( console, ir_array->cfg->adc_group_count);
    console_println(console, "");

    console_print(console, "  Emitters   : ");
    console_print_uint(console, ir_array->cfg->emitter_count);
    console_println(console, "");

    console_print(console, "  Telemetry  : ");
    console_println(console, telemetry_enabled ? "ON" : "OFF");

    console_print(console, "  RX errors  : ");
    console_print_uint(console, uart_rx_errors);
    console_println(console, "");

    console_print(console, "  IR error   : ");
    console_print_uint(console, ir_array->last_error);
    console_println(console, "");

    app_print_frame();

    console_println(console, "----------------------------------------");

    console_println(console, "");
}

static void app_handle_ir_error(IR_Status_t status)
{
    acquisition_enabled = false;
    acquisition_active = false;
    sample_available = false;

    console_print(console, "[ERR] IR acquisition failed: ");
    console_print_uint(console, (uint32_t)status);
    console_println(console, "");
}

static void app_collect_ir_frame(void)
{
    for (uint8_t i = 0U; i < IR_MAX_RECEIVERS; i++)
    {
        IR_Status_t status = ir_array_get_reading(ir_array, i, &latest_readings[i]);

        sensor_available[i] = (status == IR_OK);
    }

    latest_sequence_number = ir_array->sequence_number;
    latest_timestamp_ms = ir_array->timestamp_ms;

    sample_available = true;
}

static void app_update_ir(uint32_t current_ms)
{
    if (acquisition_active)
    {
        IR_Status_t status = ir_array_update(ir_array, current_ms);
        if (status == IR_PENDING) return;

        if (status != IR_OK)
        {
            app_handle_ir_error(status);
            return;
        }

        if (ir_array_data_ready(ir_array))
        {
            app_collect_ir_frame();
            acquisition_active = false;
        }

        return;
    }

    if (!acquisition_enabled) return;
    if (current_ms - previous_frame_ms < APP_IR_FRAME_PERIOD_MS) return;
 
    previous_frame_ms = current_ms;

    IR_Status_t status = ir_array_start(ir_array, current_ms);

    if (status != IR_OK)
    {
        app_handle_ir_error(status);
        return;
    }

    acquisition_active = true;
}

static void app_update_telemetry(uint32_t current_ms)
{
    if (!telemetry_enabled || !sample_available || !acquisition_enabled) return;
    if (current_ms - previous_print_ms < APP_STATUS_PRINT_PERIOD_MS) return;

    previous_print_ms = current_ms;

    app_print_frame();
}

static void app_handle_command(char character)
{
    switch (character)
    {
        case 'e':
            if (ir_array->state == IR_STATE_ERROR)
            {
                console_println(console, "[ERR] IR fault latched; reset required");
                break;
            }

            acquisition_enabled = true;
            console_println(console, "[OK] IR acquisition enabled");
            break;

        case 'd':
            acquisition_enabled = false;
            console_println(console, acquisition_active ? "[OK] Stopping after current frame" : "[OK] IR acquisition disabled");
            break;

        case 's':
            app_print_sensor_status();
            break;

        case 'p':
            telemetry_enabled = true;
            console_println(console, "[OK] Telemetry enabled");
            break;

        case 'q':
            telemetry_enabled = false;
            console_println(console, "[OK] Telemetry disabled");
            break;

        case 'l':
            heartbeat_enabled = false;
            led_toggle(led);
            console_println(console, "[OK] LED toggled (heartbeat OFF)");
            break;

        case 'b':
            heartbeat_enabled = !heartbeat_enabled;
            previous_toggle_ms = systick_get_ms();
            console_println(console, heartbeat_enabled ? "[OK] Heartbeat ON" : "[OK] Heartbeat OFF");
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
            if (drive_test_command(character)) break;
            console_println(console, "[ERR] Unknown command. Type h for help.");
            break;
    }
}

static void app_process_rx(void)
{
    for (uint32_t i = 0U; i < APP_RX_BYTES_PER_UPDATE; i++)
    {
        char character;

        CONSOLE_Status_t status = console_read_char(console, &character);
        if (status == CONSOLE_NO_DATA) return;

        if (status != CONSOLE_OK)
        {
            uart_rx_errors++;
            return;
        }

        if ((uint8_t)character < 32U || (uint8_t)character > 126U) continue;

        char command_line[] = { ' ', '>', ' ', character, '\r', '\n', '\0' };

        console_print(console, command_line);

        app_handle_command(character);
    }
}

void app_init(void)
{
    app_ready = false;

    led = board_get_status_led();
    console = board_get_console();
    ir_array = board_get_ir_array();

    if (console == NULL) return;

    console_set_echo(console, false);

    app_print_banner();

    if (led == NULL || ir_array == NULL || !ir_array->initialized || ir_array->cfg == NULL)
    {
        console_println(console, "[ERR] Application initialization failed");

        return;
    }

    uint32_t current_ms = systick_get_ms();

    previous_toggle_ms = current_ms;
    previous_frame_ms = current_ms;
    previous_print_ms = current_ms;

    heartbeat_enabled = true;
    telemetry_enabled = false;

    acquisition_enabled = false;
    acquisition_active = false;

    sample_available = false;

    latest_sequence_number = 0U;
    latest_timestamp_ms = 0U;

    uart_rx_errors = 0U;

    for (uint8_t i = 0U; i < IR_MAX_RECEIVERS; i++)
    {
        latest_readings[i] = (IR_Reading_t){0};
        sensor_available[i] = false;
    }

    drive_test_init(console, board_get_drive(), board_get_motor_power_pin());

    app_ready = true;

    console_println(console, "[OK] IR array initialized");

    console_print(console, "[OK] ADC groups: ");
    console_print_uint(console, ir_array->cfg->adc_group_count);
    console_println(console, "");

    console_print(console, "[OK] Emitter groups: ");
    console_print_uint(console, ir_array->cfg->emitter_count);
    console_println(console, "");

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

        uint32_t current_ms = systick_get_ms();

        app_update_status_led(current_ms);
        app_update_ir(current_ms);
        app_update_telemetry(current_ms);
        drive_test_update(current_ms);
    }

    if (console != NULL)
    {
        for (uint32_t i = 0U; i < APP_TX_SERVICE_CALLS; i++) console_process(console);
    }
}