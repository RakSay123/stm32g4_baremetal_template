
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "app.h"
#include "app_config.h"
#include "device_instances.h"

#include "systick/systick.h"
#include "adc/adc.h"

#include "console/console.h"
#include "led/led.h"

#define ADC_TEST_CHANNEL_COUNT 3U

static LED_t *led;
static CONSOLE_t *console;

static uint32_t previous_toggle_ms;
static uint32_t previous_adc_ms;

static bool adc_waiting = false;
static bool adc_result_valid = false;

static uint16_t adc_results[ADC_TEST_CHANNEL_COUNT];
static uint8_t adc_result_index = 0;

static void app_update_status_led(uint32_t current_ms)
{
    if (current_ms - previous_toggle_ms
        < APP_STATUS_LED_PERIOD_MS) return;

    previous_toggle_ms = current_ms;

    led_toggle(led);
}

static void app_update_adc(uint32_t current_ms)
{
    // Start a new regular conversion sequence.
    if (!adc_waiting)
    {
        if (current_ms - previous_adc_ms
            < APP_STATUS_PRINT_PERIOD_MS) return;

        previous_adc_ms = current_ms;

        ADC_Status_t status = adc_start(ADC1);

        if (status != ADC_OK)
        {
            console_println(console, "[APP] ADC start failed!");
            return;
        }

        adc_result_index = 0;
        adc_waiting = true;

        return;
    }

    // Collect individual conversion results.
    if (adc_result_index < ADC_TEST_CHANNEL_COUNT)
    {
        ADC_Status_t status = adc_get_result(
            ADC1,
            &adc_results[adc_result_index]
        );

        if (status == ADC_PENDING) return;

        if (status != ADC_OK)
        {
            console_println(console, "[APP] ADC result failed!");
            adc_waiting = false;
            adc_result_valid = false;
            return;
        }

        adc_result_index++;
    }

    // Publish the buffer only after the entire sequence completes.
    if (adc_result_index == ADC_TEST_CHANNEL_COUNT
        && adc_sequence_complete(ADC1))
    {
        adc_waiting = false;
        adc_result_valid = true;
    }
}

static float app_get_adc_voltage(uint16_t adc_code)
{
    return ((float)adc_code / ADC_MAX_CODE) * ADC_VREF_VOLTAGE;
}

static void app_update_print(void)
{
    if (!adc_result_valid) return;

    adc_result_valid = false;

    for (size_t i = 0; i < ADC_TEST_CHANNEL_COUNT; i++)
    {
        console_print(console, "[ADC] Rank ");
        console_print_int(console, (int32_t)(i + 1U));

        console_print(console, " | Code: ");
        console_print_int(console, adc_results[i]);

        console_print(console, " | Voltage: ");
        console_print_float(
            console,
            app_get_adc_voltage(adc_results[i]),
            3
        );

        console_println(console, " V");
    }

    console_println(console, "");
}

static void app_update_console_input(void)
{
    char character;

    CONSOLE_Status_t status =
        console_read_char(console, &character);

    if (status == CONSOLE_NO_DATA) return;

    if (status != CONSOLE_OK)
    {
        console_println(console, "[APP] UART RX error!");
        return;
    }

    switch (character)
    {
        case 'h':
            console_println(console, "[APP] Hello from STM32!");
            break;

        case 'a':
            console_println(console, "[APP] ADC reading requested.");
            break;

        case 'l':
            led_toggle(led);
            console_println(console, "[APP] LED toggled!");
            break;

        case '\r':
        case '\n':
            break;

        default:
            console_println(console, "[APP] Unknown command.");
            break;
    }
}

void app_init(void)
{
    led = board_get_status_led();
    console = board_get_console();

    console_println(console,
        "\r\n------------ MULTICHANNEL_ADC_TEST ------------");

    uint32_t current_ms = systick_get_ms();

    previous_toggle_ms = current_ms;
    previous_adc_ms = current_ms;

    adc_waiting = false;
    adc_result_valid = false;
    adc_result_index = 0;
}

void app_update(void)
{
    uint32_t current_ms = systick_get_ms();

    app_update_status_led(current_ms);
    app_update_adc(current_ms);
    app_update_print();

    app_update_console_input();

    console_process(console);
}