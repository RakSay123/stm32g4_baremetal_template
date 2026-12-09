#include <stddef.h>
#include "ir_reflectance.h"

static IR_Status_t ir_init_adc_group(const IR_ADC_Group_Config_t *group, ADC_Clock_Mode_t clock_mode)
{
    if (group == NULL || group->receivers == NULL) return IR_ERROR_NULL;

    if (group->receiver_count == 0U || group->receiver_count > IR_MAX_RECEIVERS) return IR_ERROR_INVALID_CONFIG;

    ADC_Channel_Config_t channels[IR_MAX_RECEIVERS];

    for (uint8_t i = 0; i < group->receiver_count; i++)
    {
        channels[i] = group->receivers[i].adc_channel;
    }

    ADC_Config_t adc_cfg = {
        .instance = group->instance,
        .clk_mode = clock_mode,
        .seq_len = group->receiver_count,
        .channels = channels
    };

    if (adc_init(&adc_cfg) != ADC_OK) return IR_ERROR_ADC;

    return IR_OK;
}

static IR_Status_t ir_validate_config(const IR_Array_Config_t *cfg)
{
    if (cfg == NULL || cfg->emitters == NULL || cfg->adc_groups == NULL) return IR_ERROR_NULL;
    if (cfg->emitter_count == 0U || cfg->emitter_count > IR_MAX_EMITTER_GROUPS) return IR_ERROR_INVALID_CONFIG;
    if (cfg->adc_group_count == 0U || cfg->adc_group_count > IR_MAX_ADC_GROUPS) return IR_ERROR_INVALID_CONFIG;
    if (cfg->adc_clock_mode < ADC_CLK_MODE_SYNC_HCLK_DIV_1 || cfg->adc_clock_mode > ADC_CLK_MODE_SYNC_HCLK_DIV_4) return IR_ERROR_INVALID_CONFIG;
    if (cfg->settling_time_ms == 0U) return IR_ERROR_INVALID_CONFIG;

    bool sensor_used[IR_MAX_RECEIVERS] = {false};

    for (uint8_t i = 0; i < cfg->emitter_count; i++)
    {
        const IR_Emitter_Config_t *emitter = &cfg->emitters[i];

        if (emitter->gpio.port == NULL || emitter->gpio.pin > 15U) return IR_ERROR_INVALID_CONFIG;
    }

    for (uint8_t i = 0; i < cfg->adc_group_count; i++)
    {
        const IR_ADC_Group_Config_t *group = &cfg->adc_groups[i];

        if (group->instance == NULL || group->receivers == NULL) return IR_ERROR_NULL;
        if (group->receiver_count == 0U || group->receiver_count > IR_MAX_RECEIVERS) return IR_ERROR_INVALID_CONFIG;

        for (uint8_t j = 0; j < i; j++)
        {
            if (cfg->adc_groups[j].instance == group->instance) return IR_ERROR_INVALID_CONFIG;
        }

        for (uint8_t j = 0; j < group->receiver_count; j++)
        {
            const IR_Receiver_Config_t *receiver = &group->receivers[j];

            if (receiver->gpio.port == NULL || receiver->gpio.pin > 15U) return IR_ERROR_INVALID_CONFIG;

            if (receiver->adc_channel.channel > 18U || (unsigned)receiver->adc_channel.sample_time > ADC_SMP_CYC_640_POINT_5) return IR_ERROR_INVALID_CONFIG;
            if (receiver->emitter_group >= cfg->emitter_count) return IR_ERROR_INVALID_CONFIG;
            if (receiver->sensor_index >= IR_MAX_RECEIVERS) return IR_ERROR_INVALID_CONFIG;
            if (sensor_used[receiver->sensor_index]) return IR_ERROR_INVALID_CONFIG;

            sensor_used[receiver->sensor_index] = true;
        }
    }

    return IR_OK;
}

static IR_Status_t ir_set_emitter(const IR_Emitter_Config_t *emitter, bool enabled)
{
    if (emitter == NULL) return IR_ERROR_NULL;

    GPIO_Pin_t gpio = emitter->gpio;
    GPIO_State_t state = (enabled == emitter->active_high) ? GPIO_HIGH : GPIO_LOW;

    if (gpio_write(&gpio, state) != GPIO_OK) return IR_ERROR_GPIO;

    return IR_OK;
}

static IR_Status_t ir_all_emitters_off(const IR_Array_Config_t *cfg)
{
    IR_Status_t result = IR_OK;

    for (uint8_t i = 0; i < cfg->emitter_count; i++)
    {
        IR_Status_t status = ir_set_emitter(&cfg->emitters[i], false);
        if (status != IR_OK) result = status;
    }

    return result;
}

static IR_Status_t ir_init_emitters(const IR_Array_Config_t *cfg)
{
    for (uint8_t i = 0; i < cfg->emitter_count; i++)
    {
        const IR_Emitter_Config_t *emitter = &cfg->emitters[i];

        if (gpio_enable_clock(emitter->gpio.port) != GPIO_OK) return IR_ERROR_GPIO;

        IR_Status_t status = ir_set_emitter(emitter, false);

        if (status != IR_OK) return status;

        GPIO_Config_t gpio_cfg = {
            .port = emitter->gpio.port,
            .pin = emitter->gpio.pin,
            .mode = GPIO_MODE_OUTPUT,
            .otype = GPIO_PUSH_PULL,
            .speed = GPIO_SPEED_LOW,
            .pull = GPIO_NO_PULL,
            .alternate = GPIO_AF0
        };

        if (gpio_init(&gpio_cfg) != GPIO_OK) return IR_ERROR_GPIO;
    }

    return IR_OK;
}

static IR_Status_t ir_init_receivers(const IR_Array_Config_t *cfg)
{
    for (uint8_t i = 0; i < cfg->adc_group_count; i++)
    {
        const IR_ADC_Group_Config_t *group = &cfg->adc_groups[i];

        for (uint8_t j = 0; j < group->receiver_count; j++)
        {
            const IR_Receiver_Config_t *receiver = &group->receivers[j];

            GPIO_Config_t gpio_cfg = {
                .port = receiver->gpio.port,
                .pin = receiver->gpio.pin,
                .mode = GPIO_MODE_ANALOG,
                .pull = GPIO_NO_PULL
            };

            if (gpio_init(&gpio_cfg) != GPIO_OK) return IR_ERROR_GPIO;
        }
    }

    return IR_OK;
}

IR_Status_t ir_array_init(IR_Array_t *array, const IR_Array_Config_t *cfg)
{
    if (array == NULL || cfg == NULL) return IR_ERROR_NULL;
    if (array->initialized) return IR_ERROR_BUSY;

    IR_Status_t status = ir_validate_config(cfg);

    if (status != IR_OK) return status;

    *array = (IR_Array_t){0};

    array->cfg = cfg;
    array->state = IR_STATE_IDLE;

    status = ir_init_emitters(cfg);
    if (status != IR_OK) goto fail;

    status = ir_init_receivers(cfg);
    if (status != IR_OK) goto fail;

    uint8_t initialized_adc_count = 0U;

    for (uint8_t i = 0; i < cfg->adc_group_count; i++)
    {
        status = ir_init_adc_group(&cfg->adc_groups[i], cfg->adc_clock_mode);
        if (status != IR_OK)
        {
            for (uint8_t j = 0; j < initialized_adc_count; j++) adc_disable(cfg->adc_groups[j].instance);
            goto fail;
        }

        initialized_adc_count++;
    }

    array->initialized = true;

    return IR_OK;

fail:
    array->state = IR_STATE_ERROR;
    array->initialized = false;

    return status;
}

IR_Status_t ir_array_start(IR_Array_t *array, uint32_t current_ms)
{
    return IR_ERROR;
}

IR_Status_t ir_array_update(IR_Array_t *array, uint32_t current_ms)
{
    return IR_ERROR;
}

IR_Status_t ir_array_get_reading(const IR_Array_t *array, uint8_t sensor_index, IR_Reading_t *reading)
{
    return IR_ERROR;
}

bool ir_array_data_ready(const IR_Array_t *array)
{
    return false;
}