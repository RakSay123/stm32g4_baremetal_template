#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "stm32g474xx.h"
#include "gpio/gpio.h"
#include "adc/adc.h"

#define IR_MAX_RECEIVERS       6U
#define IR_MAX_EMITTER_GROUPS  3U
#define IR_MAX_ADC_GROUPS      2U

typedef enum {
    IR_OK = 0,
    IR_PENDING,
    IR_ERROR_NULL,
    IR_ERROR_INVALID_CONFIG,
    IR_ERROR_GPIO,
    IR_ERROR_ADC,
    IR_ERROR_BUSY,
    IR_ERROR_TIMEOUT,
    IR_ERROR
} IR_Status_t;

typedef enum {
    IR_STATE_IDLE,
    IR_STATE_AMBIENT_SETTLING,
    IR_STATE_AMBIENT_ACQUISITION,
    IR_STATE_EMITTER_SETTLING,
    IR_STATE_ILLUMINATED_ACQUISITION,
    IR_STATE_READY,
    IR_STATE_ERROR
} IR_State_t;

typedef struct {
    GPIO_Pin_t gpio;
    bool active_high;
} IR_Emitter_Config_t;

typedef struct {
    GPIO_Pin_t gpio;
    ADC_Channel_Config_t adc_channel;

    uint8_t emitter_group;
    uint8_t sensor_index;
} IR_Receiver_Config_t;

typedef struct {
    ADC_TypeDef *instance;

    const IR_Receiver_Config_t *receivers;
    uint8_t receiver_count;
} IR_ADC_Group_Config_t;

typedef struct {
    ADC_Clock_Mode_t adc_clock_mode;

    const IR_ADC_Group_Config_t *adc_groups;
    uint8_t adc_group_count;

    const IR_Emitter_Config_t *emitters;
    uint8_t emitter_count;

    uint32_t settling_time_ms;
    uint32_t acquisition_timeout_ms;
} IR_Array_Config_t;

typedef struct {
    uint16_t ambient_adc;
    uint16_t illuminated_adc;

    int32_t signal;
} IR_Reading_t;

typedef struct {
    uint8_t result_index;
    bool complete;
} IR_ADC_Group_Runtime_t;

typedef struct {
    const IR_Array_Config_t *cfg;

    IR_State_t state;

    IR_ADC_Group_Runtime_t adc_runtime[IR_MAX_ADC_GROUPS];

    IR_Reading_t readings[IR_MAX_RECEIVERS];

    uint8_t active_emitter_group;
    uint32_t state_start_ms;
    
    uint32_t sequence_number;
    uint32_t timestamp_ms;
    
    IR_Status_t last_error;

    bool initialized;
    bool data_ready;
} IR_Array_t;

IR_Status_t ir_array_init(IR_Array_t *array, const IR_Array_Config_t *cfg);

IR_Status_t ir_array_start(IR_Array_t *array, uint32_t current_ms);

IR_Status_t ir_array_update(IR_Array_t *array, uint32_t current_ms);

IR_Status_t ir_array_get_reading(const IR_Array_t *array, uint8_t sensor_index, IR_Reading_t *reading);

bool ir_array_data_ready(const IR_Array_t *array);