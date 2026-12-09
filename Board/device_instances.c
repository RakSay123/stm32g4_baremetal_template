#include "device_instances.h"

static LED_t status_led = {
	.port = GPIOC,
	.pin = 6,
};

static const GPIO_AF_Pin_t USART1_TX = {
	.port = GPIOA,
	.pin = 9,
	.alt = GPIO_AF7
};

static const GPIO_AF_Pin_t USART1_RX = {
	.port = GPIOB,
	.pin = 7,
	.alt = GPIO_AF7
};

static const UART_Config_t uart_cfg = {
	.USARTx = USART1,
	.baud_rate = BAUD_RATE,
	.peripheral_clock_hz = BOARD_FCLK_HZ
};

static CONSOLE_t console = {
	.uart_cfg = &uart_cfg,
	.tx = &USART1_TX,
	.rx = &USART1_RX
};

static const IR_Emitter_Config_t ir_emitters[] = {
    {
        .gpio = {
            .port = GPIOB,
            .pin = 6
        },
        .active_high = true
    },
	{
        .gpio = {
            .port = GPIOB,
            .pin = 9
        },
        .active_high = true
    }
};

static const IR_Receiver_Config_t ir_adc1_receivers[] = {
    {
        .gpio = {
            .port = GPIOA,
            .pin = 2
        },
        .adc_channel = {
            .channel = 3,
            .sample_time = ADC_SMP_CYC_640_POINT_5
        },
        .emitter_group = 0,
        .sensor_index = 0
    },
};

static const IR_Receiver_Config_t ir_adc2_receivers[] = {
    {
        .gpio = {
            .port = GPIOC,
            .pin = 4
        },
        .adc_channel = {
            .channel = 5,
            .sample_time = ADC_SMP_CYC_640_POINT_5
        },
        .emitter_group = 1,
        .sensor_index = 1
    }
};

static const IR_ADC_Group_Config_t ir_adc_groups[] = {
    {
        .instance = ADC1,
        .receivers = ir_adc1_receivers,
        .receiver_count = sizeof(ir_adc1_receivers) / sizeof(ir_adc1_receivers[0])
    },
	{
        .instance = ADC2,
        .receivers = ir_adc2_receivers,
        .receiver_count = sizeof(ir_adc2_receivers) / sizeof(ir_adc2_receivers[0])
    }
};

static const IR_Array_Config_t ir_array_cfg = {
    .adc_clock_mode = ADC_CLK_MODE_SYNC_HCLK_DIV_1,

    .adc_groups = ir_adc_groups,
    .adc_group_count = sizeof(ir_adc_groups) / sizeof(ir_adc_groups[0]),

    .emitters = ir_emitters,
    .emitter_count = sizeof(ir_emitters) / sizeof(ir_emitters[0]),

    .settling_time_ms = 1U,
    .acquisition_timeout_ms = 5U
};

static IR_Array_t ir_array = {0};

IR_Array_t *board_get_ir_array(void)
{
    return &ir_array;
}

const IR_Array_Config_t *board_get_ir_array_config(void)
{
    return &ir_array_cfg;
}

LED_t* board_get_status_led(void)
{
	return &status_led;
}

CONSOLE_t* board_get_console(void)
{
	return &console;
}
