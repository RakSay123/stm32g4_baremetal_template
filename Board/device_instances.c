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

/* TB6612FNG motor driver: channel A is the left motor, channel B the right.
 * Swapping IN1 and IN2 reverses a motor.
 */
static GPIO_Pin_t left_in1 = { .port = GPIOB, .pin = BOARD_LEFT_MOTOR_REVERSED ? 13 : 12 };
static GPIO_Pin_t left_in2 = { .port = GPIOB, .pin = BOARD_LEFT_MOTOR_REVERSED ? 12 : 13 };
static GPIO_Pin_t left_pwm_pin = { .port = GPIOA, .pin = 8 };

static GPIO_Pin_t right_in1 = { .port = GPIOB, .pin = BOARD_RIGHT_MOTOR_REVERSED ? 15 : 14 };
static GPIO_Pin_t right_in2 = { .port = GPIOB, .pin = BOARD_RIGHT_MOTOR_REVERSED ? 14 : 15 };
static GPIO_Pin_t right_pwm_pin = { .port = GPIOA, .pin = 11 };

static TIM_PWM_Config_t left_pwm = { .TIMx = TIM1, .channel = 1, .duty_cycle = 0, .pwm_mode = TIM_PWM1 };
static TIM_PWM_Config_t right_pwm = { .TIMx = TIM1, .channel = 4, .duty_cycle = 0, .pwm_mode = TIM_PWM1 };

static TB6612FNG_Channel_Config_t left_channel = { .in1 = &left_in1, .in2 = &left_in2, .pwm_pin = &left_pwm_pin, .pwm_af = GPIO_AF6, .pwm = &left_pwm };

static TB6612FNG_Channel_Config_t right_channel = { .in1 = &right_in1, .in2 = &right_in2, .pwm_pin = &right_pwm_pin, .pwm_af = GPIO_AF11, .pwm = &right_pwm };

/* STBY is wired to 3.3 V on this board, but the driver needs a pin to control.
 * PB10 is not connected to anything.
 */
static GPIO_Pin_t unused_stby_pin = { .port = GPIOB, .pin = 10 };

static TB6612FNG_t motor_driver_chip = { .stby = &unused_stby_pin, .channel_a = &left_channel, .channel_b = &right_channel };

static MOTOR_DRIVER_t motor_driver;

static GPIO_Pin_t motor_power_pin = { .port = GPIOB, .pin = 4 };

static TIM_ENCODER_Config_t left_encoder_cfg = { .TIMx = TIM2, .channel_a_port = GPIOA, .channel_a_pin = 0, .channel_a_AF = GPIO_AF1, .channel_b_port = GPIOA, .channel_b_pin = 1, .channel_b_AF = GPIO_AF1, .mode = TIM_ENCODER_MODE_TI1_TI2_EDGES, .channel_a_filter = TIM_ENCODER_FILTER_FCK_INT_N8, .channel_b_filter = TIM_ENCODER_FILTER_FCK_INT_N8, .channel_a_polarity = BOARD_LEFT_ENCODER_REVERSED ? TIM_ENCODER_POLARITY_INVERTED : TIM_ENCODER_POLARITY_NORMAL };

static TIM_ENCODER_Config_t right_encoder_cfg = { .TIMx = TIM3, .channel_a_port = GPIOA, .channel_a_pin = 6, .channel_a_AF = GPIO_AF2, .channel_b_port = GPIOA, .channel_b_pin = 7, .channel_b_AF = GPIO_AF2, .mode = TIM_ENCODER_MODE_TI1_TI2_EDGES, .channel_a_filter = TIM_ENCODER_FILTER_FCK_INT_N8, .channel_b_filter = TIM_ENCODER_FILTER_FCK_INT_N8, .channel_a_polarity = BOARD_RIGHT_ENCODER_REVERSED ? TIM_ENCODER_POLARITY_INVERTED : TIM_ENCODER_POLARITY_NORMAL };

static ROTARY_ENCODER_t left_encoder = { .encoder_cfg = &left_encoder_cfg, .radius_mm = BOARD_WHEEL_RADIUS_MM, .pulses_per_revolution = BOARD_ENCODER_PULSES_PER_REV, .stopped_sample_threshold = 3 };

static ROTARY_ENCODER_t right_encoder = { .encoder_cfg = &right_encoder_cfg, .radius_mm = BOARD_WHEEL_RADIUS_MM, .pulses_per_revolution = BOARD_ENCODER_PULSES_PER_REV, .stopped_sample_threshold = 3 };

static DC_MOTOR_t left_dc_motor = { .motor_driver = &motor_driver, .driver_channel = TB6612FNG_CHA };
static DC_MOTOR_t right_dc_motor = { .motor_driver = &motor_driver, .driver_channel = TB6612FNG_CHB };

static MOTOR_CONTROLLER_t left_motor = { .motor = &left_dc_motor, .encoder = &left_encoder };
static MOTOR_CONTROLLER_t right_motor = { .motor = &right_dc_motor, .encoder = &right_encoder };

static DUAL_MOTOR_CONTROLLER_t motors;

/* Wheel RPM limits: the feedforward table covers 29 to 475, and the right motor tops out near 438 */
static const DIFFERENTIAL_DRIVE_Config_t drive_cfg = { .track_width_mm = BOARD_TRACK_WIDTH_MM, .min_wheel_rpm = 30.0f, .max_wheel_rpm = 420.0f, .max_speed_mm_s = 300.0f, .max_accel_mm_s2 = 1000.0f, .max_turn_deg_s = 360.0f, .max_turn_accel_deg_s2 = 1800.0f, .distance_kp = 8.0f, .heading_kp = 8.0f, .distance_tolerance_mm = 1.0f, .heading_tolerance_deg = 1.0f, .max_following_error_mm = 25.0f };

static DIFFERENTIAL_DRIVE_t drive;

TB6612FNG_t *board_get_motor_driver_chip(void)
{
	return &motor_driver_chip;
}

MOTOR_DRIVER_t *board_get_motor_driver(void)
{
	return &motor_driver;
}

MOTOR_CONTROLLER_t *board_get_left_motor(void)
{
	return &left_motor;
}

MOTOR_CONTROLLER_t *board_get_right_motor(void)
{
	return &right_motor;
}

DUAL_MOTOR_CONTROLLER_t *board_get_motors(void)
{
	return &motors;
}

DIFFERENTIAL_DRIVE_t *board_get_drive(void)
{
	return &drive;
}

const DIFFERENTIAL_DRIVE_Config_t *board_get_drive_config(void)
{
	return &drive_cfg;
}

GPIO_Pin_t *board_get_motor_power_pin(void)
{
	return &motor_power_pin;
}
