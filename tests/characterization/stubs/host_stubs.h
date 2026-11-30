#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Only the board boundary is mocked. The application state machine is compiled
 * directly from App/characterization.c by run_native_tests.py. */
typedef struct { uint32_t ARR, PSC, CNT; } TIM_TypeDef;
typedef struct { uint32_t unused; } USART_TypeDef;
typedef struct { TIM_TypeDef *TIMx; } TIM_ENCODER_Config_t;
typedef struct { TIM_TypeDef *TIMx; uint8_t channel; } TIM_PWM_Config_t;
typedef struct {
    TIM_ENCODER_Config_t *encoder_cfg;
    uint32_t counts_per_revolution;
    int32_t total_count, previous_velocity_count, velocity_delta_count;
    int16_t delta_count;
    uint32_t previous_update_ms, sample_period_ms;
    float rpm;
} ROTARY_ENCODER_t;
typedef enum { ROTARY_ENCODER_OK, ROTARY_ENCODER_ERR } ROTARY_ENCODER_Status_t;
typedef enum { MOTOR_DRIVER_FORWARD, MOTOR_DRIVER_REVERSE } MOTOR_DRIVER_Direction_t;
typedef struct { uint8_t driver_channel; bool direction_inverted; } DC_MOTOR_t;
typedef enum { DC_MOTOR_OK, DC_MOTOR_ERR } DC_MOTOR_Status_t;
typedef struct { float integral; } PID_t;
typedef struct {
    DC_MOTOR_t *motor;
    ROTARY_ENCODER_t *encoder;
    PID_t pid;
    bool enabled, feedforward_enabled, encoder_inverted;
    float target_rpm, measured_rpm, control_output, feedforward_output;
} MOTOR_CONTROLLER_t;
typedef enum { MOTOR_CONTROLLER_OK, MOTOR_CONTROLLER_ERR } MOTOR_CONTROLLER_Status_t;
typedef struct { MOTOR_CONTROLLER_t *left, *right; bool enabled; } DUAL_MOTOR_CONTROLLER_t;
typedef enum { DUAL_MOTOR_CONTROLLER_OK, DUAL_MOTOR_CONTROLLER_ERR } DUAL_MOTOR_CONTROLLER_Status_t;
typedef struct { TIM_PWM_Config_t *pwm; } TB6612FNG_Channel_Config_t;
typedef struct { TB6612FNG_Channel_Config_t *channel_a, *channel_b; } TB6612FNG_t;
typedef enum { TB6612FNG_OK, TB6612FNG_INIT_ERR, TB6612FNG_ERR } TB6612FNG_Status_t;
typedef struct {
    USART_TypeDef *USARTx;
    uint32_t peripheral_clock_hz, baud_rate;
} UART_Config_t;
typedef struct { const UART_Config_t *uart_cfg; bool echo_enabled; } CONSOLE_t;
typedef enum {
    CONSOLE_OK, CONSOLE_ERROR_NULL, CONSOLE_ERROR_INVALID_CONFIG,
    CONSOLE_ERROR_INVALID_UART, CONSOLE_ERROR_INVALID_GPIO,
    CONSOLE_NO_DATA, CONSOLE_ERROR_UART
} CONSOLE_Status_t;
typedef enum {
    UART_OK, UART_ERROR_NULL, UART_ERROR_INVALID_INSTANCE,
    UART_ERROR_INVALID_CONFIG, UART_ERROR_TIMEOUT, UART_ERROR_HARDWARE,
    UART_ERROR_BUFFER_FULL, UART_NO_DATA
} UART_Status_t;
typedef enum { PID_OK, PID_ERR } PID_Status_t;

DC_MOTOR_t *board_get_left_motor(void);
DC_MOTOR_t *board_get_right_motor(void);
ROTARY_ENCODER_t *board_get_left_motor_encoder(void);
ROTARY_ENCODER_t *board_get_right_motor_encoder(void);
MOTOR_CONTROLLER_t *board_get_left_motor_controller(void);
MOTOR_CONTROLLER_t *board_get_right_motor_controller(void);
DUAL_MOTOR_CONTROLLER_t *board_get_dual_motor_controller(void);
TB6612FNG_t *board_get_tb6612fng(void);
CONSOLE_t *board_get_console(void);
uint32_t systick_get_ms(void);
CONSOLE_Status_t console_set_echo(CONSOLE_t *, bool);
CONSOLE_Status_t console_read_char(CONSOLE_t *, char *);
CONSOLE_Status_t console_print(CONSOLE_t *, const char *);
CONSOLE_Status_t console_println(CONSOLE_t *, const char *);
CONSOLE_Status_t console_process(CONSOLE_t *);
UART_Status_t uart_read_byte(USART_TypeDef *, uint8_t *);
UART_Status_t uart_write_string(USART_TypeDef *, const char *);
UART_Status_t uart_write_buffer(USART_TypeDef *, const uint8_t *, size_t);
UART_Status_t uart_process_tx(USART_TypeDef *);
ROTARY_ENCODER_Status_t rotary_encoder_update_distance(ROTARY_ENCODER_t *);
ROTARY_ENCODER_Status_t rotary_encoder_update_velocity(ROTARY_ENCODER_t *, uint32_t);
ROTARY_ENCODER_Status_t rotary_encoder_set_count_zero(ROTARY_ENCODER_t *);
float rotary_encoder_get_rpm(ROTARY_ENCODER_t *);
DC_MOTOR_Status_t dc_motor_set_speed(DC_MOTOR_t *, uint16_t);
DC_MOTOR_Status_t dc_motor_set_direction(DC_MOTOR_t *, MOTOR_DRIVER_Direction_t);
DC_MOTOR_Status_t dc_motor_set_speed_and_direction(DC_MOTOR_t *, MOTOR_DRIVER_Direction_t, uint16_t);
DC_MOTOR_Status_t dc_motor_brake(DC_MOTOR_t *);
MOTOR_CONTROLLER_Status_t motor_controller_disable(MOTOR_CONTROLLER_t *);
DUAL_MOTOR_CONTROLLER_Status_t dual_motor_controller_disable(DUAL_MOTOR_CONTROLLER_t *);
TB6612FNG_Status_t tb6612fng_enable(TB6612FNG_t *);
TB6612FNG_Status_t tb6612fng_disable(TB6612FNG_t *);
PID_Status_t pid_reset(PID_t *);
