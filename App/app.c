#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#include "app.h"
#include "app_config.h"
#include "device_instances.h"

#include "systick/systick.h"
#include "led/led.h"
#include "dc_motor/dc_motor.h"
#include "rotary_encoder/rotary_encoder.h"
#include "motor_controller/motor_controller.h"
#include "dual_motor_controller/dual_motor_controller.h"
#include "tb6612fng/tb6612fng.h"
#include "console/console.h"

/*
 * Only the App layer is changed for experimentation. All PID, motor-driver,
 * encoder, and dual-controller implementation files remain untouched.
 *
 * UART commands (CR or LF terminator):
 *   PWM LEFT|RIGHT FWD|REV <compare> <duration_ms>
 *   RUN LEFT|RIGHT <signed_rpm> <duration_ms>
 *   RUN BOTH <left_signed_rpm> <right_signed_rpm> <duration_ms>
 *   PID LEFT|RIGHT|BOTH <kp> <ki> <kd>
 *   FF  LEFT|RIGHT|BOTH ON|OFF
 *   STATUS | STOP | HELP
 *
 * Single-motor RUN and PWM retain the original five-column CSV protocol.
 * Dual RUN uses a separate nine-column CSV format.
 * Every experiment has an STM32-enforced deadline; Python STOP is best effort.
 * Motors never start on boot. Keep an independent power cutoff available.
 */

typedef enum { APP_IDLE, APP_RUNNING, APP_CLOSING } APP_State_t;
typedef enum { APP_PWM, APP_PID_SINGLE, APP_PID_BOTH } APP_Mode_t;
typedef enum { APP_LEFT = 0, APP_RIGHT = 1, APP_BOTH = 2 } APP_Motor_t;

static LED_t *led;
static DUAL_MOTOR_CONTROLLER_t *dual;
static TB6612FNG_t *bridge;
static CONSOLE_t *console;

static APP_State_t state = APP_IDLE;
static APP_Mode_t mode = APP_PWM;
static MOTOR_CONTROLLER_t *selected_controller;
static uint16_t commanded_pwm;
static uint32_t pwm_limit;
static bool ready;
static bool have_stopped;
static bool deferred_busy;
static const char *pending_end_reason;

static uint32_t previous_led_ms;
static uint32_t previous_sample_ms;
static uint32_t experiment_start_ms;
static uint32_t experiment_duration_ms = APP_EXPERIMENT_DURATION_MS;
static uint32_t previous_stop_ms;
static char rx_buffer[APP_COMMAND_BUFFER_SIZE];
static size_t rx_length;
static bool discard_line;

static MOTOR_CONTROLLER_t *get_controller(APP_Motor_t motor)
{
    return motor == APP_RIGHT ? dual->right : dual->left;
}

/* Clear PWM on BOTH channels, brake, and drop the shared TB6612FNG STBY pin.
 * Attempt every operation even after an earlier failure. Note that the current
 * tb6612fng_disable() always returns OK; it does not read back the GPIO pin.
 */
static bool stop_hardware(void)
{
    if (dual == NULL || bridge == NULL) return false;
    bool ok = true;
    if (dual_motor_controller_disable(dual) != DUAL_MOTOR_CONTROLLER_OK) ok = false;
    if (dc_motor_set_speed(dual->left->motor, 0U) != DC_MOTOR_OK) ok = false;
    if (dc_motor_set_speed(dual->right->motor, 0U) != DC_MOTOR_OK) ok = false;
    if (dc_motor_brake(dual->left->motor) != DC_MOTOR_OK) ok = false;
    if (dc_motor_brake(dual->right->motor) != DC_MOTOR_OK) ok = false;
    if (tb6612fng_disable(bridge) != TB6612FNG_OK) ok = false;
    return ok;
}

static void stop_experiment(const char *reason)
{
    bool stopped = stop_hardware();
    if (led != NULL) led_off(led);
    previous_stop_ms = systick_get_ms();
    have_stopped = true;
    if (state == APP_RUNNING) {
        state = APP_CLOSING;
        pending_end_reason = stopped ? reason : "ERROR STOP";
    }
}

static void flush_end_marker(void)
{
    if (state != APP_CLOSING || pending_end_reason == NULL) return;
    char line[64];
    int n = snprintf(line, sizeof(line), "END %s\r\n", pending_end_reason);
    if (n <= 0 || (size_t)n >= sizeof(line)) return;
    if (console_print(console, line) != CONSOLE_OK) return;
    pending_end_reason = NULL;
    state = APP_IDLE;
}

/* Small fixed-decimal writer: avoids enabling heavy float printf support. */
static bool append_float(char *line, size_t capacity, size_t *used, float f)
{
    if (!isfinite(f) || fabsf(f) > 100000.0f || *used >= capacity) return false;
    bool negative = f < 0.0f;
    uint32_t hundredths = (uint32_t)(fabsf(f) * 100.0f + 0.5f);
    int n = snprintf(line + *used, capacity - *used, "%s%lu.%02lu",
                     negative ? "-" : "", (unsigned long)(hundredths / 100U),
                     (unsigned long)(hundredths % 100U));
    if (n < 0 || (size_t)n >= capacity - *used) return false;
    *used += (size_t)n;
    return true;
}

static bool append_csv_float(char *line, size_t capacity, size_t *used, float value, bool last)
{
    if (!append_float(line, capacity, used, value) || *used + 3U >= capacity) return false;
    line[(*used)++] = last ? '\r' : ',';
    if (last) line[(*used)++] = '\n';
    line[*used] = '\0';
    return true;
}

static bool log_experiment(uint32_t now)
{
    char line[192];
    int n = snprintf(line, sizeof(line), "%lu,", (unsigned long)(now - experiment_start_ms));
    if (n < 0 || (size_t)n >= sizeof(line)) return false;
    size_t used = (size_t)n;

    if (mode == APP_PID_BOTH) {
        MOTOR_CONTROLLER_t *controllers[2] = { dual->left, dual->right };
        for (uint32_t i = 0U; i < 2U; ++i) {
            MOTOR_CONTROLLER_t *c = controllers[i];
            float fields[4] = { c->target_rpm, c->measured_rpm, c->error, c->control_output };
            for (uint32_t j = 0U; j < 4U; ++j)
                if (!append_csv_float(line, sizeof(line), &used, fields[j], i == 1U && j == 3U)) return false;
        }
    } else {
        float actual = (mode == APP_PWM)
            ? rotary_encoder_get_rpm(selected_controller->encoder)
            : selected_controller->measured_rpm;
        float target = (mode == APP_PWM) ? 0.0f : selected_controller->target_rpm;
        float output = (mode == APP_PWM) ? (float)commanded_pwm : selected_controller->control_output;
        float fields[4] = { target, actual, target - actual, output };
        for (uint32_t i = 0U; i < 4U; ++i)
            if (!append_csv_float(line, sizeof(line), &used, fields[i], i == 3U)) return false;
    }
    return console_print(console, line) == CONSOLE_OK;
}

static bool valid_measured(float rpm)
{
    return isfinite(rpm) && fabsf(rpm) <= APP_MAX_MEASURED_RPM;
}

static void update_motors(uint32_t now)
{
    uint32_t elapsed = now - previous_sample_ms;
    if (elapsed < APP_CONTROL_PERIOD_MS) return;
    previous_sample_ms = now;
    float dt = (float)elapsed / 1000.0f;

    if (mode == APP_PWM) {
        ROTARY_ENCODER_t *encoder = selected_controller->encoder;
        if (rotary_encoder_update_distance(encoder) != ROTARY_ENCODER_OK ||
            rotary_encoder_update_velocity(encoder, now) != ROTARY_ENCODER_OK) {
            stop_experiment("ERROR ENCODER");
            return;
        }
        /* Open loop: PID and both motor-controller update functions remain OFF. */
    } else if (mode == APP_PID_SINGLE) {
        if (motor_controller_update(selected_controller, now, dt) != MOTOR_CONTROLLER_OK) {
            stop_experiment("ERROR MOTOR");
            return;
        }
    } else {
        if (dual_motor_controller_update(dual, now, dt) != DUAL_MOTOR_CONTROLLER_OK) {
            stop_experiment("ERROR MOTOR");
            return;
        }
    }

    float left_rpm = rotary_encoder_get_rpm(dual->left->encoder);
    float right_rpm = rotary_encoder_get_rpm(dual->right->encoder);
    if ((mode == APP_PID_BOTH && (!valid_measured(left_rpm) || !valid_measured(right_rpm))) ||
        (mode != APP_PID_BOTH && !valid_measured(rotary_encoder_get_rpm(selected_controller->encoder)))) {
        stop_experiment("ERROR RPM_LIMIT");
        return;
    }

    if (!log_experiment(now)) stop_experiment("ERROR LOG");
}

static bool parse_uint(const char *text, uint32_t *out)
{
    if (text == NULL || *text == '\0' || *text == '+' || *text == '-' || out == NULL) return false;
    char *end;
    unsigned long number = strtoul(text, &end, 10);
    if (end == text || *end != '\0' || number > UINT32_MAX) return false;
    *out = (uint32_t)number;
    return true;
}

static bool parse_float(const char *text, float *out)
{
    if (text == NULL || out == NULL) return false;
    char *end;
    float number = strtof(text, &end);
    if (end == text || *end != '\0' || !isfinite(number)) return false;
    *out = number;
    return true;
}

static bool parse_motor(const char *text, APP_Motor_t *out)
{
    if (text == NULL || out == NULL) return false;
    if (strcmp(text, "LEFT") == 0) *out = APP_LEFT;
    else if (strcmp(text, "RIGHT") == 0) *out = APP_RIGHT;
    else if (strcmp(text, "BOTH") == 0) *out = APP_BOTH;
    else return false;
    return true;
}

static bool valid_target(float rpm, bool allow_zero)
{
    float magnitude = fabsf(rpm);
    return isfinite(rpm) && magnitude <= APP_MAX_TARGET_RPM &&
           ((allow_zero && magnitude == 0.0f) || magnitude >= APP_MIN_TARGET_RPM);
}

static bool valid_duration(uint32_t ms)
{
    return ms >= APP_MIN_EXPERIMENT_MS && ms <= APP_MAX_EXPERIMENT_MS;
}

static bool start_common(APP_Mode_t new_mode, APP_Motor_t motor, uint32_t duration)
{
    uint32_t now = systick_get_ms();
    if (have_stopped && now - previous_stop_ms < APP_RESTART_COOLDOWN_MS) {
        (void)console_println(console, "ERR COOLDOWN");
        return false;
    }
    if (!stop_hardware() ||
        pid_reset(&dual->left->pid) != PID_OK ||
        pid_reset(&dual->right->pid) != PID_OK ||
        rotary_encoder_set_count_zero(dual->left->encoder) != ROTARY_ENCODER_OK ||
        rotary_encoder_set_count_zero(dual->right->encoder) != ROTARY_ENCODER_OK) {
        (void)stop_hardware();
        (void)console_println(console, "ERR START");
        return false;
    }
    mode = new_mode;
    selected_controller = motor == APP_RIGHT ? dual->right : dual->left;
    experiment_start_ms = now;
    previous_sample_ms = now;
    previous_led_ms = now;
    experiment_duration_ms = duration;
    dual->left->encoder->previous_update_ms = now;
    dual->right->encoder->previous_update_ms = now;
    deferred_busy = false;
    return true;
}

/* Queue header before energizing motors. If UART is unavailable, nothing moves. */
static bool announce_start(const char *ack, bool both)
{
    if (console_println(console, ack) != CONSOLE_OK ||
        console_println(console, "BEGIN") != CONSOLE_OK ||
        console_println(console, both
            ? "time_ms,left_target_rpm,left_measured_rpm,left_error,left_pwm,right_target_rpm,right_measured_rpm,right_error,right_pwm"
            : "time_ms,target_rpm,measured_rpm,error,pwm") != CONSOLE_OK) {
        (void)stop_hardware();
        (void)console_println(console, "ERR UART_TX");
        return false;
    }
    return true;
}

static void start_pwm(APP_Motor_t motor, bool reverse, uint16_t pwm, uint32_t duration)
{
    if (!start_common(APP_PWM, motor, duration)) return;
    commanded_pwm = pwm;
    if (!announce_start("OK PWM", false)) return;
    state = APP_RUNNING;
    MOTOR_DRIVER_Direction_t direction = reverse ? MOTOR_DRIVER_REVERSE : MOTOR_DRIVER_FORWARD;
    if (dc_motor_set_direction(selected_controller->motor, direction) != DC_MOTOR_OK ||
        tb6612fng_enable(bridge) != TB6612FNG_OK ||
        dc_motor_set_speed(selected_controller->motor, pwm) != DC_MOTOR_OK)
        stop_experiment("ERROR MOTOR");
}

static void start_run(APP_Motor_t motor, float left_rpm, float right_rpm, uint32_t duration)
{
    APP_Mode_t new_mode = motor == APP_BOTH ? APP_PID_BOTH : APP_PID_SINGLE;
    if (!start_common(new_mode, motor, duration)) return;

    if (motor_controller_set_rpm(dual->left, left_rpm) != MOTOR_CONTROLLER_OK ||
        motor_controller_set_rpm(dual->right, right_rpm) != MOTOR_CONTROLLER_OK) {
        (void)stop_hardware();
        (void)console_println(console, "ERR START");
        return;
    }
    if (!announce_start("OK RUN", motor == APP_BOTH)) return;

    state = APP_RUNNING;
    bool ok = tb6612fng_enable(bridge) == TB6612FNG_OK;
    if (ok && motor == APP_BOTH)
        ok = dual_motor_controller_enable(dual) == DUAL_MOTOR_CONTROLLER_OK;
    else if (ok)
        ok = motor_controller_enable(selected_controller) == MOTOR_CONTROLLER_OK;
    if (!ok) stop_experiment("ERROR MOTOR");
}

static void print_status(void)
{
    if (console_println(console, "STATUS IDLE") != CONSOLE_OK) return;
    MOTOR_CONTROLLER_t *c[2] = { dual->left, dual->right };
    for (uint32_t i = 0U; i < 2U; ++i) {
        console_print(console, i == 0U ? "LEFT PID " : "RIGHT PID ");
        console_print_float(console, c[i]->pid.kp, 4U);
        console_print(console, " ");
        console_print_float(console, c[i]->pid.ki, 4U);
        console_print(console, " ");
        console_print_float(console, c[i]->pid.kd, 4U);
        console_println(console, c[i]->feedforward_enabled ? " FF ON" : " FF OFF");
    }
}

static void print_help(void)
{
    console_println(console, "COMMANDS:");
    console_println(console, "  PWM LEFT|RIGHT FWD|REV <pwm> <ms>");
    console_println(console, "  RUN LEFT|RIGHT <signed_rpm> <ms>");
    console_println(console, "  RUN BOTH <left_rpm> <right_rpm> <ms>");
    console_println(console, "  PID LEFT|RIGHT|BOTH <kp> <ki> <kd>");
    console_println(console, "  FF LEFT|RIGHT|BOTH ON|OFF");
    console_println(console, "  STATUS | STOP | HELP");
}

static void handle_command(char *line)
{
    char *cmd = strtok(line, " \t");
    if (cmd == NULL) return;
    if (state != APP_IDLE) {
        if (state == APP_RUNNING && strcmp(cmd, "STOP") == 0 && strtok(NULL, " \t") == NULL)
            stop_experiment("STOP");
        else deferred_busy = true;
        return;
    }
    if (strcmp(cmd, "STOP") == 0 && strtok(NULL, " \t") == NULL) {
        bool ok = stop_hardware();
        (void)console_println(console, ok ? "OK STOP IDLE" : "ERR STOP");
        return;
    }
    if (strcmp(cmd, "HELP") == 0 && strtok(NULL, " \t") == NULL) { print_help(); return; }
    if (strcmp(cmd, "STATUS") == 0 && strtok(NULL, " \t") == NULL) { print_status(); return; }

    APP_Motor_t motor;
    char *which = strtok(NULL, " \t");
    if (!parse_motor(which, &motor)) {
        (void)console_println(console, "ERR MOTOR (LEFT, RIGHT, or BOTH required)");
        return;
    }

    if (strcmp(cmd, "PWM") == 0) {
        char *direction = strtok(NULL, " \t");
        char *pwm_text = strtok(NULL, " \t");
        char *ms_text = strtok(NULL, " \t");
        uint32_t pwm, duration;
        if (motor == APP_BOTH || direction == NULL ||
            (strcmp(direction, "FWD") != 0 && strcmp(direction, "REV") != 0) ||
            !parse_uint(pwm_text, &pwm) || !parse_uint(ms_text, &duration) ||
            strtok(NULL, " \t") != NULL || pwm > pwm_limit || !valid_duration(duration)) {
            (void)console_println(console, "ERR PWM: expected PWM LEFT|RIGHT FWD|REV <pwm> <ms>");
            return;
        }
        start_pwm(motor, strcmp(direction, "REV") == 0, (uint16_t)pwm, duration);
        return;
    }

    if (strcmp(cmd, "RUN") == 0) {
        char *rpm_text = strtok(NULL, " \t");
        char *second = strtok(NULL, " \t");
        char *third = motor == APP_BOTH ? strtok(NULL, " \t") : NULL;
        float left = 0.0f, right = 0.0f, rpm;
        uint32_t duration;
        if (!parse_float(rpm_text, &rpm) || !parse_uint(motor == APP_BOTH ? third : second, &duration) ||
            strtok(NULL, " \t") != NULL || !valid_duration(duration)) {
            (void)console_println(console, "ERR RUN: check motor, RPM, and duration");
            return;
        }
        if (motor == APP_BOTH) {
            if (!parse_float(second, &right) || !valid_target(rpm, true) ||
                !valid_target(right, true) || (rpm == 0.0f && right == 0.0f)) {
                (void)console_println(console, "ERR RUN: invalid left/right target");
                return;
            }
            left = rpm;
        } else if (valid_target(rpm, false)) {
            if (motor == APP_LEFT) left = rpm;
            else right = rpm;
        } else {
            (void)console_println(console, "ERR RUN: invalid target RPM");
            return;
        }
        start_run(motor, left, right, duration);
        return;
    }

    if (strcmp(cmd, "PID") == 0) {
        char *p = strtok(NULL, " \t"), *i = strtok(NULL, " \t"), *d = strtok(NULL, " \t");
        float kp, ki, kd;
        if (!parse_float(p, &kp) || !parse_float(i, &ki) || !parse_float(d, &kd) ||
            strtok(NULL, " \t") != NULL || kp < 0.0f || kp > APP_MAX_KP ||
            ki < 0.0f || ki > APP_MAX_KI || kd < 0.0f || kd > APP_MAX_KD) {
            (void)console_println(console, "ERR PID: expected PID LEFT|RIGHT|BOTH <kp> <ki> <kd>");
            return;
        }
        MOTOR_CONTROLLER_t *first = get_controller(motor);
        MOTOR_CONTROLLER_t *second = motor == APP_BOTH ? dual->right : NULL;
        first->pid.kp = kp; first->pid.ki = ki; first->pid.kd = kd;
        if (second != NULL) { second->pid.kp = kp; second->pid.ki = ki; second->pid.kd = kd; }
        if (pid_reset(&first->pid) != PID_OK ||
            (second != NULL && pid_reset(&second->pid) != PID_OK))
            (void)console_println(console, "ERR PID");
        else (void)console_println(console, "OK PID");
        return;
    }

    if (strcmp(cmd, "FF") == 0) {
        char *flag = strtok(NULL, " \t");
        if (flag == NULL || (strcmp(flag, "ON") != 0 && strcmp(flag, "OFF") != 0) ||
            strtok(NULL, " \t") != NULL) {
            (void)console_println(console, "ERR FF: expected FF LEFT|RIGHT|BOTH ON|OFF");
            return;
        }
        bool enable = strcmp(flag, "ON") == 0;
        MOTOR_CONTROLLER_t *first = get_controller(motor);
        MOTOR_CONTROLLER_t *second = motor == APP_BOTH ? dual->right : NULL;
        if (motor_controller_set_feedforward(first, enable) != MOTOR_CONTROLLER_OK ||
            (second != NULL && motor_controller_set_feedforward(second, enable) != MOTOR_CONTROLLER_OK))
            (void)console_println(console, "ERR FF: outside existing LUT range");
        else (void)console_println(console, enable ? "OK FF ON" : "OK FF OFF");
        return;
    }
    (void)console_println(console, "ERR UNKNOWN_COMMAND (try HELP)");
}

static void process_rx(void)
{
    for (uint32_t i = 0U; i < APP_RX_BYTES_PER_UPDATE; ++i) {
        char ch;
        CONSOLE_Status_t result = console_read_char(console, &ch);
        if (result == CONSOLE_NO_DATA) return;
        if (result != CONSOLE_OK) {
            if (state == APP_RUNNING) stop_experiment("ERROR UART_RX");
            rx_length = 0U;
            discard_line = false;
            return;
        }
        if (ch == '\r' || ch == '\n') {
            if (discard_line) {
                if (state == APP_RUNNING) stop_experiment("ERROR COMMAND");
                else (void)console_println(console, "ERR LINE_TOO_LONG");
            } else if (rx_length != 0U) {
                rx_buffer[rx_length] = '\0';
                handle_command(rx_buffer);
            }
            rx_length = 0U;
            discard_line = false;
        } else if (ch == '\b' || (uint8_t)ch == 127U) {
            if (!discard_line && rx_length != 0U) --rx_length;
        } else if ((uint8_t)ch >= 32U && (uint8_t)ch <= 126U) {
            if (!discard_line) {
                if (rx_length + 1U < sizeof(rx_buffer)) rx_buffer[rx_length++] = ch;
                else { rx_length = 0U; discard_line = true; }
            }
        }
    }
}

void app_init(void)
{
    ready = false;
    state = APP_IDLE;
    led = board_get_status_led();
    dual = board_get_dual_motor_controller();
    bridge = board_get_tb6612fng();
    console = board_get_console();
    if (led == NULL || dual == NULL || dual->left == NULL || dual->right == NULL ||
        bridge == NULL || console == NULL || dual->left->motor == NULL || dual->right->motor == NULL ||
        dual->left->encoder == NULL || dual->right->encoder == NULL) return;
    if (bridge->channel_a == NULL || bridge->channel_b == NULL ||
        bridge->channel_a->pwm == NULL || bridge->channel_b->pwm == NULL ||
        bridge->channel_a->pwm->TIMx == NULL || bridge->channel_b->pwm->TIMx == NULL) return;
    pwm_limit = APP_MAX_PWM;
    if (bridge->channel_a->pwm->TIMx->ARR < pwm_limit) pwm_limit = bridge->channel_a->pwm->TIMx->ARR;
    if (bridge->channel_b->pwm->TIMx->ARR < pwm_limit) pwm_limit = bridge->channel_b->pwm->TIMx->ARR;
    if (pwm_limit == 0U) return;
    led_off(led);
    /* No motion is permitted until a valid host command explicitly starts it. */
    if (!stop_hardware()) return;
    console_set_echo(console, false);
    previous_led_ms = systick_get_ms();
    ready = true;
    (void)console_println(console, "READY DUAL_MOTOR_CONSOLE");
    (void)console_println(console, "Type HELP for commands");
}

void app_update(void)
{
    if (!ready) return;
    uint32_t now = systick_get_ms();
    /* Deadline first: the serial host must never be required to stop a run. */
    if (state == APP_RUNNING && now - experiment_start_ms >= experiment_duration_ms)
        stop_experiment("DONE");

    process_rx();
    now = systick_get_ms();
    if (state == APP_RUNNING) {
        if (now - experiment_start_ms >= experiment_duration_ms)
            stop_experiment("DONE");
        else {
            if (now - previous_led_ms >= APP_STATUS_LED_PERIOD_MS) {
                previous_led_ms = now;
                led_toggle(led);
            }
            update_motors(now);
        }
    }
    flush_end_marker();
    if (state == APP_IDLE && deferred_busy &&
        console_println(console, "ERR BUSY (command ignored during RUN)") == CONSOLE_OK)
        deferred_busy = false;

    for (uint32_t i = 0U; i < APP_TX_SERVICE_CALLS; ++i)
        if (console_process(console) != CONSOLE_OK && state == APP_RUNNING) {
            stop_experiment("ERROR UART_TX");
            break;
        }
}
