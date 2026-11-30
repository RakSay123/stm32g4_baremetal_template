#include "characterization.h"
#include "device_instances.h"
#include "board_config.h"
#include "systick/systick.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* All state, measurement and motor timing belongs to the MCU. UART is serviced
 * cooperatively: formatting/enqueueing never waits for a wire transmission. */
#define CHAR_LINE_SIZE 160U
#define CHAR_HEARTBEAT_MS 1000U
#define CHAR_STOP_TIMEOUT_MS 5000U
#define CHAR_EXPERIMENT_TIMEOUT_MS 1800000U
#define CHAR_STOP_RPM 10.0f
#define CHAR_LATE_MS 5U

typedef enum { CHAR_IDLE, CHAR_STOPPING, CHAR_SETTLING, CHAR_SAMPLING, CHAR_FAULT } CHAR_State_t;
typedef struct {
    uint32_t motor, direction, minimum, maximum, step;
    uint32_t settle_ms, sample_ms, period_ms, stop_ms, max_rpm;
} CHAR_Config_t;

static CONSOLE_t *console;
static DUAL_MOTOR_CONTROLLER_t *dual;
static TB6612FNG_t *bridge;
static CHAR_Config_t cfg;
static CHAR_State_t state;
static bool ready, configured, finishing;
static uint32_t pwm_max, run_id, sequence, last_ping, last_sample, started_ms, state_ms;
static uint32_t pwm, leg, sample_count, stopped_samples;
static float mean_rpm, m2_rpm;
static char rx_line[CHAR_LINE_SIZE];
static uint32_t rx_length;
static bool discard_line;
static const char *pending_fault;
static uint32_t fault_id;

static bool active(void)
{
    return state == CHAR_STOPPING || state == CHAR_SETTLING || state == CHAR_SAMPLING;
}

static bool stop_both(void)
{
    /* Try every shutdown operation even if another one fails. Standby is the
     * independent, shared hardware shutdown; CCR is also cleared for rearming. */
    bool ok = dual_motor_controller_disable(dual) == DUAL_MOTOR_CONTROLLER_OK;
    if (dc_motor_set_speed(dual->left->motor, 0U) != DC_MOTOR_OK) ok = false;
    if (dc_motor_set_speed(dual->right->motor, 0U) != DC_MOTOR_OK) ok = false;
    if (tb6612fng_disable(bridge) != TB6612FNG_OK) ok = false;
    return ok;
}

static void fail(uint32_t id, const char *reason)
{
    (void)stop_both();
    state = CHAR_FAULT;
    configured = false;
    pending_fault = reason;
    fault_id = id;
}

static bool emit(const char *format, ...)
{
    char line[CHAR_LINE_SIZE];
    va_list args;
    va_start(args, format);
    int length = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (length < 0 || (size_t)length >= sizeof(line) || console_print(console, line) != CONSOLE_OK)
    {
        fail(run_id, "TX_OVERFLOW");
        return false;
    }
    return true;
}

static bool acknowledge(uint32_t id, const char *command)
{
    return emit("ACK,%lu,%s\n", (unsigned long)id, command);
}

static MOTOR_CONTROLLER_t *selected(void)
{
    return cfg.motor == 0U ? dual->left : dual->right;
}

static float logical_rpm(const MOTOR_CONTROLLER_t *controller)
{
    return controller->encoder_inverted ? -controller->encoder->rpm : controller->encoder->rpm;
}

static void begin_stop(uint32_t now_ms, bool final)
{
    if (!stop_both()) { fail(run_id, "ACTUATOR"); return; }
    state = CHAR_STOPPING;
    state_ms = now_ms;
    stopped_samples = 0U;
    finishing = final;
}

static void begin_drive(uint32_t now_ms, bool from_rest)
{
    DC_MOTOR_t *motor = selected()->motor;
    MOTOR_DRIVER_Direction_t direction = cfg.direction == 0U ? MOTOR_DRIVER_FORWARD : MOTOR_DRIVER_REVERSE;
    if (from_rest && (dc_motor_set_direction(motor, direction) != DC_MOTOR_OK ||
                      tb6612fng_enable(bridge) != TB6612FNG_OK))
    { fail(run_id, "ACTUATOR"); return; }
    if (dc_motor_set_speed(motor, (uint16_t)pwm) != DC_MOTOR_OK)
    { fail(run_id, "ACTUATOR"); return; }
    state = CHAR_SETTLING;
    state_ms = now_ms;
}

static bool valid_config(const CHAR_Config_t *c)
{
    if (c->motor > 1U || c->direction > 1U || c->minimum > 100U ||
        c->maximum > pwm_max || c->maximum < c->minimum || c->step == 0U ||
        c->step > pwm_max || (c->maximum - c->minimum) % c->step != 0U) return false;
    if (c->settle_ms < 500U || c->settle_ms > 10000U ||
        c->sample_ms < 2000U || c->sample_ms > 10000U ||
        c->period_ms < 20U || c->period_ms > 200U ||
        c->sample_ms % c->period_ms != 0U || c->sample_ms / c->period_ms < 20U ||
        c->stop_ms < 500U || c->stop_ms > CHAR_STOP_TIMEOUT_MS ||
        c->max_rpm < 50U || c->max_rpm > 3000U) return false;
    uint64_t points = (c->maximum - c->minimum) / c->step + 1ULL;
    uint64_t duration = points * (CHAR_STOP_TIMEOUT_MS + 2ULL * (c->settle_ms + c->sample_ms)) + CHAR_STOP_TIMEOUT_MS;
    if (duration > CHAR_EXPERIMENT_TIMEOUT_MS) return false;
    /* int16_t encoder delta must remain unambiguous at the permitted speed. */
    uint32_t cpr = dual->left->encoder->counts_per_revolution;
    if (dual->right->encoder->counts_per_revolution > cpr) cpr = dual->right->encoder->counts_per_revolution;
    return cpr != 0U && (uint64_t)cpr * c->max_rpm * (c->period_ms + CHAR_LATE_MS) < 32767ULL * 60000ULL;
}

static bool number(const char *token, uint32_t *value)
{
    uint32_t result = 0U;
    if (*token == '\0') return false;
    for (; *token != '\0'; ++token)
    {
        if (*token < '0' || *token > '9') return false;
        uint32_t digit = (uint32_t)(*token - '0');
        if (result > (UINT32_MAX - digit) / 10U) return false;
        result = result * 10U + digit;
    }
    *value = result;
    return true;
}

static void command(uint32_t now_ms)
{
    char *tokens[13];
    uint32_t count = 0U, values[11];
    char *token = strtok(rx_line, " ");
    while (token != NULL && count < 13U) { tokens[count++] = token; token = strtok(NULL, " "); }
    uint32_t id = 0U;
    if (token != NULL || count < 2U || !number(tokens[1], &id) || id == 0U || id > INT32_MAX)
    { fail(0U, "COMMAND"); return; }
    if (count == 2U && (strcmp(tokens[0], "STOP") == 0 || strcmp(tokens[0], "HELLO") == 0))
    {
        if (!stop_both()) { fail(id, "ACTUATOR"); return; }
        state = CHAR_IDLE;
        configured = false;
        pending_fault = NULL;
        last_ping = now_ms;
        if (!acknowledge(id, tokens[0])) return;
        if (strcmp(tokens[0], "HELLO") == 0)
            (void)emit("INFO,1,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u\n",
                (unsigned long)pwm_max, (unsigned long)dual->left->encoder->counts_per_revolution,
                (unsigned long)dual->right->encoder->counts_per_revolution,
                (unsigned long)bridge->channel_a->pwm->TIMx->PSC,
                (unsigned long)bridge->channel_a->pwm->TIMx->ARR, (unsigned long)BOARD_FCLK_HZ,
                dual->left->motor->direction_inverted ? 1U : 0U, dual->right->motor->direction_inverted ? 1U : 0U,
                dual->left->encoder_inverted ? 1U : 0U, dual->right->encoder_inverted ? 1U : 0U);
        return;
    }
    if (count == 2U && strcmp(tokens[0], "PING") == 0)
    { last_ping = now_ms; (void)acknowledge(id, "PING"); return; }
    if (count == 12U && strcmp(tokens[0], "CONFIG") == 0 && state == CHAR_IDLE)
    {
        for (uint32_t i = 1U; i < count; ++i)
            if (!number(tokens[i], &values[i - 1U])) { fail(id, "CONFIG"); return; }
        CHAR_Config_t candidate = { values[1], values[2], values[3], values[4], values[5],
                                    values[6], values[7], values[8], values[9], values[10] };
        if (!valid_config(&candidate)) { fail(id, "CONFIG"); return; }
        cfg = candidate;
        configured = true;
        (void)acknowledge(id, "CONFIG");
        return;
    }
    if (count == 2U && strcmp(tokens[0], "START") == 0 && state == CHAR_IDLE && configured)
    {
        /* No actuator command is issued unless the START ack was queued. */
        if (!acknowledge(id, "START")) return;
        run_id = id;
        sequence = 0U;
        pwm = cfg.minimum;
        leg = 0U;
        last_ping = now_ms;
        started_ms = now_ms;
        /* Synchronize the estimator without resetting the hardware counter. */
        MOTOR_CONTROLLER_t *controllers[] = { dual->left, dual->right };
        for (uint32_t i = 0U; i < 2U; ++i)
        {
            ROTARY_ENCODER_t *encoder = controllers[i]->encoder;
            if (rotary_encoder_update_distance(encoder) != ROTARY_ENCODER_OK)
            { fail(run_id, "ENCODER"); return; }
            encoder->previous_velocity_count = encoder->total_count;
            encoder->previous_update_ms = now_ms;
        }
        last_sample = now_ms;
        begin_stop(now_ms, false);
        return;
    }
    fail(id, "COMMAND_STATE");
}

static void receive(uint32_t now_ms)
{
    /* Bound parsing work per iteration; the main loop continuously drains RX. */
    for (uint32_t i = 0U; i < 32U; ++i)
    {
        char ch;
        CONSOLE_Status_t status = console_read_char(console, &ch);
        if (status == CONSOLE_NO_DATA) return;
        if (status != CONSOLE_OK) { fail(run_id, "UART"); return; }
        if (ch == '\n')
        {
            if (!discard_line) { rx_line[rx_length] = '\0'; command(now_ms); }
            rx_length = 0U;
            discard_line = false;
        }
        else if (ch != '\r' && !discard_line)
        {
            if (ch < 32 || ch > 126 || rx_length >= sizeof(rx_line) - 1U)
            { discard_line = true; rx_length = 0U; fail(run_id, "RX_OVERFLOW"); }
            else rx_line[rx_length++] = ch;
        }
    }
}

static void measure(uint32_t now_ms)
{
    uint32_t period = configured || active() ? cfg.period_ms : 100U;
    uint32_t elapsed = now_ms - last_sample;
    if (elapsed < period) return;
    if (active() && elapsed > period + CHAR_LATE_MS) { fail(run_id, "SAMPLE_DEADLINE"); return; }
    last_sample = now_ms;
    MOTOR_CONTROLLER_t *controllers[] = { dual->left, dual->right };
    for (uint32_t i = 0U; i < 2U; ++i)
    {
        if (rotary_encoder_update_distance(controllers[i]->encoder) != ROTARY_ENCODER_OK ||
            rotary_encoder_update_velocity(controllers[i]->encoder, now_ms) != ROTARY_ENCODER_OK)
        { fail(run_id, "ENCODER"); return; }
        float rpm = logical_rpm(controllers[i]);
        if (!isfinite(rpm) || (active() && fabsf(rpm) > (float)cfg.max_rpm))
        { fail(run_id, "RPM_LIMIT"); return; }
    }
    if (state == CHAR_STOPPING)
    {
        if (fabsf(logical_rpm(dual->left)) < CHAR_STOP_RPM && fabsf(logical_rpm(dual->right)) < CHAR_STOP_RPM)
            stopped_samples++;
        else stopped_samples = 0U;
        if (now_ms - state_ms >= cfg.stop_ms && stopped_samples >= 3U)
        {
            if (finishing)
            {
                state = CHAR_IDLE;
                configured = false;
                (void)emit("DONE,%lu\n", (unsigned long)run_id);
            }
            else begin_drive(now_ms, true);
        }
        return;
    }
    if (state != CHAR_SETTLING && state != CHAR_SAMPLING) return;
    float rpm = logical_rpm(selected());
    float aligned = cfg.direction == 0U ? rpm : -rpm;
    if (aligned < -CHAR_STOP_RPM) { fail(run_id, "WRONG_DIRECTION"); return; }
    if (state == CHAR_SETTLING)
    {
        if (now_ms - state_ms >= cfg.settle_ms)
        {
            state = CHAR_SAMPLING;
            sample_count = 0U;
            mean_rpm = 0.0f;
            m2_rpm = 0.0f;
        }
        return;
    }
    sample_count++;
    float difference = rpm - mean_rpm;
    mean_rpm += difference / (float)sample_count;
    m2_rpm += difference * (rpm - mean_rpm);
    if (!emit("DATA,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld\n",
        (unsigned long)run_id, (unsigned long)++sequence, (unsigned long)cfg.motor,
        (unsigned long)cfg.direction, (unsigned long)leg, (unsigned long)pwm,
        (unsigned long)now_ms, (unsigned long)elapsed, (long)lroundf(rpm * 1000.0f),
        (long)selected()->encoder->velocity_delta_count)) return;
    if (sample_count < cfg.sample_ms / cfg.period_ms) return;
    float std_rpm = sqrtf(fmaxf(0.0f, m2_rpm / (float)(sample_count - 1U)));
    if (!emit("POINT,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld\n",
        (unsigned long)run_id, (unsigned long)cfg.motor, (unsigned long)cfg.direction,
        (unsigned long)leg, (unsigned long)pwm, (unsigned long)sample_count,
        (long)lroundf(mean_rpm * 1000.0f), (long)lroundf(std_rpm * 1000.0f))) return;
    if (leg == 0U)
    {
        if (pwm < cfg.maximum) { pwm += cfg.step; begin_stop(now_ms, false); }
        else { leg = 1U; begin_drive(now_ms, false); }
    }
    else if (pwm > cfg.minimum) { pwm -= cfg.step; begin_drive(now_ms, false); }
    else begin_stop(now_ms, true);
}

void characterization_init(void)
{
    ready = false;
    console = board_get_console();
    dual = board_get_dual_motor_controller();
    bridge = board_get_tb6612fng();
    if (console == NULL || dual == NULL || dual->left == NULL || dual->right == NULL || bridge == NULL) return;
    state = CHAR_IDLE;
    configured = false;
    pending_fault = NULL;
    rx_length = 0U;
    discard_line = false;
    run_id = 0U;
    console->echo_enabled = false;
    pwm_max = bridge->channel_a->pwm->TIMx->ARR;
    if (bridge->channel_b->pwm->TIMx->ARR < pwm_max) pwm_max = bridge->channel_b->pwm->TIMx->ARR;
    last_sample = systick_get_ms();
    last_ping = last_sample;
    ready = true;
    if (pwm_max > UINT16_MAX || pwm_max == 0U || !stop_both()) fail(0U, "INITIALIZATION");
}

void characterization_update(uint32_t now_ms)
{
    if (!ready) return;
    /* A late heartbeat cannot revive an already-expired experiment. */
    if (active() && now_ms - last_ping >= CHAR_HEARTBEAT_MS) fail(run_id, "HEARTBEAT");
    if (active() && now_ms - started_ms >= CHAR_EXPERIMENT_TIMEOUT_MS) fail(run_id, "EXPERIMENT_TIMEOUT");
    if (state == CHAR_STOPPING && now_ms - state_ms > CHAR_STOP_TIMEOUT_MS) fail(run_id, "STOP_TIMEOUT");
    measure(now_ms);
    receive(now_ms);
    /* Fault reporting is retried without blocking if the TX queue was full. */
    if (pending_fault != NULL)
    {
        char line[64];
        int length = snprintf(line, sizeof(line), "ERR,%lu,%s\n", (unsigned long)fault_id, pending_fault);
        if (length > 0 && (size_t)length < sizeof(line) && console_print(console, line) == CONSOLE_OK) pending_fault = NULL;
    }
    if (console_process(console) != CONSOLE_OK) fail(run_id, "UART");
}
