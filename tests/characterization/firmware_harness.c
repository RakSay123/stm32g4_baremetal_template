/* Native tests of the real firmware experiment state machine, with the board
 * boundary replaced by deterministic motors, encoders and serial queues. */
#include "host_stubs.h"
#include "characterization.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t tick_ms;
static TIM_TypeDef timers[3];
static TIM_PWM_Config_t pwm_cfg[2];
static TIM_ENCODER_Config_t enc_cfg[2];
static ROTARY_ENCODER_t encoders[2];
static DC_MOTOR_t motors[2];
static MOTOR_CONTROLLER_t controllers[2];
static DUAL_MOTOR_CONTROLLER_t dual;
static TB6612FNG_Channel_Config_t channels[2];
static TB6612FNG_t bridge;
static USART_TypeDef usart;
static UART_Config_t uart;
static CONSOLE_t console;
static uint16_t pwm[2];
static MOTOR_DRIVER_Direction_t direction[2];
static uint32_t distance_tick[2];
static unsigned velocity_calls[2], brake_calls[2], movement_calls;
static bool standby, tx_fail, rx_fail, encoder_fail, actuator_fail;
static bool wrong_direction, overspeed, nonfinite, forced_movement;
static bool concurrent_drive, changed_direction_under_pwm;
static char rx[4096], tx[2000000];
static size_t rx_pos, rx_len, tx_len;

static int index_of_motor(DC_MOTOR_t *m) { return m == &motors[1]; }
static int index_of_encoder(ROTARY_ENCODER_t *e) { return e == &encoders[1]; }

DC_MOTOR_t *board_get_left_motor(void) { return &motors[0]; }
DC_MOTOR_t *board_get_right_motor(void) { return &motors[1]; }
ROTARY_ENCODER_t *board_get_left_motor_encoder(void) { return &encoders[0]; }
ROTARY_ENCODER_t *board_get_right_motor_encoder(void) { return &encoders[1]; }
MOTOR_CONTROLLER_t *board_get_left_motor_controller(void) { return &controllers[0]; }
MOTOR_CONTROLLER_t *board_get_right_motor_controller(void) { return &controllers[1]; }
DUAL_MOTOR_CONTROLLER_t *board_get_dual_motor_controller(void) { return &dual; }
TB6612FNG_t *board_get_tb6612fng(void) { return &bridge; }
CONSOLE_t *board_get_console(void) { return &console; }
uint32_t systick_get_ms(void) { return tick_ms; }

CONSOLE_Status_t console_set_echo(CONSOLE_t *c, bool echo) { c->echo_enabled = echo; return CONSOLE_OK; }
CONSOLE_Status_t console_read_char(CONSOLE_t *c, char *ch)
{
    (void)c;
    if (rx_fail) { rx_fail = false; return CONSOLE_ERROR_UART; }
    if (rx_pos == rx_len) return CONSOLE_NO_DATA;
    *ch = rx[rx_pos++];
    return CONSOLE_OK;
}
CONSOLE_Status_t console_print(CONSOLE_t *c, const char *text)
{
    (void)c;
    if (tx_fail) return CONSOLE_ERROR_UART;
    size_t length = strlen(text);
    assert(tx_len + length + 1 < sizeof(tx));
    memcpy(tx + tx_len, text, length + 1);
    tx_len += length;
    return CONSOLE_OK;
}
CONSOLE_Status_t console_println(CONSOLE_t *c, const char *text)
{
    if (console_print(c, text) != CONSOLE_OK) return CONSOLE_ERROR_UART;
    return console_print(c, "\r\n");
}
CONSOLE_Status_t console_process(CONSOLE_t *c) { (void)c; return CONSOLE_OK; }
UART_Status_t uart_read_byte(USART_TypeDef *u, uint8_t *byte)
{
    (void)u;
    CONSOLE_Status_t s = console_read_char(&console, (char *)byte);
    return s == CONSOLE_OK ? UART_OK : s == CONSOLE_NO_DATA ? UART_NO_DATA : UART_ERROR_HARDWARE;
}
UART_Status_t uart_write_string(USART_TypeDef *u, const char *text)
{ (void)u; return console_print(&console, text) == CONSOLE_OK ? UART_OK : UART_ERROR_BUFFER_FULL; }
UART_Status_t uart_write_buffer(USART_TypeDef *u, const uint8_t *data, size_t len)
{
    (void)u;
    if (tx_fail) return UART_ERROR_BUFFER_FULL;
    assert(tx_len + len + 1 < sizeof(tx));
    memcpy(tx + tx_len, data, len); tx_len += len; tx[tx_len] = '\0';
    return UART_OK;
}
UART_Status_t uart_process_tx(USART_TypeDef *u) { (void)u; return UART_OK; }

ROTARY_ENCODER_Status_t rotary_encoder_update_distance(ROTARY_ENCODER_t *e)
{
    if (encoder_fail) return ROTARY_ENCODER_ERR;
    int i = index_of_encoder(e);
    float rpm = standby ? (float)pwm[i] * 2.0f : 0.0f;
    if (direction[i] == MOTOR_DRIVER_REVERSE) rpm = -rpm;
    if (wrong_direction) rpm = -rpm;
    if (overspeed && pwm[i]) rpm = 3500.0f;
    if (forced_movement) rpm = 50.0f;
    uint32_t dt = tick_ms - distance_tick[i];
    e->delta_count = (int16_t)lroundf(rpm * (float)e->counts_per_revolution * (float)dt / 60000.0f);
    e->total_count += e->delta_count;
    distance_tick[i] = tick_ms;
    return ROTARY_ENCODER_OK;
}
ROTARY_ENCODER_Status_t rotary_encoder_update_velocity(ROTARY_ENCODER_t *e, uint32_t now)
{
    if (encoder_fail) return ROTARY_ENCODER_ERR;
    velocity_calls[index_of_encoder(e)]++;
    e->sample_period_ms = now - e->previous_update_ms;
    e->previous_update_ms = now;
    e->velocity_delta_count = e->total_count - e->previous_velocity_count;
    e->previous_velocity_count = e->total_count;
    if (e->sample_period_ms) e->rpm = (float)e->velocity_delta_count * 60000.0f /
        ((float)e->sample_period_ms * (float)e->counts_per_revolution);
    if (nonfinite && pwm[index_of_encoder(e)]) e->rpm = NAN;
    return ROTARY_ENCODER_OK;
}
ROTARY_ENCODER_Status_t rotary_encoder_set_count_zero(ROTARY_ENCODER_t *e)
{ e->total_count = e->previous_velocity_count = 0; e->rpm = 0; return ROTARY_ENCODER_OK; }
float rotary_encoder_get_rpm(ROTARY_ENCODER_t *e) { return e->rpm; }
DC_MOTOR_Status_t dc_motor_set_speed(DC_MOTOR_t *m, uint16_t value)
{
    int i = index_of_motor(m);
    if (actuator_fail) return DC_MOTOR_ERR;
    assert(value <= 999);
    pwm[i] = value;
    if (value) movement_calls++;
    if (pwm[0] && pwm[1]) concurrent_drive = true;
    return DC_MOTOR_OK;
}
DC_MOTOR_Status_t dc_motor_set_direction(DC_MOTOR_t *m, MOTOR_DRIVER_Direction_t d)
{
    int i = index_of_motor(m);
    if (actuator_fail) return DC_MOTOR_ERR;
    if (pwm[i] && direction[i] != d) changed_direction_under_pwm = true;
    direction[i] = d;
    return DC_MOTOR_OK;
}
DC_MOTOR_Status_t dc_motor_set_speed_and_direction(DC_MOTOR_t *m, MOTOR_DRIVER_Direction_t d, uint16_t value)
{ if (dc_motor_set_direction(m, d) != DC_MOTOR_OK) return DC_MOTOR_ERR; return dc_motor_set_speed(m, value); }
DC_MOTOR_Status_t dc_motor_brake(DC_MOTOR_t *m)
{ brake_calls[index_of_motor(m)]++; return actuator_fail ? DC_MOTOR_ERR : DC_MOTOR_OK; }
MOTOR_CONTROLLER_Status_t motor_controller_disable(MOTOR_CONTROLLER_t *c)
{ c->enabled = false; return dc_motor_brake(c->motor) == DC_MOTOR_OK ? MOTOR_CONTROLLER_OK : MOTOR_CONTROLLER_ERR; }
DUAL_MOTOR_CONTROLLER_Status_t dual_motor_controller_disable(DUAL_MOTOR_CONTROLLER_t *d)
{
    d->enabled = false;
    MOTOR_CONTROLLER_Status_t a = motor_controller_disable(d->left), b = motor_controller_disable(d->right);
    return a == MOTOR_CONTROLLER_OK && b == MOTOR_CONTROLLER_OK ? DUAL_MOTOR_CONTROLLER_OK : DUAL_MOTOR_CONTROLLER_ERR;
}
TB6612FNG_Status_t tb6612fng_enable(TB6612FNG_t *b) { (void)b; standby = true; return TB6612FNG_OK; }
TB6612FNG_Status_t tb6612fng_disable(TB6612FNG_t *b) { (void)b; standby = false; return TB6612FNG_OK; }
PID_Status_t pid_reset(PID_t *p) { p->integral = 0; return PID_OK; }

static void reset(void)
{
    memset(encoders, 0, sizeof(encoders)); memset(controllers, 0, sizeof(controllers));
    memset(pwm, 0, sizeof(pwm)); memset(distance_tick, 0, sizeof(distance_tick));
    memset(velocity_calls, 0, sizeof(velocity_calls)); memset(brake_calls, 0, sizeof(brake_calls));
    tick_ms = 123456; /* Verifies that initial velocity epoch is not zero. */
    distance_tick[0] = distance_tick[1] = tick_ms;
    movement_calls = 0;
    standby = true; tx_fail = rx_fail = encoder_fail = actuator_fail = false;
    wrong_direction = overspeed = nonfinite = forced_movement = false;
    concurrent_drive = changed_direction_under_pwm = false;
    rx_pos = rx_len = tx_len = 0; tx[0] = '\0';
    for (int i = 0; i < 2; i++) {
        timers[i].ARR = 65535; timers[i].PSC = 0;
        enc_cfg[i].TIMx = &timers[i];
        encoders[i].encoder_cfg = &enc_cfg[i]; encoders[i].counts_per_revolution = 840;
        motors[i].driver_channel = (uint8_t)i; motors[i].direction_inverted = false;
        controllers[i].motor = &motors[i]; controllers[i].encoder = &encoders[i];
        controllers[i].enabled = true;
        pwm_cfg[i].TIMx = &timers[2]; channels[i].pwm = &pwm_cfg[i];
        direction[i] = MOTOR_DRIVER_FORWARD;
    }
    timers[2].ARR = 999; timers[2].PSC = 0;
    bridge.channel_a = &channels[0]; bridge.channel_b = &channels[1];
    dual.left = &controllers[0]; dual.right = &controllers[1]; dual.enabled = true;
    uart.USARTx = &usart; uart.peripheral_clock_hz = 16000000; uart.baud_rate = 115200;
    console.uart_cfg = &uart;
    characterization_init();
}
static void command(const char *text)
{
    assert(rx_pos == rx_len);
    rx_pos = 0; rx_len = strlen(text); assert(rx_len < sizeof(rx)); memcpy(rx, text, rx_len);
    unsigned limit = 0;
    while (rx_pos < rx_len && limit++ < 1000) characterization_update(tick_ms);
    assert(rx_pos == rx_len);
}
static void advance(uint32_t milliseconds, bool heartbeat)
{
    for (uint32_t i = 0; i < milliseconds; i++) {
        tick_ms++;
        if (heartbeat && tick_ms % 250 == 0) command("PING 99\n");
        characterization_update(tick_ms);
    }
}
static void configured(int motor, int reverse)
{
    char line[128]; command("HELLO 1\n");
    snprintf(line, sizeof(line), "CONFIG 2 %d %d 0 100 50 500 2000 100 500 1000\n", motor, reverse);
    command(line); assert(strstr(tx, "ACK,2,CONFIG"));
}
static void started(int motor, int reverse)
{ configured(motor, reverse); command("START 3\n"); assert(strstr(tx, "ACK,3,START")); }
static unsigned count_text(const char *needle)
{ unsigned count = 0; const char *p = tx; while ((p = strstr(p, needle))) { count++; p += strlen(needle); } return count; }
static void stopped(void)
{ assert(pwm[0] == 0 && pwm[1] == 0); assert(!standby); assert(!concurrent_drive); }
static void validate_samples(unsigned motor, unsigned reverse)
{
    /* Check physical telemetry invariants independently of state internals. */
    const char *line = tx;
    unsigned long previous_sequence = 0, samples = 0;
    unsigned long previous_ms = 0;
    while ((line = strstr(line, "DATA,3,"))) {
        unsigned long run, seq, m, d, leg_value, value, ms, dt;
        long rpm_milli, delta;
        int parsed = sscanf(line, "DATA,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld",
            &run, &seq, &m, &d, &leg_value, &value, &ms, &dt, &rpm_milli, &delta);
        assert(parsed == 10); assert(run == 3); assert(seq == ++previous_sequence);
        assert(m == motor && d == reverse && leg_value <= 1 && value <= 100);
        assert(dt == 100); if (samples) assert(ms > previous_ms);
        assert(reverse ? rpm_milli <= 0 : rpm_milli >= 0);
        assert(llabs((long long)rpm_milli - (long long)delta * 60000000LL / (840LL * (long long)dt)) <= 1);
        previous_ms = ms; samples++; line++;
    }
    assert(samples == 120);
    line = tx;
    unsigned points = 0;
    const unsigned long expected_pwm[] = {0, 50, 100, 100, 50, 0};
    while ((line = strstr(line, "POINT,3,"))) {
        unsigned long run, m, d, leg_value, value, n;
        long mean, std;
        int parsed = sscanf(line, "POINT,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld",
            &run, &m, &d, &leg_value, &value, &n, &mean, &std);
        assert(parsed == 8); assert(run == 3 && m == motor && d == reverse);
        assert(leg_value == (points < 3 ? 0UL : 1UL));
        assert(points < 6 && value == expected_pwm[points]); assert(n == 20);
        assert(labs(mean) == (long)value * 2000L); assert(std == 0);
        points++; line++;
    }
    assert(points == 6);
}

int main(void)
{
    reset(); stopped(); assert(!dual.enabled); assert(movement_calls == 0);
    command("HELLO 1\n"); assert(strstr(tx, "ACK,1,HELLO")); assert(strstr(tx, "INFO,1,999,840,840,0,999,16000000"));
    command("START 2\n"); stopped(); assert(strstr(tx, "ERR,"));

    reset(); command("CONFIG 2 0 0 101 200 1 500 2000 100 500 1000\n");
    command("START 3\n"); stopped(); assert(movement_calls == 0);
    reset(); command("CONFIG 2 0 0 0 1000 50 500 2000 100 500 1000\n"); stopped();
    reset(); command("CONFIG 2 0 0 0 100 50 500 100 100 500 1000\n"); stopped();
    reset(); command("CONFIG 2 0 0 0 100 50 500 2000 100 500 1000 trailing\n");
    command("START 3\n"); stopped(); assert(movement_calls == 0);

    for (int motor = 0; motor < 2; motor++) for (int reverse = 0; reverse < 2; reverse++) {
        reset(); started(motor, reverse); advance(23000, true);
        assert(strstr(tx, "DONE,3")); assert(count_text("POINT,3,") == 6);
        assert(count_text("DATA,3,") == 120); assert(velocity_calls[0] > 100 && velocity_calls[1] > 100);
        validate_samples((unsigned)motor, (unsigned)reverse);
        assert(!changed_direction_under_pwm); stopped();
    }

    reset(); started(0, 0); advance(4500, true); command("STOP 4\n");
    assert(strstr(tx, "ACK,4,STOP")); stopped();
    unsigned movements = movement_calls; advance(5000, true); assert(movement_calls == movements);
    command("START 5\n"); stopped(); /* STOP invalidates the previous configuration. */

    reset(); started(0, 0); advance(7000, true); assert(movement_calls > 0);
    advance(1100, false); stopped(); assert(strstr(tx, "ERR,"));
    reset(); started(0, 0); advance(7000, true); command("GARBAGE 23\n"); stopped();
    unsigned prior_movements = movement_calls; command("PING 24\n"); advance(1000, true);
    assert(movement_calls == prior_movements); stopped();
    reset(); started(0, 0); advance(7000, true); char overflow[400]; memset(overflow, '9', sizeof(overflow));
    overflow[sizeof(overflow)-2] = '\n'; overflow[sizeof(overflow)-1] = '\0'; command(overflow); stopped();

    reset(); started(0, 0); advance(7000, true); tx_fail = true; advance(200, true); stopped();
    reset(); configured(0, 0); tx_fail = true; command("START 3\n");
    advance(2000, false); stopped(); assert(movement_calls == 0); /* Failed ACK cannot authorize movement. */
    reset(); started(0, 0); advance(7000, true); rx_fail = true; characterization_update(tick_ms); stopped();
    reset(); started(0, 0); advance(7000, true); encoder_fail = true; advance(200, true); stopped();
    reset(); started(0, 0); advance(7000, true); overspeed = true; advance(200, true); stopped();
    reset(); started(0, 0); advance(7000, true); nonfinite = true; advance(200, true); stopped();
    reset(); started(0, 0); advance(7000, true); wrong_direction = true; advance(1000, true); stopped();
    reset(); started(0, 0); advance(7000, true); tick_ms += 250; characterization_update(tick_ms); stopped();
    reset(); forced_movement = true; started(0, 0); advance(5100, true); stopped(); assert(movement_calls == 0);

    reset(); started(0, 0); advance(7000, true); actuator_fail = true; command("STOP 4\n");
    assert(!standby); assert(brake_calls[0] > 0 && brake_calls[1] > 0);
    /* The independently controlled STBY must still shut down if PWM writes fail. */

    reset(); tick_ms = UINT32_MAX - 5000U; distance_tick[0] = distance_tick[1] = tick_ms;
    characterization_init(); started(1, 1); advance(23000, true);
    assert(strstr(tx, "DONE,3")); stopped(); /* Unsigned elapsed times survive wrap. */

    reset(); started(0, 0); advance(7000, true); command("HELLO 6\n"); stopped();
    assert(strstr(tx, "ACK,6,HELLO")); assert(movement_calls > 0);

    reset(); command("CONFIG 4294967296 0 0 0 100 50 500 2000 100 500 1000\n"); stopped();
    reset(); command("CONFIG 2 0 0 0 999 1 10000 10000 100 500 1000\n");
    command("START 3\n"); stopped(); assert(movement_calls == 0); /* Total experiment bound. */

    reset(); started(0, 0); advance(7000, true); command("STOP 4\n");
    configured(1, 1); command("START 8\n"); advance(23000, true); assert(strstr(tx, "DONE,8")); stopped();

    puts("Firmware characterization harness: all protocol and shutdown tests passed.");
    return 0;
}
