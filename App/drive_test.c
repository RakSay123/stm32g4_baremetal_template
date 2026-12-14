#include "drive_test.h"
#include <stddef.h>

#define DRIVE_PERIOD_MS       10U

#define CELL_MM               180.0f
#define TURN_DEG              90.0f

/* Wheel test: runs each motor slowly without any speed control */
#define WHEEL_TEST_PWM        300U
#define WHEEL_TEST_RUN_MS     500U
#define WHEEL_TEST_PAUSE_MS   500U
#define WHEEL_TEST_MIN_COUNTS 50

typedef enum {
    WHEEL_TEST_OFF,
    WHEEL_TEST_LEFT,
    WHEEL_TEST_PAUSE,
    WHEEL_TEST_RIGHT
} WheelTest_t;

static CONSOLE_t *console;
static DIFFERENTIAL_DRIVE_t *drive;
static GPIO_Pin_t *motor_power;

static bool power_on;
static bool was_busy;
static uint32_t previous_update_ms;

static WheelTest_t wheel_test;
static uint32_t wheel_test_start_ms;
static int32_t wheel_test_start_count;

static void print_help(void)
{
    console_println(console, "");
    console_println(console, "DRIVE COMMANDS");
    console_println(console, "  m  Motor battery on/off");
    console_println(console, "  w  Wheel test (wheels off the ground)");
    console_println(console, "  f  Forward one cell");
    console_println(console, "  [  Turn left 90");
    console_println(console, "  ]  Turn right 90");
    console_println(console, "  x  Stop / clear fault");
    console_println(console, "  o  Position and encoder counts");
    console_println(console, "");
}

static void print_position(void)
{
    console_print(console, "[DRIVE] x ");
    console_print_float(console, drive->pose.x_mm, 1U);
    console_print(console, " mm | y ");
    console_print_float(console, drive->pose.y_mm, 1U);
    console_print(console, " mm | heading ");
    console_print_float(console, drive->pose.heading_deg, 1U);
    console_print(console, " deg | counts L ");
    console_print_int(console, drive->motors->left->encoder->total_count);
    console_print(console, " R ");
    console_print_int(console, drive->motors->right->encoder->total_count);
    console_println(console, "");
}

static void stop(void)
{
    wheel_test = WHEEL_TEST_OFF;
    was_busy = false;

    if (differential_drive_stop(drive) != DIFFERENTIAL_DRIVE_OK) console_println(console, "[ERR] Drive stop failed");
}

static void toggle_power(void)
{
    stop();
    power_on = !power_on;
    gpio_write(motor_power, power_on ? GPIO_HIGH : GPIO_LOW);
    console_println(console, power_on ? "[OK] Motor battery ON" : "[OK] Motor battery OFF");
}

static bool ready_to_move(void)
{
    if (!power_on) console_println(console, "[ERR] Motor battery is off. Press m first.");
    else if (drive->state == DIFFERENTIAL_DRIVE_FAULT) console_println(console, "[ERR] Drive fault. Press x to clear it.");
    else if (wheel_test != WHEEL_TEST_OFF || differential_drive_is_busy(drive)) console_println(console, "[ERR] Still moving");
    else return true;

    return false;
}

static void start_wheel(WheelTest_t wheel, uint32_t current_ms)
{
    MOTOR_CONTROLLER_t *motor = wheel == WHEEL_TEST_LEFT ? drive->motors->left : drive->motors->right;

    wheel_test = wheel;
    wheel_test_start_ms = current_ms;
    wheel_test_start_count = motor->encoder->total_count;

    dc_motor_set_speed_and_direction(motor->motor, MOTOR_DRIVER_FORWARD, WHEEL_TEST_PWM);
}

static void finish_wheel(const char *name, MOTOR_CONTROLLER_t *motor)
{
    dc_motor_brake(motor->motor);

    const int32_t counts = motor->encoder->total_count - wheel_test_start_count;

    console_print(console, "[WHEEL] ");
    console_print(console, name);
    console_print(console, " counts: ");
    console_print_int(console, counts);

    if (counts > WHEEL_TEST_MIN_COUNTS) console_println(console, " (up)");
    else if (counts < -WHEEL_TEST_MIN_COUNTS) console_println(console, " (DOWN)");
    else console_println(console, " (NOT MOVING: check motor, encoder, battery)");
}

static void update_wheel_test(uint32_t current_ms)
{
    const uint32_t elapsed_ms = current_ms - wheel_test_start_ms;

    rotary_encoder_update_distance(drive->motors->left->encoder);
    rotary_encoder_update_distance(drive->motors->right->encoder);

    if (wheel_test == WHEEL_TEST_LEFT && elapsed_ms >= WHEEL_TEST_RUN_MS)
    {
        finish_wheel("Left", drive->motors->left);
        wheel_test = WHEEL_TEST_PAUSE;
        wheel_test_start_ms = current_ms;
    }
    else if (wheel_test == WHEEL_TEST_PAUSE && elapsed_ms >= WHEEL_TEST_PAUSE_MS)
    {
        start_wheel(WHEEL_TEST_RIGHT, current_ms);
    }
    else if (wheel_test == WHEEL_TEST_RIGHT && elapsed_ms >= WHEEL_TEST_RUN_MS)
    {
        finish_wheel("Right", drive->motors->right);
        stop();
    }
}

void drive_test_init(CONSOLE_t *test_console, DIFFERENTIAL_DRIVE_t *test_drive, GPIO_Pin_t *power_pin)
{
    console = test_console;
    drive = test_drive;
    motor_power = power_pin;

    power_on = false;
    was_busy = false;
    wheel_test = WHEEL_TEST_OFF;
}

void drive_test_update(uint32_t current_ms)
{
    if (drive == NULL) return;

    const uint32_t elapsed_ms = current_ms - previous_update_ms;
    if (elapsed_ms < DRIVE_PERIOD_MS) return;

    previous_update_ms = current_ms;

    if (wheel_test != WHEEL_TEST_OFF)
    {
        update_wheel_test(current_ms);
        return;
    }

    const bool was_faulted = drive->state == DIFFERENTIAL_DRIVE_FAULT;

    (void)differential_drive_update(drive, current_ms, (float)elapsed_ms / 1000.0f);

    if (drive->state == DIFFERENTIAL_DRIVE_FAULT && !was_faulted) console_println(console, "[ERR] Drive fault: blocked, slipping or miswired");

    const bool busy = differential_drive_is_busy(drive);
    if (was_busy && !busy) print_position();
    was_busy = busy;
}

bool drive_test_command(char character)
{
    if (drive == NULL) return false;

    switch (character)
    {
        case 'g':
            print_help();
            return true;

        case 'm':
            toggle_power();
            return true;

        case 'w':
            if (ready_to_move()) start_wheel(WHEEL_TEST_LEFT, previous_update_ms);
            return true;

        case 'f':
            if (ready_to_move()) (void)differential_drive_move(drive, CELL_MM);
            return true;

        case '[':
            if (ready_to_move()) (void)differential_drive_turn(drive, TURN_DEG);
            return true;

        case ']':
            if (ready_to_move()) (void)differential_drive_turn(drive, -TURN_DEG);
            return true;

        case 'x':
            stop();
            console_println(console, "[OK] Stopped");
            return true;

        case 'o':
            print_position();
            return true;

        default:
            return false;
    }
}
