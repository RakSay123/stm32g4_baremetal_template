#pragma once

/* Safe at boot: waits for an explicit host START. Set to 0 for readiness test. */
#ifndef APP_CHARACTERIZATION_MODE
#define APP_CHARACTERIZATION_MODE 1
#endif

#define APP_STATUS_LED_PERIOD_MS 500U
#define APP_CONTROL_PERIOD_MS    20U
#define APP_PRINT_PERIOD_MS      100U

#define APP_SETTLE_TIME_MS       500U
#define APP_IDLE_RPM_TOLERANCE   10.0f
#define APP_MIN_SPEED_FRACTION   0.45f
#define APP_PASS_FRACTION        0.70f
#define APP_WRONG_RPM_THRESHOLD  20.0f
#define APP_WRONG_SAMPLE_LIMIT   5U

#define APP_MAX_KP 20.0f
#define APP_MAX_KI 40.0f
#define APP_MAX_KD 0.5f
