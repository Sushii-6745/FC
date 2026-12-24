/* tests/test_flight.c */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <stdbool.h>

#include <controller.h>
#include <mixer.h>

static int tests_run = 0;
static int tests_failed = 0;

#define ASSERT_TRUE(cond, msg) do { \
    tests_run++; \
    if (!(cond)) { \
        printf("[FAIL] %s\n", (msg)); \
        tests_failed++; \
    } else { \
        printf("[PASS] %s\n", (msg)); \
    } \
} while (0)

int main(void) {
    float dt = 0.001f;
    controller_t ctrl;
    controller_init(&ctrl, dt);

    // 1. Angle mode: command +10 deg roll while level -> positive roll torque
    ctrl_setpoint_t sp = { 10.0f * DEG_TO_RAD, 0.0f, 0.0f, 0.5f };
    euler_t level = { 0.0f, 0.0f, 0.0f };
    vec3_t zero_gyro = { 0.0f, 0.0f, 0.0f };
    ctrl_output_t out = controller_update(&ctrl, CTRL_MODE_ANGLE, sp, level, zero_gyro, dt);
    ASSERT_TRUE(out.roll > 0.0f, "Angle mode +roll setpoint -> +roll torque");

    // 2. Rate mode: drone rolling at +1 rad/s with 0 stick -> negative roll torque
    controller_reset(&ctrl);
    ctrl_setpoint_t sp_zero = { 0.0f, 0.0f, 0.0f, 0.5f };
    vec3_t rolling_gyro = { 1.0f, 0.0f, 0.0f };
    out = controller_update(&ctrl, CTRL_MODE_RATE, sp_zero, level, rolling_gyro, dt);
    ASSERT_TRUE(out.roll < 0.0f, "Rate mode opposes positive roll rate");

    // 3. Mixer: disarmed forces all motors to 0
    ctrl_output_t cmd = { 0.1f, 0.0f, 0.0f, 0.5f };
    motor_cmd_t m = mix_quad_x(cmd, false, 0.05f);
    ASSERT_TRUE(m.m_fl == 0.0f && m.m_fr == 0.0f && m.m_rl == 0.0f && m.m_rr == 0.0f,
                "Disarmed mixer outputs all zeros");

    // 4. Mixer: +roll increases left motors over right motors
    m = mix_quad_x(cmd, true, 0.05f);
    ASSERT_TRUE(m.m_fl > m.m_fr && m.m_rl > m.m_rr, "Mixer +roll boosts left motors");

    // 5. Mixer: saturation shifts down while preserving roll differential
    ctrl_output_t cmd_high = { 0.2f, 0.0f, 0.0f, 0.95f };
    m = mix_quad_x(cmd_high, true, 0.05f);
    ASSERT_TRUE(fabsf(m.m_fl - 1.0f) < 1e-5f && fabsf((m.m_fl - m.m_fr) - 0.4f) < 1e-4f,
                "Mixer desaturates high throttle while preserving roll authority");

    printf("\nTests run: %d | Failed: %d\n", tests_run, tests_failed);
    return (tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}