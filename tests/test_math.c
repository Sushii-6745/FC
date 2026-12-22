/* tests/test_math.c */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

#include "math_utils.h"
#include "quarternion.h"
#include "filter_lpf.h"
#include "pid.h"

static int tests_run = 0;
static int tests_failed = 0;

#define ASSERT_NEAR(actual, expected, tol, msg) do { \
    tests_run++; \
    float _a = (actual); \
    float _e = (expected); \
    if (isnan(_a) || fabsf(_a - _e) > (tol)) { \
        printf("[FAIL] %s: got %.6f, expected %.6f (tol %.6f)\n", (msg), _a, _e, (tol)); \
        tests_failed++; \
    } else { \
        printf("[PASS] %s\n", (msg)); \
    } \
} while (0)

/* ---------------- 1. Quaternion Tests ---------------- */
static void test_quaternion(void) {
    printf("\n--- Testing Quaternion ---\n");

    // 1a. Normalization
    quat_t q = { 2.0f, 0.0f, 0.0f, 0.0f };
    quat_normalise(&q);
    ASSERT_NEAR(q.w, 1.0f, 1e-5f, "Normalize non-unit quat (w)");
    ASSERT_NEAR(q.x, 0.0f, 1e-5f, "Normalize non-unit quat (x)");

    // 1b. Zero-norm safety (should reset to identity, not NaN)
    quat_t q_zero = { 0.0f, 0.0f, 0.0f, 0.0f };
    quat_normalise(&q_zero);
    ASSERT_NEAR(q_zero.w, 1.0f, 1e-5f, "Zero-norm quat resets to identity");

    // 1c. 45 deg Roll -> Euler
    float half_roll = 45.0f * DEG_TO_RAD * 0.5f;
    quat_t q_roll = { cosf(half_roll), sinf(half_roll), 0.0f, 0.0f };
    euler_t e = quat_to_euler(&q_roll);
    ASSERT_NEAR(e.roll * RAD_TO_DEG, 45.0f, 1e-3f, "45 deg roll -> Euler roll");
    ASSERT_NEAR(e.pitch * RAD_TO_DEG, 0.0f, 1e-3f, "45 deg roll -> Euler pitch == 0");
    ASSERT_NEAR(e.yaw * RAD_TO_DEG, 0.0f, 1e-3f, "45 deg roll -> Euler yaw == 0");

    // 1d. 90 deg Pitch (gimbal lock edge case - must not return NaN)
    float half_pitch = 90.0f * DEG_TO_RAD * 0.5f;
    quat_t q_pitch = { cosf(half_pitch), 0.0f, sinf(half_pitch), 0.0f };
    euler_t e_pitch = quat_to_euler(&q_pitch);
    ASSERT_NEAR(e_pitch.pitch * RAD_TO_DEG, 90.0f, 1e-2f, "90 deg pitch clamp (no NaN)");

    // 1e. Multiply by conjugate -> Identity
    quat_t q_conj = { q_roll.w, -q_roll.x, -q_roll.y, -q_roll.z };
    quat_t q_id = quat_multiply(&q_roll, &q_conj);
    ASSERT_NEAR(q_id.w, 1.0f, 1e-5f, "q * q* = identity (w)");
    ASSERT_NEAR(q_id.x, 0.0f, 1e-5f, "q * q* = identity (x)");
}

/* ---------------- 2. PT1 LPF Tests ---------------- */
static void test_lpf_pt1(void) {
    printf("\n--- Testing PT1 Low-Pass Filter ---\n");

    float dt = 0.001f;       // 1 kHz loop
    float fc = 10.0f;        // 10 Hz cutoff
    float rc = 1.0f / (2.0f * M_PI_F * fc); // ~0.015915 s (~16 samples)

    lpf_pt1_t lpf;
    lpf_pt1_init(&lpf, fc, dt);

    // Feed unit step (0 -> 1) for 1 time constant (RC)
    int steps = (int)roundf(rc / dt);
    float out = 0.0f;
    for (int i = 0; i < steps; i++) {
        out = lpf_pt1_update(&lpf, 1.0f);
    }
    // At t = RC, first-order step response reaches 1 - 1/e (~0.6321)
    ASSERT_NEAR(out, 0.6321f, 0.02f, "PT1 step response at t = RC (~63.2%)");

    // Reset check
    lpf_pt1_reset(&lpf, 5.0f);
    ASSERT_NEAR(lpf.state, 5.0f, 1e-5f, "PT1 reset state");
}

/* ---------------- 3. PID Tests ---------------- */
static void test_pid(void) {
    printf("\n--- Testing PID Controller ---\n");

    float dt = 0.001f; // 1 kHz
    fc_pid_t pid;

    // 3a. No Derivative Kick on sudden setpoint jump
    pid_init(&pid, 0.0f, 0.0f, 1.0f, 50.0f, 100.0f, 500.0f, dt);
    float out_kick = pid_update(&pid, 100.0f, 0.0f, dt); // setpoint jumps 0 -> 100, meas stays 0
    ASSERT_NEAR(out_kick, 0.0f, 1e-5f, "No derivative kick on setpoint jump");

    // 3b. Integral Anti-Windup clamping
    pid_init(&pid, 0.0f, 10.0f, 0.0f, 50.0f, 5.0f, 100.0f, dt);
    float out_i = 0.0f;
    for (int i = 0; i < 2000; i++) { // 2 seconds of constant error = 10.0
        out_i = pid_update(&pid, 10.0f, 0.0f, dt);
    }
    ASSERT_NEAR(pid.integrator, 5.0f, 1e-5f, "Integrator clamps at i_limit (5.0)");
    ASSERT_NEAR(out_i, 5.0f, 1e-5f, "PID output reflects clamped I-term");

    // 3c. Total Output clamping
    pid_init(&pid, 50.0f, 0.0f, 0.0f, 50.0f, 10.0f, 100.0f, dt);
    float out_max = pid_update(&pid, 10.0f, 0.0f, dt); // P = 500, should clamp to 100
    ASSERT_NEAR(out_max, 100.0f, 1e-5f, "PID output clamps at out_limit (100.0)");

    float out_min = pid_update(&pid, -10.0f, 0.0f, dt); // P = -500, should clamp to -100
    ASSERT_NEAR(out_min, -100.0f, 1e-5f, "PID output clamps at -out_limit (-100.0)");
}

int main(void) {
    test_quaternion();
    test_lpf_pt1();
    test_pid();

    printf("\n==============================\n");
    printf("Tests run: %d | Failed: %d\n", tests_run, tests_failed);
    printf("==============================\n");

    return (tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}