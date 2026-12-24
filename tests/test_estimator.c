/* tests/test_estimator.c */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

#include "estimator.h"

static int tests_run = 0;
static int tests_failed = 0;

#define ASSERT_NEAR(actual, expected, tol, msg) do { \
    tests_run++; \
    float _a = (actual), _e = (expected); \
    if (isnan(_a) || fabsf(_a - _e) > (tol)) { \
        printf("[FAIL] %s: got %.4f, expected %.4f\n", (msg), _a, _e); \
        tests_failed++; \
    } else { \
        printf("[PASS] %s\n", (msg)); \
    } \
} while (0)

int main(void) {
    estimator_t est;
    float dt = 0.001f; // 1 kHz

    // Test 1: Converge to 30 deg Roll from accelerometer alone
    estimator_init(&est, 2.0f, 0.05f);
    vec3_t zero_gyro = { 0.0f, 0.0f, 0.0f };
    vec3_t tilted_acc = { 0.0f, sinf(30.0f * DEG_TO_RAD), cosf(30.0f * DEG_TO_RAD) };

    for (int i = 0; i < 4000; i++) { // 4 seconds
        estimator_update(&est, zero_gyro, tilted_acc, dt);
    }
    euler_t e = estimator_get_euler(&est);
    ASSERT_NEAR(e.roll * RAD_TO_DEG, 30.0f, 0.5f, "Converges to 30 deg roll");
    ASSERT_NEAR(e.pitch * RAD_TO_DEG, 0.0f, 0.5f, "Pitch remains 0 deg");

    // Test 2: Integrate 90 deg/s yaw for 1 second
    estimator_init(&est, 1.0f, 0.0f);
    vec3_t yaw_gyro = { 0.0f, 0.0f, 90.0f * DEG_TO_RAD };
    vec3_t level_acc = { 0.0f, 0.0f, 1.0f };

    for (int i = 0; i < 1000; i++) { // 1 second
        estimator_update(&est, yaw_gyro, level_acc, dt);
    }
    e = estimator_get_euler(&est);
    ASSERT_NEAR(e.yaw * RAD_TO_DEG, 90.0f, 0.5f, "Integrates 90 deg/s yaw for 1s");

    printf("\nTests run: %d | Failed: %d\n", tests_run, tests_failed);
    return (tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}