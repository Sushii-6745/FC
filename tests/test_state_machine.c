/* tests/test_state_machine.c */
#include <stdio.h>
#include <stdlib.h>
#include "state_machine.h"
#include "math_utils.h"

static int tests_run = 0;
static int tests_failed = 0;

#define ASSERT_EQ(actual, expected, msg) do { \
    tests_run++; \
    if ((actual) != (expected)) { \
        printf("[FAIL] %s: got %d, expected %d\n", (msg), (int)(actual), (int)(expected)); \
        tests_failed++; \
    } else { \
        printf("[PASS] %s\n", (msg)); \
    } \
} while (0)

int main(void) {
    state_machine_t sm;
    state_machine_init(&sm);

    euler_t level  = { 0.0f, 0.0f, 0.0f };
    euler_t tilted = { 40.0f * DEG_TO_RAD, 0.0f, 0.0f };

    // 1. Hot-arming at boot must be blocked
    sm_input_t in = { .arm_switch = true, .rc_healthy = true, .throttle = 0.0f, .attitude = level };
    ASSERT_EQ(state_machine_update(&sm, in), STATE_DISARMED, "Blocks hot-arming on boot");

    // 2. Flip switch OFF to clear lockout
    in.arm_switch = false;
    ASSERT_EQ(state_machine_update(&sm, in), STATE_DISARMED, "Clears lockout when switch OFF");

    // 3. Block arming with high throttle
    in.arm_switch = true;
    in.throttle = 0.3f;
    ASSERT_EQ(state_machine_update(&sm, in), STATE_DISARMED, "Blocks arming with high throttle");

    // 4. Block arming when tilted > 25 deg
    in.throttle = 0.0f;
    in.attitude = tilted;
    ASSERT_EQ(state_machine_update(&sm, in), STATE_DISARMED, "Blocks arming when tilted");

    // 5. Valid arm
    in.attitude = level;
    ASSERT_EQ(state_machine_update(&sm, in), STATE_ARMED, "Arms when all checks pass");

    // 6. RC loss triggers failsafe
    in.rc_healthy = false;
    ASSERT_EQ(state_machine_update(&sm, in), STATE_FAILSAFE, "RC loss enters FAILSAFE");

    // 7. RC returns with switch still ON -> stays in FAILSAFE
    in.rc_healthy = true;
    ASSERT_EQ(state_machine_update(&sm, in), STATE_FAILSAFE, "Stays in FAILSAFE until switch OFF");

    // 8. Switch OFF -> recovers to DISARMED
    in.arm_switch = false;
    ASSERT_EQ(state_machine_update(&sm, in), STATE_DISARMED, "Recovers to DISARMED");

    printf("\nTests run: %d | Failed: %d\n", tests_run, tests_failed);
    return (tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}