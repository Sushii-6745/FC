/* src/flight/state_machine.c */
#include <math.h>
#include <state_machine.h>
#include <math_utils.h>

void state_machine_init(state_machine_t *sm) {
    sm->state               = STATE_DISARMED;
    sm->arm_lockout         = true; // Require switch OFF at boot
    sm->max_arm_tilt_rad    = 25.0f * DEG_TO_RAD;
    sm->low_throttle_thresh = 0.05f;
}

static bool pre_arm_checks_pass(const state_machine_t *sm, sm_input_t in) {
    if (!in.rc_healthy) return false;
    if (in.throttle > sm->low_throttle_thresh) return false;
    if (fabsf(in.attitude.roll)  > sm->max_arm_tilt_rad) return false;
    if (fabsf(in.attitude.pitch) > sm->max_arm_tilt_rad) return false;
    return true;
}

flight_state_t state_machine_update(state_machine_t *sm, sm_input_t in) {
    // Clear arm lockout only when the switch is physically OFF
    if (!in.arm_switch) {
        sm->arm_lockout = false;
    }

    switch (sm->state) {
        case STATE_DISARMED:
            if (in.arm_switch && !sm->arm_lockout && pre_arm_checks_pass(sm, in)) {
                sm->state = STATE_ARMED;
            }
            break;

        case STATE_ARMED:
            if (!in.rc_healthy) {
                sm->state = STATE_FAILSAFE;
                sm->arm_lockout = true; // Force switch cycle after failsafe
            } else if (!in.arm_switch) {
                sm->state = STATE_DISARMED;
            }
            break;

        case STATE_FAILSAFE:
            // Recover to DISARMED once RC is back and arm switch is OFF
            if (in.rc_healthy && !in.arm_switch) {
                sm->state = STATE_DISARMED;
            }
            break;
    }

    return sm->state;
}

bool state_machine_is_armed(const state_machine_t *sm) {
    return (sm->state == STATE_ARMED);
}

bool state_machine_should_reset_pid(const state_machine_t *sm, float throttle) {
    return (sm->state != STATE_ARMED) || (throttle < sm->low_throttle_thresh);
}