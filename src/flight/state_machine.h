/* src/flight/state_machine.h */
#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <stdbool.h>
#include <quarternion.h>

typedef enum {
    STATE_DISARMED = 0,
    STATE_ARMED,
    STATE_FAILSAFE
} flight_state_t;

typedef struct {
    bool  arm_switch;     // true = pilot requesting ARM
    bool  rc_healthy;     // false = RC signal lost / timeout
    float throttle;       // 0.0f to 1.0f
    euler_t attitude;     // current roll/pitch in radians
} sm_input_t;

typedef struct {
    flight_state_t state;
    bool arm_lockout;     // true until arm_switch is seen LOW (prevents hot-arming)
    float max_arm_tilt_rad;
    float low_throttle_thresh;
} state_machine_t;

void state_machine_init(state_machine_t *sm);
flight_state_t state_machine_update(state_machine_t *sm, sm_input_t in);
bool state_machine_is_armed(const state_machine_t *sm);
bool state_machine_should_reset_pid(const state_machine_t *sm, float throttle);

#endif