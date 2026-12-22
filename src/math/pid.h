#ifndef PID_H
#define PID_H
#include <filter_lpf.h>

typedef struct {
    float kp,ki,kd;
    float i_limit;
    float out_limit;

    float integrator;
    float prev_measurement;
    lpf_pt1_t d_filter;
} fc_pid_t;
void pid_init(fc_pid_t *pid, float kp, float ki, float kd, float d_cutoff_f, float i_limit, float out_limit , float dt);
void pid_reset(fc_pid_t *pid);
float pid_update(fc_pid_t *pid, float setpoint, float measurement, float dt);

#endif