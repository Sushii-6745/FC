#include <pid.h>
#include <math_utils.h>

void pid_init(fc_pid_t *pid, float kp, float ki, float kd, float d_cutoff_f, float i_limit, float out_limit, float dt){
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->i_limit = i_limit;
    pid->out_limit = out_limit;
    pid->integrator = 0.0f;
    pid->prev_measurement = 0.0f;
    lpf_pt1_init(&pid->d_filter, d_cutoff_f, dt);
}

void pid_reset(fc_pid_t *pid){
    pid->integrator = 0.0f;
    pid->prev_measurement = 0.0f;
    lpf_pt1_reset(&pid->d_filter, 0.0f);
}
float pid_update(fc_pid_t *pid, float setpoint , float measurement, float dt){
    float error = setpoint - measurement;
    float p_term = pid->kp*error;

    pid->integrator += pid->ki*error*dt;
    pid->integrator = clampf(pid->integrator, -pid->i_limit, pid->i_limit);

    float raw_d = -(measurement - pid->prev_measurement)/dt;
    float d_term =  pid->kd * lpf_pt1_update(&pid->d_filter, raw_d);
    pid->prev_measurement = measurement;

    return clampf(p_term + pid->integrator + d_term , -pid->out_limit, pid->out_limit);
}