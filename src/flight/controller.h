#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <math_utils.h>
#include <quarternion.h>
#include <pid.h>

typedef enum{
    CTRL_MODE_RATE =0,
    CTRL_MODE_ANGLE
} ctrl_mode_t;

typedef struct {
    float roll;
    float pitch;
    float yaw_rate;
    float throttle;
} ctrl_setpoint_t;

typedef struct {
    float roll;
    float pitch;
    float yaw;
    float throttle;
} ctrl_output_t;

typedef struct {
    float angle_kp_roll;
    float angle_kp_pitch;
    float max_rate_rad_s;

    fc_pid_t rate_roll;
    fc_pid_t rate_pitch;
    fc_pid_t rate_yaw;

} controller_t;

void controller_init(controller_t *controller, float dt);
void controller_reset(controller_t *controller);
ctrl_output_t controller_update(controller_t *controller, ctrl_mode_t mode, ctrl_setpoint_t sp, euler_t attitude, vec3_t gyro_rad_s, float dt);


#endif