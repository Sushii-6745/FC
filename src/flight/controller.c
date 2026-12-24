#include <controller.h>

void controller_init(controller_t *controller , float dt){
    controller->angle_kp_pitch = 4.5f;
    controller->angle_kp_roll = 4.5f;
    controller->max_rate_rad_s = 200.0f * DEG_TO_RAD;

    pid_init(&(controller->rate_roll), 0.15f, 0.05f, 0.002f, 80.0f, 0.3f, 0.5f, dt);
    pid_init(&(controller->rate_pitch), 0.15f, 0.05f, 0.002f, 80.0f, 0.3f, 0.5f, dt);
    pid_init(&(controller->rate_yaw), 0.25f, 0.05f, 0.000f, 80.0f, 0.3f, 0.5f, dt);

}

void controller_reset(controller_t *ctrl){
    pid_reset(&(ctrl->rate_pitch));
    pid_reset(&(ctrl->rate_yaw));
    pid_reset(&(ctrl->rate_roll));
}

ctrl_output_t controller_update(controller_t *ctrl, ctrl_mode_t mode, ctrl_setpoint_t sp, euler_t att, vec3_t gy_rad_s , float dt){
    float target_r_rate = sp.roll;
    float target_p_rate = sp.pitch;
    
    if(mode == CTRL_MODE_ANGLE){
        float r_err = sp.roll - att.roll;
        float p_err = sp.pitch - att.pitch;
        target_r_rate = clampf(ctrl->angle_kp_roll * r_err, -ctrl->max_rate_rad_s, ctrl->max_rate_rad_s);
        target_p_rate = clampf(ctrl->angle_kp_pitch * p_err, -ctrl->max_rate_rad_s, ctrl->max_rate_rad_s);
    }

    ctrl_output_t out;
    out.pitch = pid_update(&(ctrl->rate_pitch), target_p_rate, gy_rad_s.y, dt);
    out.roll = pid_update(&(ctrl->rate_roll), target_r_rate, gy_rad_s.x, dt);
    out.yaw = pid_update(&(ctrl->rate_yaw), sp.yaw_rate, gy_rad_s.z, dt);
    out.throttle = clampf(sp.throttle, 0.0f, 1.0f);

    return out;
}