#include <mixer.h>
#include <math_utils.h>

motor_cmd_t mix_quad_x(ctrl_output_t cmd, bool armed, float idle_throttle){
    motor_cmd_t m = {0.0f, 0.0f, 0.0f, 0.0f};
    if(!armed){
        return m;
    }

    float raw[4];
    raw[0] = cmd.throttle + cmd.roll - cmd.pitch + cmd.yaw; // M_FL (CW)
    raw[1] = cmd.throttle - cmd.roll - cmd.pitch - cmd.yaw; // M_FR (CCW)
    raw[2] = cmd.throttle + cmd.roll + cmd.pitch - cmd.yaw; // M_RL (CCW)
    raw[3] = cmd.throttle - cmd.roll + cmd.pitch + cmd.yaw; // M_RR (CW)

    float max_val = raw[0];
    float min_val = raw[0];

    for(int i =1 ; i<4 ; i++){
        if(raw[i] > max_val) max_val = raw[i];
        if(raw[i] < min_val) min_val = raw[i];
    }

    float shift = 0.0f;
    if(max_val > 1.0f) shift = 1.0f-max_val;
    else if(min_val < idle_throttle) shift = idle_throttle-min_val;
    m.m_fl = clampf(raw[0] + shift, idle_throttle, 1.0f);
    m.m_fr = clampf(raw[1] + shift, idle_throttle, 1.0f);
    m.m_rl = clampf(raw[2] + shift, idle_throttle, 1.0f);
    m.m_rr = clampf(raw[3] + shift, idle_throttle, 1.0f);

    return m;
}