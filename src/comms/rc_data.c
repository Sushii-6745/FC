#include <rc_data.h>

void rc_data_init(rc_type_t *data){
    data->roll = 0.0f;
    data->pitch = 0.0f;
    data->yaw = 0.0f;
    data->throttle = 0.0f;
    data->src = RC_SOURCE;
    data->ctrl_mode = true; //Angle mode
    data->prev_ms=0.0f;
    data->strength=LOW;
}
rc_type_t rc_data_next(float roll, float pitch, float yaw,float throttle, source src, bool ctrl_mode, float prev_ms, quality strength){
    rc_type_t data;
    data.pitch=pitch;
    data.roll=roll;
    data.yaw=yaw;
    data.throttle=throttle;
    data.ctrl_mode=ctrl_mode;
    data.prev_ms=prev_ms;
    data.src=src;
    data.strength=strength;
    return data;
}
rc_type_t rc_reset(){
    rc_type_t data;
    data.pitch=0.0f;
    data.roll=0.0;
    data.yaw=0.0f;
    data.throttle=0.0f;
    data.ctrl_mode=true;
    data.prev_ms=0.0f;
    data.src=RC_SOURCE;
    data.strength=LOW;
    return data;
}