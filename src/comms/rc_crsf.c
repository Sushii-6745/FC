#include <rc_data.h>

void rc_data_init(rc_type_t *data){
    data->roll = 0.0f;
    data->pitch = 0.0f;
    data->yaw = 0.0f;
    data->throttle = 0.0f;
    data->ctrl_mode = true;
    data->strength = LOW;
    data->prev_ms = 0.0f;
    data->src = RC_SOURCE;
}
