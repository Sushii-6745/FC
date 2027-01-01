#ifndef RC_DATA_H
#define RC_DATA_H
#include <stdbool.h>
typedef enum{
    RC_SOURCE,
    UDP
} source;
typedef enum{
    STRONG,
    GOOD,
    MID,
    LOW
} quality;
typedef struct {
    float roll; 
    float pitch;
    float yaw;
    float throttle;
    source src; //Remote control source or UDP source
    float prev_ms; //Last packet recv timestamp
    quality strength; //Signal strength quality , will be used for failsafe if low
    bool ctrl_mode; // If true then control mode is angle otherwise rate
} rc_type_t;

// typedef struct 
// {
//     float roll_m;
//     float pitch_m;
//     float yaw_m;
//     float throttle_m;
// } rc_max_t;

void rc_data_init(rc_type_t *data);
rc_type_t rc_data_next(float roll, float pitch , float yaw,float throttle, source src, bool ctrl_mode , float prev_ms , quality strength);
rc_type_t rc_reset();

#endif