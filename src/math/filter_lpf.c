#include <filter_lpf.h>
#include <math_utils.h>

void lpf_pt1_init(lpf_pt1_t *f, float cutoff_f, float dt){
    float rc = 1.0f / (2.0f * M_PI_F * cutoff_f);
    f->alpha = dt / (rc+dt);
    f->state = 0.0f; //Initial state 
}
void lpf_pt1_reset(lpf_pt1_t *f, float value){
    f->state = value;
}
float lpf_pt1_update(lpf_pt1_t *f, float input){
    f->state += f->alpha *(input - f->state);
    return f->state;
}