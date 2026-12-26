#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include <math_utils.h>
#include <quarternion.h>

typedef struct {
    quat_t q;
    vec3_t integral_fb;
    float kp;
    float ki;
} estimator_t;
void estimator_init(estimator_t *est, float kp, float ki);
void estimator_reset(estimator_t *est);
void estimator_update(estimator_t *est, vec3_t gyro_rad_s, vec3_t accel, float dt);
euler_t estimator_get_euler(estimator_t *est);

#endif