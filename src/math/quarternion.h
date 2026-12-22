#ifndef QUARTERNION_H
#define QUARTERNION_H
#include <math_utils.h>
#define THRES 1e-6f
typedef struct {
    float w,
    x,
    y,
    z;
} quat_t;
typedef struct {
    float roll,
    pitch,
    yaw;
} euler_t;

void quat_normalise(quat_t *q);
quat_t quat_multiply(quat_t* a, quat_t* b);
euler_t quat_to_euler(quat_t *q);
#endif