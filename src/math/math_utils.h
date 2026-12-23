#ifndef MATH_UTILS_H
#define MATH_UTILS_H

#include <math.h> //Includes the main math functions as well with the math_utils class

#define M_PI_F 3.14159265358979323846f
#define DEG_TO_RAD (M_PI_F/180.0f)
#define RAD_TO_DEG (180.0f/M_PI_F)

static inline float clampf(float value, float min_value, float max_value){
    if(value > max_value) return max_value;
    else if(value < min_value) return min_value;
    else return value;
}
typedef struct {
    float x,y,z;
}vec3_t;
#endif

