#include <quarternion.h>

void quat_normalise(quat_t *q){
    float norm_q = sqrtf(powf(q->w,2.0f)+powf(q->x,2.0f)+powf(q->y,2.0f)+powf(q->z,2.0f));
    if(norm_q < THRES){
        q->w = 1.0f;
        q->x = 0.0f;
        q->y = 0.0f;
        q->z = 0.0f;
        return ;
    }
    float inv = 1.0f/norm_q;
    q->w *= inv; q->x *= inv; 
    q->y *= inv; q->z *= inv;
}
quat_t quat_multiply(quat_t* a, quat_t* b){
    quat_t r;
    r.w = a->w*b->w - a->x*b->x + a->y*b->y -a->z*b->z;
    r.x = a->w*b->x + a->x*b->w + a->y*b->z -a->z*b->y;
    r.y = a->w*b->y - a->x*b->z + a->y*b->w +a->z*b->x;
    r.z = a->w*b->z + a->x*b->y - a->y*b->x +a->z*b->w;

    return r;
}
euler_t quat_to_euler(quat_t* q){
    euler_t e;
    
    float sinr_cosp = 2.0f * (q->w*q->x + q->y*q->z);
    float cosr_cosp = 1.0f - 2.0f * (q->x*q->x + q->y*q->y);
    e.roll = atan2f(sinr_cosp, cosr_cosp);

    float sinp = clampf(2.0f * (q->w * q->y - q->z * q->x), -1.0f, 1.0f);
    e.pitch = asinf(sinp);
    
    float siny_cosp = 2.0f * (q->w * q->z + q->x*q->y);
    float cosy_cosp = 1.0f - 2.0f * (q->y*q->y + q->z*q->z);
    e.yaw = atan2f(siny_cosp, cosy_cosp);

    return e;
}
