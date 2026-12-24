#include <estimator.h>
void estimator_init(estimator_t *est, float kp, float ki){
    est->kp = kp;
    est->ki = ki;
    estimator_reset(est);
}
void estimator_reset(estimator_t *est){
    est->q.w = 1.0f;
    est->q.x = 0.0f;
    est->q.y = 0.0f;
    est->q.z = 0.0f;
    est->integral_fb.x = 0.0f;
    est->integral_fb.y = 0.0f;
    est->integral_fb.z = 0.0f;
}
void estimator_update(estimator_t *est,  vec3_t gyro_rad_s, vec3_t accel, float dt){
    float gx = gyro_rad_s.x;
    float gy = gyro_rad_s.y;
    float gz = gyro_rad_s.z;

    float qw = est->q.w;
    float qx = est->q.x;
    float qy = est->q.y;
    float qz = est->q.z;

    float acc_norm = sqrtf(powf(accel.x,2.0f)+powf(accel.y,2.0f)+powf(accel.z, 2.0f));
    if(acc_norm > 1e-6f){
        float inv_norm = 1.0f/acc_norm;
        float ax = accel.x * inv_norm;
        float ay = accel.y * inv_norm;
        float az = accel.z * inv_norm;

        float vx = 2.0f * (qx*qz - qw*qy);
        float vy = 2.0f * (qw*qx + qy*qz);
        float vz = qw*qw - qx*qx - qy*qy + qz*qz;
        
        float ex = (ay*vz-az*vy);
        float ey = (az*vx-ax*vz);
        float ez = (ax*vy-ay*vx);

        if(est->ki > 0.0f){
            est->integral_fb.x += est->ki * ex * dt;
            est->integral_fb.y += est->ki * ey * dt;
            est->integral_fb.z += est->ki * ez * dt;
            gx += est->integral_fb.x;
            gy += est->integral_fb.y;
            gz += est->integral_fb.z;
        }
        gx += est->kp * ex;
        gy += est->kp * ey;
        gz += est->kp * ez;
    }

        float half_dt = 0.5f*dt;
        est->q.w += (-qx * gx - qy * gy - qz * gz) * half_dt;
        est->q.x += ( qw * gx + qy * gz - qz * gy) * half_dt;
        est->q.y += ( qw * gy - qx * gz + qz * gx) * half_dt;
        est->q.z += ( qw * gz + qx * gy - qy * gx) * half_dt;
         
        quat_normalise(&est->q);

    }

euler_t estimator_get_euler(estimator_t *est) {
    return quat_to_euler(&(est->q));
}
