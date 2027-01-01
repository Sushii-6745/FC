#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <fcntl.h>
#include <arpa/inet.h>

#include "math_utils.h"
#include "quarternion.h"
#include "estimator.h"

#define DT          0.0025f   // 400 Hz physics & control loop
#define GRAVITY     9.81f
#define MASS        1.0f
#define ARM_L       0.22f
#define MAX_THRUST  5.0f      // N per motor (4*5 = 20N -> 2:1 thrust-to-weight)
#define K_YAW       0.08f
#define DRAG_LIN    0.25f

// Inertia tensor (diagonal)
static const float Ix = 0.015f, Iy = 0.015f, Iz = 0.025f;

typedef struct {
    float px, py, pz;
    float vx, vy, vz;
    float qw, qx, qy, qz;
    float wx, wy, wz;         // True body angular rates (rad/s)
    float motors[4];          // Actual motor states (with lag)
} quad_state_t;

static float rand_gauss(float std) {
    float u1 = ((float)rand() + 1.0f) / ((float)RAND_MAX + 1.0f);
    float u2 = ((float)rand() + 1.0f) / ((float)RAND_MAX + 1.0f);
    return std * sqrtf(-2.0f * logf(u1)) * cosf(2.0f * 3.14159265f * u2);
}

// static float clampf(float v, float lo, float hi) {
//     return v < lo ? lo : (v > hi ? hi : v);
// }

static void quat_to_rot(float w, float x, float y, float z, float R[3][3]) {
    R[0][0] = 1 - 2*(y*y + z*z); R[0][1] = 2*(x*y - w*z);     R[0][2] = 2*(x*z + w*y);
    R[1][0] = 2*(x*y + w*z);     R[1][1] = 1 - 2*(x*x + z*z); R[1][2] = 2*(y*z - w*x);
    R[2][0] = 2*(x*z - w*y);     R[2][1] = 2*(y*z + w*x);     R[2][2] = 1 - 2*(x*x + y*y);
}

static void quat_to_euler1(float w, float x, float y, float z, float *roll, float *pitch) {
    *roll  = atan2f(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y));
    float sinp = clampf(2.0f*(w*y - z*x), -1.0f, 1.0f);
    *pitch = asinf(sinp);
}

static void reset_sim(quad_state_t *s, estimator_t *est) {
    memset(s, 0, sizeof(*s));
    s->qw = 1.0f;
    s->pz = 0.0f;
    estimator_init(est, 1.5f, 0.02f);
}

// --- Cascaded Angle -> Rate PID + Quad-X Mixer ---
// (Swap this function with your controller.c call once you want to test your own gains)
static void compute_control(const estimator_t *est, vec3_t gyro,
                            float pz, float vz,
                            float roll_sp, float pitch_sp, float yaw_rate_sp, float alt_sp,
                            float cmd[4]) {
    float roll, pitch;
    quat_to_euler1(est->q.w, est->q.x, est->q.y, est->q.z, &roll, &pitch);

    // Outer loop: Angle P -> target angular rates
    float kp_ang = 4.5f;
    float wx_sp = kp_ang * (roll_sp  - roll);
    float wy_sp = kp_ang * (pitch_sp - pitch);

    // Inner loop: Rate P (add I/D from your controller.c if desired)
    float kp_rate = 0.14f;
    float kp_yaw  = 0.25f;
    float u_roll  = kp_rate * (wx_sp - gyro.x);
    float u_pitch = kp_rate * (wy_sp - gyro.y);
    float u_yaw   = kp_yaw  * (yaw_rate_sp - gyro.z);

    // Simple Altitude PD (hover throttle ~ 0.49)
    float hover = (MASS * GRAVITY) / (4.0f * MAX_THRUST);
    float u_thr = hover + 0.35f * (alt_sp - pz) - 0.25f * vz;
    u_thr = clampf(u_thr, 0.0f, 0.90f);

    // Quad-X Mixer: M1=FR(CCW), M2=FL(CW), M3=RL(CCW), M4=RR(CW)
    cmd[0] = clampf(u_thr - u_roll - u_pitch + u_yaw, 0.0f, 1.0f);
    cmd[1] = clampf(u_thr + u_roll - u_pitch - u_yaw, 0.0f, 1.0f);
    cmd[2] = clampf(u_thr + u_roll + u_pitch + u_yaw, 0.0f, 1.0f);
    cmd[3] = clampf(u_thr - u_roll + u_pitch - u_yaw, 0.0f, 1.0f);
}

int main(void) {
    // UDP TX socket -> Python visualizer (port 5005)
    int tx_sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in tx_addr = {0};
    tx_addr.sin_family = AF_INET;
    tx_addr.sin_port = htons(5005);
    inet_pton(AF_INET, "127.0.0.1", &tx_addr.sin_addr);

    // UDP RX socket <- Python keyboard commands (port 5006, non-blocking)
    int rx_sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in rx_addr = {0};
    rx_addr.sin_family = AF_INET;
    rx_addr.sin_port = htons(5006);
    rx_addr.sin_addr.s_addr = INADDR_ANY;
    bind(rx_sock, (struct sockaddr*)&rx_addr, sizeof(rx_addr));
    fcntl(rx_sock, F_SETFL, O_NONBLOCK);

    quad_state_t s;
    estimator_t est;
    reset_sim(&s, &est);

    float roll_sp = 0.0f, pitch_sp = 0.0f, yaw_rate_sp = 0.0f, alt_sp = 1.2f;
    float cmd[4] = {0};
    int step = 0;

    printf("SITL running at 400 Hz -> streaming to UDP 127.0.0.1:5005\n");

    while (1) {
        // 1. Poll keyboard setpoints from Python
        char rx_buf[128];
        ssize_t n = recv(rx_sock, rx_buf, sizeof(rx_buf) - 1, 0);
        if (n > 0) {
            rx_buf[n] = '\0';
            int kick = 0, reset = 0;
            if (sscanf(rx_buf, "%f,%f,%f,%f,%d,%d",
                       &roll_sp, &pitch_sp, &yaw_rate_sp, &alt_sp, &kick, &reset) == 6) {
                if (reset) reset_sim(&s, &est);
                if (kick) { s.wx += 2.5f; s.wy -= 2.0f; } // Wind/tilt impulse
            }
        }

        // 2. Motor lag (tau ~ 25ms)
        float alpha_m = DT / (0.025f + DT);
        float T[4];
        for (int i = 0; i < 4; i++) {
            s.motors[i] += alpha_m * (cmd[i] - s.motors[i]);
            T[i] = s.motors[i] * MAX_THRUST;
        }

        // 3. Forces & torques in body frame
        float total_T = T[0] + T[1] + T[2] + T[3];
        float tau_x = ARM_L * ((T[1] + T[2]) - (T[0] + T[3]));
        float tau_y = ARM_L * ((T[2] + T[3]) - (T[0] + T[1]));
        float tau_z = K_YAW * ((T[0] + T[2]) - (T[1] + T[3]));

        float R[3][3];
        quat_to_rot(s.qw, s.qx, s.qy, s.qz, R);

        // Translational dynamics (world frame)
        float ax_w = (R[0][2] * total_T) / MASS - DRAG_LIN * s.vx;
        float ay_w = (R[1][2] * total_T) / MASS - DRAG_LIN * s.vy;
        float az_w = (R[2][2] * total_T) / MASS - GRAVITY - DRAG_LIN * s.vz;

        s.vx += ax_w * DT; s.vy += ay_w * DT; s.vz += az_w * DT;
        s.px += s.vx * DT; s.py += s.vy * DT; s.pz += s.vz * DT;

        // Ground plane constraint
        if (s.pz < 0.0f) {
            s.pz = 0.0f;
            if (s.vz < 0.0f) s.vz = 0.0f;
            s.vx *= 0.8f; s.vy *= 0.8f;
        }

        // Rotational dynamics (Euler's equations)
        float dwx = (tau_x - (Iz - Iy) * s.wy * s.wz) / Ix;
        float dwy = (tau_y - (Ix - Iz) * s.wz * s.wx) / Iy;
        float dwz = (tau_z - (Iy - Ix) * s.wx * s.wy) / Iz;
        s.wx += dwx * DT; s.wy += dwy * DT; s.wz += dwz * DT;

        // Integrate true quaternion
        float dqw = 0.5f * (-s.qx*s.wx - s.qy*s.wy - s.qz*s.wz);
        float dqx = 0.5f * ( s.qw*s.wx + s.qy*s.wz - s.qz*s.wy);
        float dqy = 0.5f * ( s.qw*s.wy - s.qx*s.wz + s.qz*s.wx);
        float dqz = 0.5f * ( s.qw*s.wz + s.qx*s.wy - s.qy*s.wx);
        s.qw += dqw * DT; s.qx += dqx * DT; s.qy += dqy * DT; s.qz += dqz * DT;
        float qn = sqrtf(s.qw*s.qw + s.qx*s.qx + s.qy*s.qy + s.qz*s.qz);
        s.qw /= qn; s.qx /= qn; s.qy /= qn; s.qz /= qn;

        // 4. Virtual MPU6050 (specific force in body frame + noise)
        float fz_w = az_w + GRAVITY;
        vec3_t accel_meas = {
            (R[0][0]*ax_w + R[1][0]*ay_w + R[2][0]*fz_w) / GRAVITY + rand_gauss(0.02f),
            (R[0][1]*ax_w + R[1][1]*ay_w + R[2][1]*fz_w) / GRAVITY + rand_gauss(0.02f),
            (R[0][2]*ax_w + R[1][2]*ay_w + R[2][2]*fz_w) / GRAVITY + rand_gauss(0.02f)
        };
        vec3_t gyro_meas = {
            s.wx + rand_gauss(0.005f),
            s.wy + rand_gauss(0.005f),
            s.wz + rand_gauss(0.005f)
        };

        // 5. Run YOUR Mahony estimator + controller
        estimator_update(&est, gyro_meas, accel_meas, DT);
        compute_control(&est, gyro_meas, s.pz, s.vz,
                        roll_sp, pitch_sp, yaw_rate_sp, alt_sp, cmd);

        // 6. Stream state to Python at 50 Hz (every 8 steps)
        if (++step % 8 == 0) {
            char tx_buf[256];
            int len = snprintf(tx_buf, sizeof(tx_buf),
                "%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f\n",
                s.px, s.py, s.pz, s.qw, s.qx, s.qy, s.qz,
                s.motors[0], s.motors[1], s.motors[2], s.motors[3]);
            sendto(tx_sock, tx_buf, len, 0, (struct sockaddr*)&tx_addr, sizeof(tx_addr));
        }

        usleep(2500);
    }
    return 0;
}
