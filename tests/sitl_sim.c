/* tests/sitl_sim.c */
#include <stdio.h>
#include <math.h>
#include <stdbool.h>

#include "math_utils.h"
#include "quarternion.h"
#include "estimator.h"
#include "controller.h"
#include "mixer.h"
#include "state_machine.h"

/* ---------------- Simple Quadrotor Physics Model (FLU) ---------------- */
typedef struct {
    quat_t q;          // True attitude (body -> world)
    vec3_t omega;      // True body angular rates (rad/s)
    float  Ix, Iy, Iz; // Moments of inertia (kg*m^2)
    float  arm_len;    // Moment arm (m)
    float  max_thrust; // Max thrust per motor (N)
    float  yaw_ratio;  // Torque-to-thrust ratio (m)
} quad_sim_t;

static void sim_init(quad_sim_t *s, float init_roll_deg) {
    float hr = init_roll_deg * DEG_TO_RAD * 0.5f;
    s->q = (quat_t){ cosf(hr), sinf(hr), 0.0f, 0.0f };
    s->omega = (vec3_t){ 0.0f, 0.0f, 0.0f };

    // Typical 5-inch / 1.2 kg quadrotor inertia
    s->Ix = 0.015f;
    s->Iy = 0.015f;
    s->Iz = 0.028f;
    s->arm_len    = 0.16f;
    s->max_thrust = 6.0f;
    s->yaw_ratio  = 0.02f;
}

static void sim_step(quad_sim_t *s, motor_cmd_t m, float dt) {
    // Convert normalized motor commands (0..1) to thrusts (N)
    float t_fl = m.m_fl * s->max_thrust;
    float t_fr = m.m_fr * s->max_thrust;
    float t_rl = m.m_rl * s->max_thrust;
    float t_rr = m.m_rr * s->max_thrust;

    // Torques matching mixer.c FLU convention + small aerodynamic damping
    float tau_x = s->arm_len * ((t_fl + t_rl) - (t_fr + t_rr)) - 0.01f * s->omega.x;
    float tau_y = s->arm_len * ((t_rl + t_rr) - (t_fl + t_fr)) - 0.01f * s->omega.y;
    float tau_z = s->yaw_ratio * ((t_fl + t_rr) - (t_fr + t_rl)) - 0.01f * s->omega.z;

    // Angular acceleration (Euler's rigid-body equations)
    float wx = s->omega.x, wy = s->omega.y, wz = s->omega.z;
    float alpha_x = (tau_x - (s->Iz - s->Iy) * wy * wz) / s->Ix;
    float alpha_y = (tau_y - (s->Ix - s->Iz) * wz * wx) / s->Iy;
    float alpha_z = (tau_z - (s->Iy - s->Ix) * wx * wy) / s->Iz;

    s->omega.x += alpha_x * dt;
    s->omega.y += alpha_y * dt;
    s->omega.z += alpha_z * dt;

    // Integrate true attitude quaternion
    float half_dt = 0.5f * dt;
    quat_t q = s->q;
    s->q.w += (-q.x * wx - q.y * wy - q.z * wz) * half_dt;
    s->q.x += ( q.w * wx + q.y * wz - q.z * wy) * half_dt;
    s->q.y += ( q.w * wy - q.x * wz + q.z * wx) * half_dt;
    s->q.z += ( q.w * wz + q.x * wy - q.y * wx) * half_dt;
    quat_normalise(&s->q);
}

// Synthetic IMU: body-frame gyro + gravity vector rotated into body frame
static void sim_read_imu(const quad_sim_t *s, vec3_t *gyro_out, vec3_t *accel_out) {
    *gyro_out = s->omega;

    // Rotate world +Z gravity (0, 0, 1g) into body frame
    quat_t q = s->q;
    accel_out->x = 2.0f * (q.x * q.z - q.w * q.y);
    accel_out->y = 2.0f * (q.w * q.x + q.y * q.z);
    accel_out->z = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;
}

/* ---------------- Main 1 kHz SITL Loop ---------------- */
int main(void) {
    const float dt = 0.001f; // 1 kHz
    const int total_steps = 5500; // 5.5 seconds

    quad_sim_t      sim;
    estimator_t     est;
    controller_t    ctrl;
    state_machine_t sm;

    sim_init(&sim, 20.0f); // Start tilted at +20 deg roll
    estimator_init(&est, 2.0f, 0.01f);
    controller_init(&ctrl, dt);
    state_machine_init(&sm);

    // Pre-seed estimator to match initial tilt (simulating boot convergence)
    est.q = sim.q;

    FILE *csv = fopen("sitl_log.csv", "w");
    if (csv) {
        fprintf(csv, "time_s,state,sp_roll_deg,est_roll_deg,true_roll_deg,m_fl,m_fr\n");
    }

    printf("Time(s) | State    | SP_Roll | True_Roll | Est_Roll | M_FL  | M_FR\n");
    printf("--------+----------+---------+-----------+----------+-------+------\n");

    for (int i = 0; i <= total_steps; i++) {
        float t = i * dt;

        // 1. Read synthetic IMU
        vec3_t gyro, accel;
        sim_read_imu(&sim, &gyro, &accel);

        // 2. Attitude Estimation
        estimator_update(&est, gyro, accel, dt);
        euler_t est_att  = estimator_get_euler(&est);
        euler_t true_att = quat_to_euler(&sim.q);

        // 3. Scripted Pilot Inputs
        bool arm_sw = (t >= 0.1f);
        bool rc_ok  = (t < 5.0f);
        ctrl_setpoint_t sp = { 0.0f, 0.0f, 0.0f, 0.55f };

        if (t < 0.2f) {
            sp.throttle = 0.0f; // Low throttle to pass pre-arm check
        } else if (t >= 2.0f && t < 4.0f) {
            sp.roll = 15.0f * DEG_TO_RAD; // +15 deg roll step
        }

        // 4. State Machine
        sm_input_t sm_in = {
            .arm_switch = arm_sw,
            .rc_healthy = rc_ok,
            .throttle   = sp.throttle,
            .attitude   = est_att
        };
        flight_state_t st = state_machine_update(&sm, sm_in);

        // 5. Cascaded Controller + Ground Reset
        if (state_machine_should_reset_pid(&sm, sp.throttle)) {
            controller_reset(&ctrl);
        }
        ctrl_output_t ctrl_out = controller_update(&ctrl, CTRL_MODE_ANGLE, sp, est_att, gyro, dt);

        // 6. Motor Mixer
        motor_cmd_t motors = mix_quad_x(ctrl_out, state_machine_is_armed(&sm), 0.05f);

        // 7. Step Physics
        sim_step(&sim, motors, dt);

        // Log every 10 ms (100 Hz) to CSV
        if (csv && (i % 10 == 0)) {
            fprintf(csv, "%.3f,%d,%.2f,%.2f,%.2f,%.3f,%.3f\n",
                    t, (int)st, sp.roll * RAD_TO_DEG,
                    est_att.roll * RAD_TO_DEG, true_att.roll * RAD_TO_DEG,
                    motors.m_fl, motors.m_fr);
        }

        // Print terminal summary every 0.25 s
        if (i % 250 == 0) {
            const char *st_str = (st == STATE_ARMED) ? "ARMED" :
                                 (st == STATE_FAILSAFE) ? "FAILSAFE" : "DISARMED";
            printf("%7.2f | %-8s | %7.2f | %9.2f | %8.2f | %5.3f | %5.3f\n",
                   t, st_str, sp.roll * RAD_TO_DEG,
                   true_att.roll * RAD_TO_DEG, est_att.roll * RAD_TO_DEG,
                   motors.m_fl, motors.m_fr);
        }
    }

    if (csv) fclose(csv);
    printf("\nSaved full 100 Hz telemetry to sitl_log.csv\n");
    return 0;
}