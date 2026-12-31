#define _POSIX_C_SOURCE 199309L
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

typedef struct {
    double kp;
    double ki;
    double kd;
    double output_min;
    double output_max;
    double integral_min;
    double integral_max;
} PidConfig;

typedef struct {
    double integral;
    double prev_measurement;
    bool initialized;
} PidState;

typedef struct {
    double wheel_base;
    double max_wheel_speed;
} DiffDriveConfig;

typedef struct {
    double left;
    double right;
} WheelVelocities;

typedef struct {
    double linear;
    double angular;
} Twist2D;

typedef struct {
    double x;
    double y;
    double theta;
} Pose2D;

static inline double clamp_f64(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline double abs_f64(double x) {
    return x < 0.0 ? -x : x;
}

static inline double pid_step(PidConfig cfg, PidState state, double setpoint, double measurement, double dt, PidState *next_state) {
    if (dt <= 0.0) {
        *next_state = state;
        return clamp_f64(0.0, cfg.output_min, cfg.output_max);
    }
    double err = setpoint - measurement;
    double next_integral = clamp_f64(state.integral + err * dt, cfg.integral_min, cfg.integral_max);
    double deriv = state.initialized ? -(measurement - state.prev_measurement) / dt : 0.0;
    double raw_out = cfg.kp * err + cfg.ki * next_integral + cfg.kd * deriv;
    double out = clamp_f64(raw_out, cfg.output_min, cfg.output_max);
    next_state->integral = next_integral;
    next_state->prev_measurement = measurement;
    next_state->initialized = true;
    return out;
}

static inline WheelVelocities diff_drive_ik(DiffDriveConfig cfg, Twist2D twist) {
    double half_base = cfg.wheel_base * 0.5;
    double raw_left = twist.linear - twist.angular * half_base;
    double raw_right = twist.linear + twist.angular * half_base;
    double max_mag = abs_f64(raw_left) > abs_f64(raw_right) ? abs_f64(raw_left) : abs_f64(raw_right);
    if (cfg.max_wheel_speed > 0.0 && max_mag > cfg.max_wheel_speed) {
        double scale = cfg.max_wheel_speed / max_mag;
        return (WheelVelocities){ raw_left * scale, raw_right * scale };
    }
    return (WheelVelocities){ raw_left, raw_right };
}

static inline Twist2D diff_drive_fk(DiffDriveConfig cfg, WheelVelocities wheels) {
    double linear = (wheels.left + wheels.right) * 0.5;
    double angular = cfg.wheel_base > 0.0 ? (wheels.right - wheels.left) / cfg.wheel_base : 0.0;
    return (Twist2D){ linear, angular };
}

static inline Pose2D integrate_pose(Pose2D pose, Twist2D twist, double dt) {
    if (dt <= 0.0) {
        return pose;
    }
    double d_theta = twist.angular * dt;
    double mid_theta = pose.theta + d_theta * 0.5;
    double s = sin(mid_theta);
    double c = cos(mid_theta);
    return (Pose2D){
        pose.x + twist.linear * c * dt,
        pose.y + twist.linear * s * dt,
        pose.theta + d_theta
    };
}

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static double run_loop(uint64_t iters, uint64_t *elapsed_ns) {
    PidConfig pid_cfg = { 2.0, 0.5, 0.1, -10.0, 10.0, -5.0, 5.0 };
    DiffDriveConfig drive_cfg = { 0.4, 5.0 };
    double dt = 0.05;
    PidState pid = { 0.0, 0.0, false };
    Pose2D pose = { 0.0, 0.0, 0.0 };

    uint64_t t0 = now_ns();
    for (uint64_t i = 0; i < iters; i++) {
        double target = 5.0 + (double)(i & 255ULL) * 0.01;
        PidState next_pid;
        double v_cmd = pid_step(pid_cfg, pid, target, pose.x, dt, &next_pid);
        double w_cmd = 0.25 * (target - pose.x);
        WheelVelocities wheels = diff_drive_ik(drive_cfg, (Twist2D){ v_cmd, w_cmd });
        Twist2D twist = diff_drive_fk(drive_cfg, wheels);
        pose = integrate_pose(pose, twist, dt);
        pid = next_pid;
    }
    *elapsed_ns = now_ns() - t0;
    return pose.x + pose.y + pose.theta;
}

int main(void) {
    const uint64_t iters = 1000000ULL;
    uint64_t warm_ns = 0;
    volatile double warm_chk = run_loop(10000ULL, &warm_ns);
    (void)warm_chk;

    uint64_t elapsed_ns = 0;
    double checksum = run_loop(iters, &elapsed_ns);
    double ns_per_tick = (double)elapsed_ns / (double)iters;
    double m_ticks_per_sec = (double)iters / ((double)elapsed_ns * 1.0e-3);
    printf("lang=c_clang_o3 iters=%llu elapsed_ns=%llu ns_per_tick=%.4f m_ticks_per_sec=%.4f checksum=%.15g\n",
           (unsigned long long)iters,
           (unsigned long long)elapsed_ns,
           ns_per_tick,
           m_ticks_per_sec,
           checksum);
    return 0;
}
