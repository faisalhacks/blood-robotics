import math
import time


def clamp_f64(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def pid_step(cfg, state, setpoint: float, measurement: float, dt: float):
    kp, ki, kd, output_min, output_max, integral_min, integral_max = cfg
    integral, prev_measurement, initialized = state
    if dt <= 0.0:
        return clamp_f64(0.0, output_min, output_max), state
    err = setpoint - measurement
    next_integral = clamp_f64(integral + err * dt, integral_min, integral_max)
    deriv = -(measurement - prev_measurement) / dt if initialized else 0.0
    raw_out = kp * err + ki * next_integral + kd * deriv
    out = clamp_f64(raw_out, output_min, output_max)
    return out, (next_integral, measurement, True)


def diff_drive_ik(wheel_base: float, max_wheel_speed: float, linear: float, angular: float):
    half_base = wheel_base * 0.5
    raw_left = linear - angular * half_base
    raw_right = linear + angular * half_base
    max_mag = abs(raw_left) if abs(raw_left) > abs(raw_right) else abs(raw_right)
    if max_wheel_speed > 0.0 and max_mag > max_wheel_speed:
        scale = max_wheel_speed / max_mag
        return raw_left * scale, raw_right * scale
    return raw_left, raw_right


def diff_drive_fk(wheel_base: float, left: float, right: float):
    linear = (left + right) * 0.5
    angular = (right - left) / wheel_base if wheel_base > 0.0 else 0.0
    return linear, angular


def integrate_pose(x: float, y: float, theta: float, linear: float, angular: float, dt: float):
    if dt <= 0.0:
        return x, y, theta
    d_theta = angular * dt
    mid_theta = theta + d_theta * 0.5
    s = math.sin(mid_theta)
    c = math.cos(mid_theta)
    return x + linear * c * dt, y + linear * s * dt, theta + d_theta


def run_loop(iters: int):
    pid_cfg = (2.0, 0.5, 0.1, -10.0, 10.0, -5.0, 5.0)
    wheel_base = 0.4
    max_wheel_speed = 5.0
    dt = 0.05
    pid = (0.0, 0.0, False)
    x = 0.0
    y = 0.0
    theta = 0.0

    t0 = time.perf_counter_ns()
    for i in range(iters):
        target = 5.0 + float(i & 255) * 0.01
        v_cmd, pid = pid_step(pid_cfg, pid, target, x, dt)
        w_cmd = 0.25 * (target - x)
        left, right = diff_drive_ik(wheel_base, max_wheel_speed, v_cmd, w_cmd)
        linear, angular = diff_drive_fk(wheel_base, left, right)
        x, y, theta = integrate_pose(x, y, theta, linear, angular, dt)
    elapsed_ns = time.perf_counter_ns() - t0
    return elapsed_ns, x + y + theta


def main():
    iters = 1_000_000
    run_loop(10_000)
    elapsed_ns, checksum = run_loop(iters)
    ns_per_tick = elapsed_ns / iters
    m_ticks_per_sec = iters / (elapsed_ns * 1.0e-3)
    print(
        f"lang=python3 iters={iters} elapsed_ns={elapsed_ns} "
        f"ns_per_tick={ns_per_tick:.4f} m_ticks_per_sec={m_ticks_per_sec:.4f} "
        f"checksum={checksum:.15g}"
    )


if __name__ == "__main__":
    main()
