# blood-robotics

Verified robotics control, kinematics, 2D waypoint navigation, and Hardware-in-the-Loop (HIL) simulation in pure [Blood](https://blood-lang.org/).

> **Status:** Experimental (`blood 0.0.28`, early pre-alpha). Zero external dependencies—clone and run `blood test` in seconds. 11/11 tests passing, 0 lint findings.

## Why Blood for Robotics?

1. **Formal Safety Proofs (`pkg/verify`):** Exhaustively model-check arming, E-stop, watchdog timeouts, and critical-battery failsafes at test time, with a `verify.breaks` mutation gate.
2. **Effect-Isolated Hardware-in-the-Loop (`needs` / `provide`):** Write your control and navigation loops once against `RobotHw`, then swap real Linux hardware drivers for deterministic in-memory physics (`SimRobotHw`) in tests and simulations.
3. **Zero-GC Deterministic Math & Navigation:** Discrete PID with anti-windup and derivative-on-measurement, 2D differential-drive forward/inverse kinematics, midpoint pose integration, and a pure-pursuit-style heading + distance waypoint follower.

## Modules

- [`safety.blood`](safety.blood) — `SafetyModel`, `SafetyState`, `SafetyAction`, exhaustive `verify` safety invariants, and a `verify.breaks` mutation gate.
- [`control.blood`](control.blood) — `PidConfig`, `PidState`, `pid_step`, `DiffDriveConfig`, `diff_drive_ik`, `diff_drive_fk`, `integrate_pose`, and `verify.property` bounds/round-trip tests.
- [`hil.blood`](hil.blood) — `RobotHw` service, `SimRobotHw` physics layer, `control_tick_x`, and closed-loop 1D HIL waypoint + E-stop tests.
- [`nav.blood`](nav.blood) — `Waypoint`, `NavConfig`, `NavState`, `normalize_angle`, `waypoint_distance`, `heading_error`, `nav_twist_cmd`, `nav_tick`, `MissionSummary`, `run_mission`, and 2D multi-waypoint + mid-mission E-stop tests.
- [`main.blood`](main.blood) — Runnable showcase (`entry: "blood_robotics.main"`) printing 1D calibration, a nominal 4-waypoint 2D square patrol mission, and a mid-mission E-stop abort summary.

## Quick Start

```sh
blood test
blood check
blood lint
blood run
```

## Case Study: Warehouse Patrol & E-Stop Failsafe

[`main.blood`](main.blood) runs a deterministic end-to-end HIL simulation against `SimRobotHw` combining three stages:
1. **1D approach calibration** via `control_tick_x` (`target x = 2.0 m`).
2. **Nominal 4-waypoint 2D square patrol** (`(2, 0) → (2, 2) → (0, 2) → (0, 0)`) at 20 Hz (`dt = 0.05 s`) using `nav_tick`.
3. **Mid-mission E-stop failsafe** on the exact same route with E-stop asserted at tick 40 — `SafetyModel` latches `.EStop`, de-energizes motors immediately, and halts the robot on tick 41.

```sh
blood run
```

```text
hello from blood_robotics
1D calibration (target x=2.0 m): reached x=1.9999949519634226 m

2D square patrol (4 waypoints):

[Nominal Mission]
  status:     COMPLETED
  mode:       AutoNav
  waypoints:  4/4
  ticks:      320
  final_pose: (x=-0.04018937837905325, y=0.14366779156099746, theta=4.985094974792986)
  path_len:   7.909189991318347 m
  max_speed:  1.5000000000000013 m/s

[E-Stop Injection (tick 40)]
  status:     HALTED (E-STOP)
  mode:       EStop
  waypoints:  0/4
  ticks:      41
  final_pose: (x=1.7061018270556503, y=0.0, theta=0.0)
  path_len:   1.7061018270556503 m
  max_speed:  1.5000000000000013 m/s
```

## Benchmarks

1,000,000 closed-loop control ticks (`pid_step` + `diff_drive_ik` + `diff_drive_fk` + `integrate_pose`, 10,000-tick warmup) with identical math and a checksum check (`1251.5167955268...`) to prevent dead-code elimination.

- **Machine:** `x86_64`, Intel Xeon Platinum 8581C @ 2.10 GHz (4 vCPUs, KVM)
- **Toolchains:** `blood 0.0.28`, `clang 18.1.3` (`-O3 -march=native -lm`), `python3 3.12.16`
- **Command:** `./bench/run_bench.sh` (sources in [`bench/`](bench/))

Median of 3 runs:

| Runtime | ns/tick | M ticks/sec | vs Python 3 | vs C (`clang -O3`) |
|---|---:|---:|---:|---:|
| **Blood (opt: `BLOOD_CPU=native --release --opt 3 --lto full`)** | **36.19** | **27.63** | **26.8× faster** | **0.96× (4.1% faster)** |
| C (`clang -O3 -march=native -lm`) | 37.67 | 26.54 | 25.8× faster | 1.00× |
| Blood (before: default `--release`) | 48.54 | 20.60 | 20.0× faster | 1.26× |
| Python 3 (`3.12.16`) | 971.40 | 1.03 | 1.0× | 25.8× |

What drove the speedup (`48.54` → `36.19 ns/tick`, `-25.4%`): native target codegen + full LTO (`BLOOD_CPU=native blood build --release --opt 3 --lto full`), plus minor cleanups in `control.blood` (deduplicating `abs_f64` in `diff_drive_ik` and replacing `/ dt` with `* (1.0 / dt)` in `pid_step`). The C `-O3 -march=native` baseline was left unchanged.

Checksum across all runs: Blood `1251.5167955268448`, C `1251.51679552671`, Python `1251.51679552685`.

