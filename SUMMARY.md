# Repose Benchmark Performance Trajectory

- **System:** `macos-arm64` (Apple M1 (Virtual))
- **Span:** `v0.8.2 (fe96818f)` (2026-11-05) → `v0.10.0 (ecb3301c)` (2026-12-12) across **8** recorded run(s)
- **Benchmarked operations:** 22 → **50** (45/50 under 1 ms, 15 sub-microsecond)
- **Overall trajectory (geomean over 22 shared benchmarks):** **1.87x** (faster)

## Subsystem Trajectory (Baseline → Latest)

| Subsystem | Shared Ops | Geomean Speedup |
|---|---:|---:|
| `trajectory` | 5 | **3.49x** |
| `kinematics` | 6 | **3.15x** |
| `planning` | 7 | **1.22x** |
| `collision` | 4 | **0.82x** |

## Headline Speedups

| Benchmark | Baseline | Latest | Speedup | Delta |
|---|---:|---:|---:|---:|
| `trajectory / parameterize_profile / Trapezoidal` | 230 µs | 42.8 µs | **5.38x** | -81.4% |
| `trajectory / parameterize_profile / Cubic` | 200 µs | 39.5 µs | **5.07x** | -80.3% |
| `trajectory / parameterize_profile / SCurve` | 326 µs | 65.3 µs | **4.98x** | -79.9% |
| `kinematics / body_jacobian` | 1.12 µs | 333 ns | **3.38x** | -70.4% |
| `kinematics / geometric_jacobian` | 1.01 µs | 302 ns | **3.35x** | -70.2% |
| `kinematics / forward_frames` | 984 ns | 299 ns | **3.29x** | -69.6% |
| `kinematics / forward_kinematics` | 937 ns | 289 ns | **3.25x** | -69.2% |
| `kinematics / differential_ik` | 1.79 µs | 630 ns | **2.84x** | -64.8% |

## Latest Change Impact (`v0.10.0 (b814164c)` → `v0.10.0 (ecb3301c)`)

> feat(cli): publish lean repose-cli with built-in template rendering (#76)

Geomean across 50 shared benchmarks: **0.70x** (+0 new benchmark(s)).
- Top gains: `setpoint_mux_blend_1khz` (2.47x), `forward_kinematics` (1.26x), `forward_frames` (1.26x)
- Notable slowdowns (>5%): `check_configuration_scene` (+283.9%), `controller_effort_hold_brake` (+237.0%), `check_configuration_self` (+232.7%)

## Full Benchmark Comparison

| Group | Benchmark | Baseline | Latest | Speedup | Delta |
|---|---|---:|---:|---:|---:|
| `collision` | `check_configuration_scene` | 3.04 µs | 2.96 µs | 1.03x | -2.7% |
| `collision` | `check_configuration_self` | 656 ns | 1.44 µs | 0.46x | +119.2% |
| `collision` | `is_configuration_collision_free_scene` | 994 ns | 1.04 µs | 0.96x | +4.7% |
| `collision` | `is_segment_collision_free_scene` | 74.4 µs | 72.1 µs | 1.03x | -3.1% |
| `controller` | `controller_effort_hold_brake` | — | 1.67 µs | — | — |
| `controller` | `controller_effort_model_based` | — | 1.69 µs | — | — |
| `controller` | `controller_effort_pd` | — | 203 ns | — | — |
| `controller` | `controller_position_rate_limited` | — | 312 ns | — | — |
| `kinematics` | `body_jacobian` | 1.12 µs | 333 ns | 3.38x | -70.4% |
| `kinematics` | `coriolis_matrix` | — | 2.00 µs | — | — |
| `kinematics` | `differential_ik` | 1.79 µs | 630 ns | 2.84x | -64.8% |
| `kinematics` | `forward_dynamics` | — | 1.28 µs | — | — |
| `kinematics` | `forward_frames` | 984 ns | 299 ns | 3.29x | -69.6% |
| `kinematics` | `forward_kinematics` | 937 ns | 289 ns | 3.25x | -69.2% |
| `kinematics` | `geometric_jacobian` | 1.01 µs | 302 ns | 3.35x | -70.2% |
| `kinematics` | `gravity_compensation` | — | 1.52 µs | — | — |
| `kinematics` | `inertial_regressor` | — | 2.87 µs | — | — |
| `kinematics` | `inverse_dynamics` | — | 468 ns | — | — |
| `kinematics` | `inverse_kinematics_dls` | 30.9 µs | 10.9 µs | 2.84x | -64.7% |
| `kinematics` | `mass_matrix` | — | 807 ns | — | — |
| `monitor` | `monitor_overhead_raw_check` | — | 1.45 µs | — | — |
| `monitor` | `monitor_overhead_with_monitor` | — | 468 ns | — | — |
| `planning` | `plan / AStar` | 18.5 ms | 10.6 ms | 1.74x | -42.7% |
| `planning` | `plan / Direct` | 6.92 µs | 7.08 µs | 0.98x | +2.4% |
| `planning` | `plan / PathOptimizer` | 27.4 ms | 18.8 ms | 1.46x | -31.6% |
| `planning` | `plan / Prm` | 72.0 ms | 49.0 ms | 1.47x | -32.0% |
| `planning` | `plan / RrtConnect` | 177 µs | 200 µs | 0.89x | +12.6% |
| `planning` | `plan / RrtStar` | 3.15 ms | 3.91 ms | 0.80x | +24.3% |
| `planning` | `plan / Stomp` | 30.0 ms | 20.1 ms | 1.50x | -33.1% |
| `planning` | `plan_cartesian` | — | 190 µs | — | — |
| `planning` | `plan_constrained_rrt_connect` | — | 465 µs | — | — |
| `planning` | `plan_pose_goal` | — | 34.6 µs | — | — |
| `policy_rl` | `action_chunk_replace` | — | 47.5 ns | — | — |
| `policy_rl` | `action_chunk_temporal_ensemble` | — | 234 ns | — | — |
| `policy_rl` | `cartesian_action_vla` | — | 2.47 µs | — | — |
| `policy_rl` | `chunk_policy_infer_4_3_2` | — | 2.50 µs | — | — |
| `policy_rl` | `joint_action_delta` | — | 260 ns | — | — |
| `policy_rl` | `joint_reach_observation` | — | 87.5 ns | — | — |
| `policy_rl` | `policy_infer_linear_24_6` | — | 4.21 µs | — | — |
| `safety` | `safety_shield_braking_lookahead` | — | 2.12 µs | — | — |
| `safety` | `safety_shield_clear` | — | 1.32 µs | — | — |
| `trajectory` | `blend_and_time_cartesian_path` | — | 484 µs | — | — |
| `trajectory` | `follow_trajectory_1khz` | — | 598 µs | — | — |
| `trajectory` | `parameterize_profile / Cubic` | 200 µs | 39.5 µs | 5.07x | -80.3% |
| `trajectory` | `parameterize_profile / MinimumJerk` | 124 µs | 54.6 µs | 2.27x | -55.9% |
| `trajectory` | `parameterize_profile / SCurve` | 326 µs | 65.3 µs | 4.98x | -79.9% |
| `trajectory` | `parameterize_profile / Trapezoidal` | 230 µs | 42.8 µs | 5.38x | -81.4% |
| `trajectory` | `sample_quintic_1khz` | 1.36 ms | 819 µs | 1.66x | -39.9% |
| `trajectory` | `setpoint_mux_blend_1khz` | — | 21.9 µs | — | — |
| `trajectory` | `setpoint_mux_passthrough` | — | 69.3 ns | — | — |

