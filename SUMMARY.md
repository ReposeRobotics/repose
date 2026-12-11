# Repose Benchmark Performance Trajectory

- **System:** `macos-arm64` (Apple M1 (Virtual))
- **Span:** `v0.8.2 (fe96818f)` (2026-11-05) → `v0.10.0 (b814164c)` (2026-12-12) across **7** recorded run(s)
- **Benchmarked operations:** 22 → **50** (45/50 under 1 ms, 23 sub-microsecond)
- **Overall trajectory (geomean over 22 shared benchmarks):** **2.58x** (faster)

## Subsystem Trajectory (Baseline → Latest)

| Subsystem | Shared Ops | Geomean Speedup |
|---|---:|---:|
| `trajectory` | 5 | **7.77x** |
| `kinematics` | 6 | **2.53x** |
| `collision` | 4 | **1.66x** |
| `planning` | 7 | **1.54x** |

## Headline Speedups

| Benchmark | Baseline | Latest | Speedup | Delta |
|---|---:|---:|---:|---:|
| `trajectory / parameterize_profile / Trapezoidal` | 230 µs | 16.3 µs | **14.2x** | -92.9% |
| `trajectory / parameterize_profile / SCurve` | 326 µs | 23.2 µs | **14.0x** | -92.9% |
| `trajectory / parameterize_profile / Cubic` | 200 µs | 14.9 µs | **13.5x** | -92.6% |
| `trajectory / parameterize_profile / MinimumJerk` | 124 µs | 19.6 µs | **6.33x** | -84.2% |
| `collision / check_configuration_scene` | 3.04 µs | 770 ns | **3.95x** | -74.7% |
| `kinematics / geometric_jacobian` | 1.01 µs | 375 ns | **2.70x** | -63.0% |
| `kinematics / body_jacobian` | 1.12 µs | 417 ns | **2.70x** | -62.9% |
| `kinematics / forward_frames` | 984 ns | 376 ns | **2.62x** | -61.8% |

## Latest Change Impact (`v0.10.0 (e2bffe83)` → `v0.10.0 (b814164c)`)

> feat(cli): add `repose new` to create a robot app from the bridges template (#74)

Geomean across 50 shared benchmarks: **1.39x** (+0 new benchmark(s)).
- Top gains: `controller_effort_hold_brake` (3.28x), `controller_effort_model_based` (3.16x), `joint_action_delta` (2.96x)
- Notable slowdowns (>5%): `setpoint_mux_blend_1khz` (+138.4%), `forward_kinematics` (+27.4%), `forward_frames` (+26.8%)

## Full Benchmark Comparison

| Group | Benchmark | Baseline | Latest | Speedup | Delta |
|---|---|---:|---:|---:|---:|
| `collision` | `check_configuration_scene` | 3.04 µs | 770 ns | 3.95x | -74.7% |
| `collision` | `check_configuration_self` | 656 ns | 432 ns | 1.52x | -34.1% |
| `collision` | `is_configuration_collision_free_scene` | 994 ns | 895 ns | 1.11x | -9.9% |
| `collision` | `is_segment_collision_free_scene` | 74.4 µs | 64.4 µs | 1.15x | -13.4% |
| `controller` | `controller_effort_hold_brake` | — | 494 ns | — | — |
| `controller` | `controller_effort_model_based` | — | 536 ns | — | — |
| `controller` | `controller_effort_pd` | — | 79.4 ns | — | — |
| `controller` | `controller_position_rate_limited` | — | 116 ns | — | — |
| `kinematics` | `body_jacobian` | 1.12 µs | 417 ns | 2.70x | -62.9% |
| `kinematics` | `coriolis_matrix` | — | 1.96 µs | — | — |
| `kinematics` | `differential_ik` | 1.79 µs | 776 ns | 2.31x | -56.7% |
| `kinematics` | `forward_dynamics` | — | 1.28 µs | — | — |
| `kinematics` | `forward_frames` | 984 ns | 376 ns | 2.62x | -61.8% |
| `kinematics` | `forward_kinematics` | 937 ns | 364 ns | 2.57x | -61.1% |
| `kinematics` | `geometric_jacobian` | 1.01 µs | 375 ns | 2.70x | -63.0% |
| `kinematics` | `gravity_compensation` | — | 588 ns | — | — |
| `kinematics` | `inertial_regressor` | — | 2.83 µs | — | — |
| `kinematics` | `inverse_dynamics` | — | 578 ns | — | — |
| `kinematics` | `inverse_kinematics_dls` | 30.9 µs | 13.5 µs | 2.30x | -56.5% |
| `kinematics` | `mass_matrix` | — | 872 ns | — | — |
| `monitor` | `monitor_overhead_raw_check` | — | 533 ns | — | — |
| `monitor` | `monitor_overhead_with_monitor` | — | 541 ns | — | — |
| `planning` | `plan / AStar` | 18.5 ms | 8.33 ms | 2.22x | -54.9% |
| `planning` | `plan / Direct` | 6.92 µs | 7.00 µs | 0.99x | +1.2% |
| `planning` | `plan / PathOptimizer` | 27.4 ms | 16.6 ms | 1.65x | -39.6% |
| `planning` | `plan / Prm` | 72.0 ms | 39.6 ms | 1.82x | -45.0% |
| `planning` | `plan / RrtConnect` | 177 µs | 173 µs | 1.02x | -2.3% |
| `planning` | `plan / RrtStar` | 3.15 ms | 2.55 ms | 1.24x | -19.1% |
| `planning` | `plan / Stomp` | 30.0 ms | 12.2 ms | 2.46x | -59.4% |
| `planning` | `plan_cartesian` | — | 166 µs | — | — |
| `planning` | `plan_constrained_rrt_connect` | — | 141 µs | — | — |
| `planning` | `plan_pose_goal` | — | 11.2 µs | — | — |
| `policy_rl` | `action_chunk_replace` | — | 35.8 ns | — | — |
| `policy_rl` | `action_chunk_temporal_ensemble` | — | 196 ns | — | — |
| `policy_rl` | `cartesian_action_vla` | — | 927 ns | — | — |
| `policy_rl` | `chunk_policy_infer_4_3_2` | — | 1.96 µs | — | — |
| `policy_rl` | `joint_action_delta` | — | 207 ns | — | — |
| `policy_rl` | `joint_reach_observation` | — | 34.5 ns | — | — |
| `policy_rl` | `policy_infer_linear_24_6` | — | 1.45 µs | — | — |
| `safety` | `safety_shield_braking_lookahead` | — | 2.62 µs | — | — |
| `safety` | `safety_shield_clear` | — | 1.48 µs | — | — |
| `trajectory` | `blend_and_time_cartesian_path` | — | 480 µs | — | — |
| `trajectory` | `follow_trajectory_1khz` | — | 596 µs | — | — |
| `trajectory` | `parameterize_profile / Cubic` | 200 µs | 14.9 µs | 13.5x | -92.6% |
| `trajectory` | `parameterize_profile / MinimumJerk` | 124 µs | 19.6 µs | 6.33x | -84.2% |
| `trajectory` | `parameterize_profile / SCurve` | 326 µs | 23.2 µs | 14.0x | -92.9% |
| `trajectory` | `parameterize_profile / Trapezoidal` | 230 µs | 16.3 µs | 14.2x | -92.9% |
| `trajectory` | `sample_quintic_1khz` | 1.36 ms | 816 µs | 1.67x | -40.1% |
| `trajectory` | `setpoint_mux_blend_1khz` | — | 54.1 µs | — | — |
| `trajectory` | `setpoint_mux_passthrough` | — | 67.7 ns | — | — |

