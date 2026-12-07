# Repose Benchmark Performance Trajectory

- **System:** `macos-arm64` (Apple M1 (Virtual))
- **Span:** `v0.8.2 (fe96818f)` (2026-11-05) → `v0.10.0 (9f5d3833)` (2026-12-07) across **5** recorded run(s)
- **Benchmarked operations:** 22 → **50** (45/50 under 1 ms, 23 sub-microsecond)
- **Overall trajectory (geomean over 22 shared benchmarks):** **2.94x** (faster)

## Subsystem Trajectory (Baseline → Latest)

| Subsystem | Shared Ops | Geomean Speedup |
|---|---:|---:|
| `trajectory` | 5 | **8.52x** |
| `kinematics` | 6 | **3.20x** |
| `collision` | 4 | **1.74x** |
| `planning` | 7 | **1.73x** |

## Headline Speedups

| Benchmark | Baseline | Latest | Speedup | Delta |
|---|---:|---:|---:|---:|
| `trajectory / parameterize_profile / Trapezoidal` | 230 µs | 15.8 µs | **14.6x** | -93.1% |
| `trajectory / parameterize_profile / SCurve` | 326 µs | 23.5 µs | **13.9x** | -92.8% |
| `trajectory / parameterize_profile / Cubic` | 200 µs | 14.8 µs | **13.5x** | -92.6% |
| `trajectory / parameterize_profile / MinimumJerk` | 124 µs | 19.4 µs | **6.37x** | -84.3% |
| `collision / check_configuration_scene` | 3.04 µs | 776 ns | **3.92x** | -74.5% |
| `kinematics / geometric_jacobian` | 1.01 µs | 296 ns | **3.41x** | -70.7% |
| `kinematics / body_jacobian` | 1.12 µs | 333 ns | **3.38x** | -70.4% |
| `kinematics / forward_frames` | 984 ns | 296 ns | **3.32x** | -69.9% |

## Latest Change Impact (`v0.10.0 (9f5d3833)` → `v0.10.0 (9f5d3833)`)

> feat(kinematics): add CRBA mass matrix, Coriolis terms, ABA forward dynamics, and inertial regressor (REP-27) (#73)

Geomean across 50 shared benchmarks: **1.34x** (+0 new benchmark(s)).
- Top gains: `forward_kinematics` (3.34x), `controller_position_rate_limited` (3.23x), `forward_frames` (3.21x)
- Notable slowdowns (>5%): `setpoint_mux_blend_1khz` (+5.1%)

## Full Benchmark Comparison

| Group | Benchmark | Baseline | Latest | Speedup | Delta |
|---|---|---:|---:|---:|---:|
| `collision` | `check_configuration_scene` | 3.04 µs | 776 ns | 3.92x | -74.5% |
| `collision` | `check_configuration_self` | 656 ns | 427 ns | 1.54x | -34.9% |
| `collision` | `is_configuration_collision_free_scene` | 994 ns | 833 ns | 1.19x | -16.2% |
| `collision` | `is_segment_collision_free_scene` | 74.4 µs | 58.0 µs | 1.28x | -22.0% |
| `controller` | `controller_effort_hold_brake` | — | 476 ns | — | — |
| `controller` | `controller_effort_model_based` | — | 526 ns | — | — |
| `controller` | `controller_effort_pd` | — | 76.5 ns | — | — |
| `controller` | `controller_position_rate_limited` | — | 93.4 ns | — | — |
| `kinematics` | `body_jacobian` | 1.12 µs | 333 ns | 3.38x | -70.4% |
| `kinematics` | `coriolis_matrix` | — | 1.98 µs | — | — |
| `kinematics` | `differential_ik` | 1.79 µs | 620 ns | 2.89x | -65.4% |
| `kinematics` | `forward_dynamics` | — | 1.25 µs | — | — |
| `kinematics` | `forward_frames` | 984 ns | 296 ns | 3.32x | -69.9% |
| `kinematics` | `forward_kinematics` | 937 ns | 284 ns | 3.30x | -69.7% |
| `kinematics` | `geometric_jacobian` | 1.01 µs | 296 ns | 3.41x | -70.7% |
| `kinematics` | `gravity_compensation` | — | 474 ns | — | — |
| `kinematics` | `inertial_regressor` | — | 2.77 µs | — | — |
| `kinematics` | `inverse_dynamics` | — | 468 ns | — | — |
| `kinematics` | `inverse_kinematics_dls` | 30.9 µs | 10.5 µs | 2.94x | -66.0% |
| `kinematics` | `mass_matrix` | — | 791 ns | — | — |
| `monitor` | `monitor_overhead_raw_check` | — | 414 ns | — | — |
| `monitor` | `monitor_overhead_with_monitor` | — | 432 ns | — | — |
| `planning` | `plan / AStar` | 18.5 ms | 6.78 ms | 2.73x | -63.3% |
| `planning` | `plan / Direct` | 6.92 µs | 6.87 µs | 1.01x | -0.6% |
| `planning` | `plan / PathOptimizer` | 27.4 ms | 14.5 ms | 1.89x | -47.2% |
| `planning` | `plan / Prm` | 72.0 ms | 31.2 ms | 2.31x | -56.7% |
| `planning` | `plan / RrtConnect` | 177 µs | 156 µs | 1.14x | -12.1% |
| `planning` | `plan / RrtStar` | 3.15 ms | 2.25 ms | 1.40x | -28.5% |
| `planning` | `plan / Stomp` | 30.0 ms | 12.3 ms | 2.44x | -59.1% |
| `planning` | `plan_cartesian` | — | 172 µs | — | — |
| `planning` | `plan_constrained_rrt_connect` | — | 145 µs | — | — |
| `planning` | `plan_pose_goal` | — | 10.9 µs | — | — |
| `policy_rl` | `action_chunk_replace` | — | 36.5 ns | — | — |
| `policy_rl` | `action_chunk_temporal_ensemble` | — | 196 ns | — | — |
| `policy_rl` | `cartesian_action_vla` | — | 927 ns | — | — |
| `policy_rl` | `chunk_policy_infer_4_3_2` | — | 1.58 µs | — | — |
| `policy_rl` | `joint_action_delta` | — | 202 ns | — | — |
| `policy_rl` | `joint_reach_observation` | — | 37.4 ns | — | — |
| `policy_rl` | `policy_infer_linear_24_6` | — | 1.42 µs | — | — |
| `safety` | `safety_shield_braking_lookahead` | — | 2.12 µs | — | — |
| `safety` | `safety_shield_clear` | — | 1.27 µs | — | — |
| `trajectory` | `blend_and_time_cartesian_path` | — | 438 µs | — | — |
| `trajectory` | `follow_trajectory_1khz` | — | 549 µs | — | — |
| `trajectory` | `parameterize_profile / Cubic` | 200 µs | 14.8 µs | 13.5x | -92.6% |
| `trajectory` | `parameterize_profile / MinimumJerk` | 124 µs | 19.4 µs | 6.37x | -84.3% |
| `trajectory` | `parameterize_profile / SCurve` | 326 µs | 23.5 µs | 13.9x | -92.8% |
| `trajectory` | `parameterize_profile / Trapezoidal` | 230 µs | 15.8 µs | 14.6x | -93.1% |
| `trajectory` | `sample_quintic_1khz` | 1.36 ms | 526 µs | 2.59x | -61.4% |
| `trajectory` | `setpoint_mux_blend_1khz` | — | 20.9 µs | — | — |
| `trajectory` | `setpoint_mux_passthrough` | — | 62.8 ns | — | — |

