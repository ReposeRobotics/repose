# Repose Benchmark Performance Trajectory

- **System:** `macos-arm64` (Apple M1 (Virtual))
- **Span:** `v0.8.2 (fe96818f)` (2026-11-05) → `v0.10.0 (f5ff0875)` (2026-12-12) across **11** recorded run(s)
- **Benchmarked operations:** 22 → **50** (44/50 under 1 ms, 23 sub-microsecond)
- **Overall trajectory (geomean over 22 shared benchmarks):** **2.60x** (faster)

## Subsystem Trajectory (Baseline → Latest)

| Subsystem | Shared Ops | Geomean Speedup |
|---|---:|---:|
| `trajectory` | 5 | **7.36x** |
| `kinematics` | 6 | **3.16x** |
| `collision` | 4 | **1.59x** |
| `planning` | 7 | **1.38x** |

## Headline Speedups

| Benchmark | Baseline | Latest | Speedup | Delta |
|---|---:|---:|---:|---:|
| `trajectory / parameterize_profile / Trapezoidal` | 230 µs | 16.2 µs | **14.3x** | -93.0% |
| `trajectory / parameterize_profile / SCurve` | 326 µs | 23.5 µs | **13.8x** | -92.8% |
| `trajectory / parameterize_profile / Cubic` | 200 µs | 15.0 µs | **13.4x** | -92.5% |
| `trajectory / parameterize_profile / MinimumJerk` | 124 µs | 19.7 µs | **6.29x** | -84.1% |
| `collision / check_configuration_scene` | 3.04 µs | 822 ns | **3.70x** | -73.0% |
| `kinematics / geometric_jacobian` | 1.01 µs | 299 ns | **3.38x** | -70.4% |
| `kinematics / body_jacobian` | 1.12 µs | 333 ns | **3.38x** | -70.4% |
| `kinematics / forward_frames` | 984 ns | 296 ns | **3.32x** | -69.9% |

## Latest Change Impact (`v0.10.0 (f5ff0875)` → `v0.10.0 (f5ff0875)`)

> fix(safety)!: harden CuSafetyShieldTask operational guardrails (REP-60) (#79)

Geomean across 50 shared benchmarks: **0.93x** (+0 new benchmark(s)).
- Top gains: `action_chunk_temporal_ensemble` (1.20x), `action_chunk_replace` (1.19x), `plan / RrtConnect` (1.07x)
- Notable slowdowns (>5%): `setpoint_mux_blend_1khz` (+206.0%), `sample_quintic_1khz` (+42.8%), `plan / Stomp` (+42.0%)

## Full Benchmark Comparison

| Group | Benchmark | Baseline | Latest | Speedup | Delta |
|---|---|---:|---:|---:|---:|
| `collision` | `check_configuration_scene` | 3.04 µs | 822 ns | 3.70x | -73.0% |
| `collision` | `check_configuration_self` | 656 ns | 531 ns | 1.24x | -19.0% |
| `collision` | `is_configuration_collision_free_scene` | 994 ns | 843 ns | 1.18x | -15.2% |
| `collision` | `is_segment_collision_free_scene` | 74.4 µs | 63.1 µs | 1.18x | -15.1% |
| `controller` | `controller_effort_hold_brake` | — | 500 ns | — | — |
| `controller` | `controller_effort_model_based` | — | 544 ns | — | — |
| `controller` | `controller_effort_pd` | — | 76.5 ns | — | — |
| `controller` | `controller_position_rate_limited` | — | 94.1 ns | — | — |
| `kinematics` | `body_jacobian` | 1.12 µs | 333 ns | 3.38x | -70.4% |
| `kinematics` | `coriolis_matrix` | — | 2.42 µs | — | — |
| `kinematics` | `differential_ik` | 1.79 µs | 630 ns | 2.84x | -64.8% |
| `kinematics` | `forward_dynamics` | — | 1.26 µs | — | — |
| `kinematics` | `forward_frames` | 984 ns | 296 ns | 3.32x | -69.9% |
| `kinematics` | `forward_kinematics` | 937 ns | 286 ns | 3.27x | -69.5% |
| `kinematics` | `geometric_jacobian` | 1.01 µs | 299 ns | 3.38x | -70.4% |
| `kinematics` | `gravity_compensation` | — | 474 ns | — | — |
| `kinematics` | `inertial_regressor` | — | 2.83 µs | — | — |
| `kinematics` | `inverse_dynamics` | — | 468 ns | — | — |
| `kinematics` | `inverse_kinematics_dls` | 30.9 µs | 11.0 µs | 2.80x | -64.3% |
| `kinematics` | `mass_matrix` | — | 802 ns | — | — |
| `monitor` | `monitor_overhead_raw_check` | — | 449 ns | — | — |
| `monitor` | `monitor_overhead_with_monitor` | — | 434 ns | — | — |
| `planning` | `plan / AStar` | 18.5 ms | 8.87 ms | 2.09x | -52.0% |
| `planning` | `plan / Direct` | 6.92 µs | 7.00 µs | 0.99x | +1.2% |
| `planning` | `plan / PathOptimizer` | 27.4 ms | 18.6 ms | 1.47x | -32.1% |
| `planning` | `plan / Prm` | 72.0 ms | 41.8 ms | 1.72x | -41.9% |
| `planning` | `plan / RrtConnect` | 177 µs | 177 µs | 1.00x | -0.3% |
| `planning` | `plan / RrtStar` | 3.15 ms | 2.96 ms | 1.06x | -5.8% |
| `planning` | `plan / Stomp` | 30.0 ms | 17.5 ms | 1.72x | -41.8% |
| `planning` | `plan_cartesian` | — | 177 µs | — | — |
| `planning` | `plan_constrained_rrt_connect` | — | 155 µs | — | — |
| `planning` | `plan_pose_goal` | — | 11.3 µs | — | — |
| `policy_rl` | `action_chunk_replace` | — | 35.1 ns | — | — |
| `policy_rl` | `action_chunk_temporal_ensemble` | — | 203 ns | — | — |
| `policy_rl` | `cartesian_action_vla` | — | 942 ns | — | — |
| `policy_rl` | `chunk_policy_infer_4_3_2` | — | 1.81 µs | — | — |
| `policy_rl` | `joint_action_delta` | — | 207 ns | — | — |
| `policy_rl` | `joint_reach_observation` | — | 33.8 ns | — | — |
| `policy_rl` | `policy_infer_linear_24_6` | — | 1.52 µs | — | — |
| `safety` | `safety_shield_braking_lookahead` | — | 2.25 µs | — | — |
| `safety` | `safety_shield_clear` | — | 1.23 µs | — | — |
| `trajectory` | `blend_and_time_cartesian_path` | — | 481 µs | — | — |
| `trajectory` | `follow_trajectory_1khz` | — | 682 µs | — | — |
| `trajectory` | `parameterize_profile / Cubic` | 200 µs | 15.0 µs | 13.4x | -92.5% |
| `trajectory` | `parameterize_profile / MinimumJerk` | 124 µs | 19.7 µs | 6.29x | -84.1% |
| `trajectory` | `parameterize_profile / SCurve` | 326 µs | 23.5 µs | 13.8x | -92.8% |
| `trajectory` | `parameterize_profile / Trapezoidal` | 230 µs | 16.2 µs | 14.3x | -93.0% |
| `trajectory` | `sample_quintic_1khz` | 1.36 ms | 1.05 ms | 1.30x | -23.0% |
| `trajectory` | `setpoint_mux_blend_1khz` | — | 54.4 µs | — | — |
| `trajectory` | `setpoint_mux_passthrough` | — | 55.7 ns | — | — |

