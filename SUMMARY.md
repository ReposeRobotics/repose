# Repose Benchmark Performance Trajectory

- **System:** `macos-arm64` (Apple M1 (Virtual))
- **Span:** `v0.8.2 (fe96818f)` (2026-11-05) → `v0.10.0 (e2bffe83)` (2026-12-12) across **6** recorded run(s)
- **Benchmarked operations:** 22 → **50** (43/50 under 1 ms, 17 sub-microsecond)
- **Overall trajectory (geomean over 22 shared benchmarks):** **2.39x** (faster)

## Subsystem Trajectory (Baseline → Latest)

| Subsystem | Shared Ops | Geomean Speedup |
|---|---:|---:|
| `trajectory` | 5 | **5.93x** |
| `kinematics` | 6 | **2.90x** |
| `collision` | 4 | **1.62x** |
| `planning` | 7 | **1.33x** |

## Headline Speedups

| Benchmark | Baseline | Latest | Speedup | Delta |
|---|---:|---:|---:|---:|
| `trajectory / parameterize_profile / Trapezoidal` | 230 µs | 16.3 µs | **14.1x** | -92.9% |
| `trajectory / parameterize_profile / SCurve` | 326 µs | 23.6 µs | **13.8x** | -92.8% |
| `trajectory / parameterize_profile / Cubic` | 200 µs | 15.2 µs | **13.1x** | -92.4% |
| `collision / check_configuration_scene` | 3.04 µs | 834 ns | **3.65x** | -72.6% |
| `kinematics / body_jacobian` | 1.12 µs | 333 ns | **3.38x** | -70.4% |
| `kinematics / forward_frames` | 984 ns | 296 ns | **3.32x** | -69.9% |
| `kinematics / forward_kinematics` | 937 ns | 286 ns | **3.27x** | -69.5% |
| `kinematics / differential_ik` | 1.79 µs | 640 ns | **2.80x** | -64.3% |

## Latest Change Impact (`v0.10.0 (9f5d3833)` → `v0.10.0 (e2bffe83)`)

> perf(ci): cache Rust builds, share semver-check target dir, and parallelize PR gates (#75)

Geomean across 50 shared benchmarks: **0.64x** (+0 new benchmark(s)).
- Notable slowdowns (>5%): `monitor_overhead_raw_check` (+272.5%), `safety_shield_braking_lookahead` (+251.1%), `inverse_dynamics` (+246.7%)

## Full Benchmark Comparison

| Group | Benchmark | Baseline | Latest | Speedup | Delta |
|---|---|---:|---:|---:|---:|
| `collision` | `check_configuration_scene` | 3.04 µs | 834 ns | 3.65x | -72.6% |
| `collision` | `check_configuration_self` | 656 ns | 448 ns | 1.47x | -31.8% |
| `collision` | `is_configuration_collision_free_scene` | 994 ns | 854 ns | 1.16x | -14.1% |
| `collision` | `is_segment_collision_free_scene` | 74.4 µs | 66.8 µs | 1.11x | -10.2% |
| `controller` | `controller_effort_hold_brake` | — | 1.62 µs | — | — |
| `controller` | `controller_effort_model_based` | — | 1.70 µs | — | — |
| `controller` | `controller_effort_pd` | — | 206 ns | — | — |
| `controller` | `controller_position_rate_limited` | — | 317 ns | — | — |
| `kinematics` | `body_jacobian` | 1.12 µs | 333 ns | 3.38x | -70.4% |
| `kinematics` | `coriolis_matrix` | — | 2.00 µs | — | — |
| `kinematics` | `differential_ik` | 1.79 µs | 640 ns | 2.80x | -64.3% |
| `kinematics` | `forward_dynamics` | — | 1.27 µs | — | — |
| `kinematics` | `forward_frames` | 984 ns | 296 ns | 3.32x | -69.9% |
| `kinematics` | `forward_kinematics` | 937 ns | 286 ns | 3.27x | -69.5% |
| `kinematics` | `geometric_jacobian` | 1.01 µs | 372 ns | 2.72x | -63.2% |
| `kinematics` | `gravity_compensation` | — | 596 ns | — | — |
| `kinematics` | `inertial_regressor` | — | 3.85 µs | — | — |
| `kinematics` | `inverse_dynamics` | — | 1.62 µs | — | — |
| `kinematics` | `inverse_kinematics_dls` | 30.9 µs | 14.5 µs | 2.13x | -53.0% |
| `kinematics` | `mass_matrix` | — | 1.07 µs | — | — |
| `monitor` | `monitor_overhead_raw_check` | — | 1.54 µs | — | — |
| `monitor` | `monitor_overhead_with_monitor` | — | 1.47 µs | — | — |
| `planning` | `plan / AStar` | 18.5 ms | 8.62 ms | 2.14x | -53.4% |
| `planning` | `plan / Direct` | 6.92 µs | 7.75 µs | 0.89x | +12.0% |
| `planning` | `plan / PathOptimizer` | 27.4 ms | 19.4 ms | 1.41x | -29.2% |
| `planning` | `plan / Prm` | 72.0 ms | 49.7 ms | 1.45x | -31.0% |
| `planning` | `plan / RrtConnect` | 177 µs | 184 µs | 0.96x | +3.8% |
| `planning` | `plan / RrtStar` | 3.15 ms | 2.89 ms | 1.09x | -8.4% |
| `planning` | `plan / Stomp` | 30.0 ms | 17.1 ms | 1.76x | -43.0% |
| `planning` | `plan_cartesian` | — | 171 µs | — | — |
| `planning` | `plan_constrained_rrt_connect` | — | 158 µs | — | — |
| `planning` | `plan_pose_goal` | — | 11.5 µs | — | — |
| `policy_rl` | `action_chunk_replace` | — | 100 ns | — | — |
| `policy_rl` | `action_chunk_temporal_ensemble` | — | 216 ns | — | — |
| `policy_rl` | `cartesian_action_vla` | — | 937 ns | — | — |
| `policy_rl` | `chunk_policy_infer_4_3_2` | — | 1.56 µs | — | — |
| `policy_rl` | `joint_action_delta` | — | 612 ns | — | — |
| `policy_rl` | `joint_reach_observation` | — | 88.8 ns | — | — |
| `policy_rl` | `policy_infer_linear_24_6` | — | 4.25 µs | — | — |
| `safety` | `safety_shield_braking_lookahead` | — | 7.46 µs | — | — |
| `safety` | `safety_shield_clear` | — | 4.29 µs | — | — |
| `trajectory` | `blend_and_time_cartesian_path` | — | 542 µs | — | — |
| `trajectory` | `follow_trajectory_1khz` | — | 1.00 ms | — | — |
| `trajectory` | `parameterize_profile / Cubic` | 200 µs | 15.2 µs | 13.1x | -92.4% |
| `trajectory` | `parameterize_profile / MinimumJerk` | 124 µs | 53.4 µs | 2.32x | -56.9% |
| `trajectory` | `parameterize_profile / SCurve` | 326 µs | 23.6 µs | 13.8x | -92.8% |
| `trajectory` | `parameterize_profile / Trapezoidal` | 230 µs | 16.3 µs | 14.1x | -92.9% |
| `trajectory` | `sample_quintic_1khz` | 1.36 ms | 1.10 ms | 1.23x | -18.9% |
| `trajectory` | `setpoint_mux_blend_1khz` | — | 22.7 µs | — | — |
| `trajectory` | `setpoint_mux_passthrough` | — | 140 ns | — | — |

