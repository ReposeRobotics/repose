# Repose Benchmark Performance Trajectory

- **System:** `macos-arm64` (Apple M1 (Virtual))
- **Span:** `v0.8.2 (fe96818f)` (2026-11-05) → `v0.10.0 (f5ff0875)` (2026-12-12) across **10** recorded run(s)
- **Benchmarked operations:** 22 → **50** (45/50 under 1 ms, 23 sub-microsecond)
- **Overall trajectory (geomean over 22 shared benchmarks):** **2.82x** (faster)

## Subsystem Trajectory (Baseline → Latest)

| Subsystem | Shared Ops | Geomean Speedup |
|---|---:|---:|
| `trajectory` | 5 | **8.00x** |
| `kinematics` | 6 | **3.18x** |
| `collision` | 4 | **1.70x** |
| `planning` | 7 | **1.61x** |

## Headline Speedups

| Benchmark | Baseline | Latest | Speedup | Delta |
|---|---:|---:|---:|---:|
| `trajectory / parameterize_profile / Trapezoidal` | 230 µs | 15.9 µs | **14.5x** | -93.1% |
| `trajectory / parameterize_profile / SCurve` | 326 µs | 23.1 µs | **14.1x** | -92.9% |
| `trajectory / parameterize_profile / Cubic` | 200 µs | 14.7 µs | **13.6x** | -92.6% |
| `trajectory / parameterize_profile / MinimumJerk` | 124 µs | 19.4 µs | **6.37x** | -84.3% |
| `collision / check_configuration_scene` | 3.04 µs | 807 ns | **3.77x** | -73.5% |
| `kinematics / geometric_jacobian` | 1.01 µs | 296 ns | **3.41x** | -70.7% |
| `kinematics / body_jacobian` | 1.12 µs | 333 ns | **3.38x** | -70.4% |
| `kinematics / forward_frames` | 984 ns | 294 ns | **3.35x** | -70.1% |

## Latest Change Impact (`v0.10.0 (8564d67c)` → `v0.10.0 (f5ff0875)`)

> fix(safety)!: harden CuSafetyShieldTask operational guardrails (REP-60) (#79)

Geomean across 50 shared benchmarks: **1.07x** (+0 new benchmark(s)).
- Top gains: `inverse_kinematics_dls` (1.33x), `mass_matrix` (1.32x), `controller_position_rate_limited` (1.30x)
- Notable slowdowns (>5%): `action_chunk_replace` (+26.5%), `action_chunk_temporal_ensemble` (+23.4%), `sample_quintic_1khz` (+12.7%)

## Full Benchmark Comparison

| Group | Benchmark | Baseline | Latest | Speedup | Delta |
|---|---|---:|---:|---:|---:|
| `collision` | `check_configuration_scene` | 3.04 µs | 807 ns | 3.77x | -73.5% |
| `collision` | `check_configuration_self` | 656 ns | 432 ns | 1.52x | -34.1% |
| `collision` | `is_configuration_collision_free_scene` | 994 ns | 843 ns | 1.18x | -15.2% |
| `collision` | `is_segment_collision_free_scene` | 74.4 µs | 59.6 µs | 1.25x | -19.9% |
| `controller` | `controller_effort_hold_brake` | — | 500 ns | — | — |
| `controller` | `controller_effort_model_based` | — | 531 ns | — | — |
| `controller` | `controller_effort_pd` | — | 76.5 ns | — | — |
| `controller` | `controller_position_rate_limited` | — | 94.1 ns | — | — |
| `kinematics` | `body_jacobian` | 1.12 µs | 333 ns | 3.38x | -70.4% |
| `kinematics` | `coriolis_matrix` | — | 2.06 µs | — | — |
| `kinematics` | `differential_ik` | 1.79 µs | 625 ns | 2.87x | -65.1% |
| `kinematics` | `forward_dynamics` | — | 1.25 µs | — | — |
| `kinematics` | `forward_frames` | 984 ns | 294 ns | 3.35x | -70.1% |
| `kinematics` | `forward_kinematics` | 937 ns | 284 ns | 3.30x | -69.7% |
| `kinematics` | `geometric_jacobian` | 1.01 µs | 296 ns | 3.41x | -70.7% |
| `kinematics` | `gravity_compensation` | — | 474 ns | — | — |
| `kinematics` | `inertial_regressor` | — | 2.79 µs | — | — |
| `kinematics` | `inverse_dynamics` | — | 468 ns | — | — |
| `kinematics` | `inverse_kinematics_dls` | 30.9 µs | 10.9 µs | 2.85x | -64.9% |
| `kinematics` | `mass_matrix` | — | 791 ns | — | — |
| `monitor` | `monitor_overhead_raw_check` | — | 427 ns | — | — |
| `monitor` | `monitor_overhead_with_monitor` | — | 437 ns | — | — |
| `planning` | `plan / AStar` | 18.5 ms | 7.50 ms | 2.47x | -59.5% |
| `planning` | `plan / Direct` | 6.92 µs | 7.02 µs | 0.99x | +1.5% |
| `planning` | `plan / PathOptimizer` | 27.4 ms | 15.1 ms | 1.81x | -44.9% |
| `planning` | `plan / Prm` | 72.0 ms | 32.4 ms | 2.22x | -55.0% |
| `planning` | `plan / RrtConnect` | 177 µs | 189 µs | 0.94x | +6.6% |
| `planning` | `plan / RrtStar` | 3.15 ms | 2.48 ms | 1.27x | -21.3% |
| `planning` | `plan / Stomp` | 30.0 ms | 12.3 ms | 2.44x | -59.0% |
| `planning` | `plan_cartesian` | — | 176 µs | — | — |
| `planning` | `plan_constrained_rrt_connect` | — | 141 µs | — | — |
| `planning` | `plan_pose_goal` | — | 11.1 µs | — | — |
| `policy_rl` | `action_chunk_replace` | — | 42.0 ns | — | — |
| `policy_rl` | `action_chunk_temporal_ensemble` | — | 244 ns | — | — |
| `policy_rl` | `cartesian_action_vla` | — | 937 ns | — | — |
| `policy_rl` | `chunk_policy_infer_4_3_2` | — | 1.67 µs | — | — |
| `policy_rl` | `joint_action_delta` | — | 203 ns | — | — |
| `policy_rl` | `joint_reach_observation` | — | 33.8 ns | — | — |
| `policy_rl` | `policy_infer_linear_24_6` | — | 1.46 µs | — | — |
| `safety` | `safety_shield_braking_lookahead` | — | 2.21 µs | — | — |
| `safety` | `safety_shield_clear` | — | 1.24 µs | — | — |
| `trajectory` | `blend_and_time_cartesian_path` | — | 439 µs | — | — |
| `trajectory` | `follow_trajectory_1khz` | — | 564 µs | — | — |
| `trajectory` | `parameterize_profile / Cubic` | 200 µs | 14.7 µs | 13.6x | -92.6% |
| `trajectory` | `parameterize_profile / MinimumJerk` | 124 µs | 19.4 µs | 6.37x | -84.3% |
| `trajectory` | `parameterize_profile / SCurve` | 326 µs | 23.1 µs | 14.1x | -92.9% |
| `trajectory` | `parameterize_profile / Trapezoidal` | 230 µs | 15.9 µs | 14.5x | -93.1% |
| `trajectory` | `sample_quintic_1khz` | 1.36 ms | 735 µs | 1.85x | -46.1% |
| `trajectory` | `setpoint_mux_blend_1khz` | — | 17.8 µs | — | — |
| `trajectory` | `setpoint_mux_passthrough` | — | 53.7 ns | — | — |

