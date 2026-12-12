# Repose Benchmark Performance Trajectory

- **System:** `macos-arm64` (Apple M1 (Virtual))
- **Span:** `v0.8.2 (fe96818f)` (2026-11-05) → `v0.10.0 (8564d67c)` (2026-12-12) across **9** recorded run(s)
- **Benchmarked operations:** 22 → **50** (45/50 under 1 ms, 20 sub-microsecond)
- **Overall trajectory (geomean over 22 shared benchmarks):** **2.55x** (faster)

## Subsystem Trajectory (Baseline → Latest)

| Subsystem | Shared Ops | Geomean Speedup |
|---|---:|---:|
| `trajectory` | 5 | **8.51x** |
| `kinematics` | 6 | **2.72x** |
| `planning` | 7 | **1.45x** |
| `collision` | 4 | **1.38x** |

## Headline Speedups

| Benchmark | Baseline | Latest | Speedup | Delta |
|---|---:|---:|---:|---:|
| `trajectory / parameterize_profile / SCurve` | 326 µs | 21.5 µs | **15.1x** | -93.4% |
| `trajectory / parameterize_profile / Trapezoidal` | 230 µs | 15.3 µs | **15.1x** | -93.4% |
| `trajectory / parameterize_profile / Cubic` | 200 µs | 14.7 µs | **13.7x** | -92.7% |
| `trajectory / parameterize_profile / MinimumJerk` | 124 µs | 18.1 µs | **6.84x** | -85.4% |
| `collision / check_configuration_scene` | 3.04 µs | 1000 ns | **3.04x** | -67.1% |
| `kinematics / geometric_jacobian` | 1.01 µs | 336 ns | **3.02x** | -66.8% |
| `kinematics / forward_frames` | 984 ns | 334 ns | **2.94x** | -66.0% |
| `kinematics / forward_kinematics` | 937 ns | 320 ns | **2.93x** | -65.9% |

## Latest Change Impact (`v0.10.0 (ecb3301c)` → `v0.10.0 (8564d67c)`)

> david/perf/isolate policy bench (#77)

Geomean across 50 shared benchmarks: **1.48x** (+0 new benchmark(s)).
- Top gains: `monitor_overhead_raw_check` (3.35x), `gravity_compensation` (3.17x), `plan_constrained_rrt_connect` (3.10x)
- Notable slowdowns (>5%): `inverse_kinematics_dls` (+32.3%), `mass_matrix` (+29.0%), `body_jacobian` (+25.3%)

## Full Benchmark Comparison

| Group | Benchmark | Baseline | Latest | Speedup | Delta |
|---|---|---:|---:|---:|---:|
| `collision` | `check_configuration_scene` | 3.04 µs | 1000 ns | 3.04x | -67.1% |
| `collision` | `check_configuration_self` | 656 ns | 536 ns | 1.22x | -18.3% |
| `collision` | `is_configuration_collision_free_scene` | 994 ns | 1.06 µs | 0.94x | +6.3% |
| `collision` | `is_segment_collision_free_scene` | 74.4 µs | 70.8 µs | 1.05x | -4.8% |
| `controller` | `controller_effort_hold_brake` | — | 625 ns | — | — |
| `controller` | `controller_effort_model_based` | — | 549 ns | — | — |
| `controller` | `controller_effort_pd` | — | 79.4 ns | — | — |
| `controller` | `controller_position_rate_limited` | — | 122 ns | — | — |
| `kinematics` | `body_jacobian` | 1.12 µs | 417 ns | 2.70x | -62.9% |
| `kinematics` | `coriolis_matrix` | — | 2.08 µs | — | — |
| `kinematics` | `differential_ik` | 1.79 µs | 661 ns | 2.71x | -63.1% |
| `kinematics` | `forward_dynamics` | — | 1.28 µs | — | — |
| `kinematics` | `forward_frames` | 984 ns | 334 ns | 2.94x | -66.0% |
| `kinematics` | `forward_kinematics` | 937 ns | 320 ns | 2.93x | -65.9% |
| `kinematics` | `geometric_jacobian` | 1.01 µs | 336 ns | 3.02x | -66.8% |
| `kinematics` | `gravity_compensation` | — | 480 ns | — | — |
| `kinematics` | `inertial_regressor` | — | 3.54 µs | — | — |
| `kinematics` | `inverse_dynamics` | — | 567 ns | — | — |
| `kinematics` | `inverse_kinematics_dls` | 30.9 µs | 14.4 µs | 2.14x | -53.3% |
| `kinematics` | `mass_matrix` | — | 1.04 µs | — | — |
| `monitor` | `monitor_overhead_raw_check` | — | 432 ns | — | — |
| `monitor` | `monitor_overhead_with_monitor` | — | 520 ns | — | — |
| `planning` | `plan / AStar` | 18.5 ms | 8.20 ms | 2.26x | -55.7% |
| `planning` | `plan / Direct` | 6.92 µs | 8.77 µs | 0.79x | +26.8% |
| `planning` | `plan / PathOptimizer` | 27.4 ms | 18.4 ms | 1.49x | -33.0% |
| `planning` | `plan / Prm` | 72.0 ms | 41.7 ms | 1.73x | -42.1% |
| `planning` | `plan / RrtConnect` | 177 µs | 172 µs | 1.03x | -3.3% |
| `planning` | `plan / RrtStar` | 3.15 ms | 2.58 ms | 1.22x | -17.9% |
| `planning` | `plan / Stomp` | 30.0 ms | 12.6 ms | 2.38x | -57.9% |
| `planning` | `plan_cartesian` | — | 169 µs | — | — |
| `planning` | `plan_constrained_rrt_connect` | — | 150 µs | — | — |
| `planning` | `plan_pose_goal` | — | 11.3 µs | — | — |
| `policy_rl` | `action_chunk_replace` | — | 33.2 ns | — | — |
| `policy_rl` | `action_chunk_temporal_ensemble` | — | 198 ns | — | — |
| `policy_rl` | `cartesian_action_vla` | — | 1.17 µs | — | — |
| `policy_rl` | `chunk_policy_infer_4_3_2` | — | 1.58 µs | — | — |
| `policy_rl` | `joint_action_delta` | — | 205 ns | — | — |
| `policy_rl` | `joint_reach_observation` | — | 33.8 ns | — | — |
| `policy_rl` | `policy_infer_linear_24_6` | — | 1.42 µs | — | — |
| `safety` | `safety_shield_braking_lookahead` | — | 2.08 µs | — | — |
| `safety` | `safety_shield_clear` | — | 1.25 µs | — | — |
| `trajectory` | `blend_and_time_cartesian_path` | — | 449 µs | — | — |
| `trajectory` | `follow_trajectory_1khz` | — | 533 µs | — | — |
| `trajectory` | `parameterize_profile / Cubic` | 200 µs | 14.7 µs | 13.7x | -92.7% |
| `trajectory` | `parameterize_profile / MinimumJerk` | 124 µs | 18.1 µs | 6.84x | -85.4% |
| `trajectory` | `parameterize_profile / SCurve` | 326 µs | 21.5 µs | 15.1x | -93.4% |
| `trajectory` | `parameterize_profile / Trapezoidal` | 230 µs | 15.3 µs | 15.1x | -93.4% |
| `trajectory` | `sample_quintic_1khz` | 1.36 ms | 652 µs | 2.09x | -52.2% |
| `trajectory` | `setpoint_mux_blend_1khz` | — | 18.2 µs | — | — |
| `trajectory` | `setpoint_mux_passthrough` | — | 58.2 ns | — | — |

