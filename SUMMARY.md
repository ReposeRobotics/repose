# Repose Benchmark Performance Trajectory

- **System:** `macos-arm64` (Apple M1 (Virtual))
- **Span:** `v0.8.2 (fe96818f)` (2026-11-05) → `v0.10.0 (9f5d3833)` (2026-12-07) across **4** recorded run(s)
- **Benchmarked operations:** 22 → **50** (45/50 under 1 ms, 22 sub-microsecond)
- **Overall trajectory (geomean over 22 shared benchmarks):** **2.06x** (faster)

## Subsystem Trajectory (Baseline → Latest)

| Subsystem | Shared Ops | Geomean Speedup |
|---|---:|---:|
| `trajectory` | 5 | **6.65x** |
| `kinematics` | 6 | **1.83x** |
| `collision` | 4 | **1.72x** |
| `planning` | 7 | **1.10x** |

## Headline Speedups

| Benchmark | Baseline | Latest | Speedup | Delta |
|---|---:|---:|---:|---:|
| `trajectory / parameterize_profile / SCurve` | 326 µs | 24.1 µs | **13.5x** | -92.6% |
| `trajectory / parameterize_profile / Cubic` | 200 µs | 15.0 µs | **13.4x** | -92.5% |
| `trajectory / parameterize_profile / MinimumJerk` | 124 µs | 22.1 µs | **5.61x** | -82.2% |
| `trajectory / parameterize_profile / Trapezoidal` | 230 µs | 42.7 µs | **5.39x** | -81.5% |
| `collision / check_configuration_scene` | 3.04 µs | 770 ns | **3.95x** | -74.7% |
| `kinematics / geometric_jacobian` | 1.01 µs | 375 ns | **2.70x** | -63.0% |
| `kinematics / body_jacobian` | 1.12 µs | 417 ns | **2.70x** | -62.9% |
| `trajectory / sample_quintic_1khz` | 1.36 ms | 573 µs | **2.38x** | -58.0% |

## Latest Change Impact (`v0.10.0 (6906db24)` → `v0.10.0 (9f5d3833)`)

> feat(kinematics): add CRBA mass matrix, Coriolis terms, ABA forward dynamics, and inertial regressor (REP-27) (#73)

Geomean across 46 shared benchmarks: **1.24x** (+4 new benchmark(s)).
- Top gains: `is_configuration_collision_free_scene` (3.92x), `check_configuration_self` (3.61x), `safety_shield_clear` (3.49x)
- Notable slowdowns (>5%): `controller_position_rate_limited` (+194.9%), `forward_frames` (+193.3%), `forward_kinematics` (+168.0%)

## Full Benchmark Comparison

| Group | Benchmark | Baseline | Latest | Speedup | Delta |
|---|---|---:|---:|---:|---:|
| `collision` | `check_configuration_scene` | 3.04 µs | 770 ns | 3.95x | -74.7% |
| `collision` | `check_configuration_self` | 656 ns | 427 ns | 1.54x | -34.9% |
| `collision` | `is_configuration_collision_free_scene` | 994 ns | 807 ns | 1.23x | -18.8% |
| `collision` | `is_segment_collision_free_scene` | 74.4 µs | 63.3 µs | 1.17x | -14.8% |
| `controller` | `controller_effort_hold_brake` | — | 614 ns | — | — |
| `controller` | `controller_effort_model_based` | — | 656 ns | — | — |
| `controller` | `controller_effort_pd` | — | 191 ns | — | — |
| `controller` | `controller_position_rate_limited` | — | 302 ns | — | — |
| `kinematics` | `body_jacobian` | 1.12 µs | 417 ns | 2.70x | -62.9% |
| `kinematics` | `coriolis_matrix` | — | 2.46 µs | — | — |
| `kinematics` | `differential_ik` | 1.79 µs | 765 ns | 2.34x | -57.3% |
| `kinematics` | `forward_dynamics` | — | 1.64 µs | — | — |
| `kinematics` | `forward_frames` | 984 ns | 953 ns | 1.03x | -3.2% |
| `kinematics` | `forward_kinematics` | 937 ns | 947 ns | 0.99x | +1.1% |
| `kinematics` | `geometric_jacobian` | 1.01 µs | 375 ns | 2.70x | -63.0% |
| `kinematics` | `gravity_compensation` | — | 593 ns | — | — |
| `kinematics` | `inertial_regressor` | — | 2.87 µs | — | — |
| `kinematics` | `inverse_dynamics` | — | 583 ns | — | — |
| `kinematics` | `inverse_kinematics_dls` | 30.9 µs | 14.4 µs | 2.14x | -53.3% |
| `kinematics` | `mass_matrix` | — | 1.04 µs | — | — |
| `monitor` | `monitor_overhead_raw_check` | — | 584 ns | — | — |
| `monitor` | `monitor_overhead_with_monitor` | — | 520 ns | — | — |
| `planning` | `plan / AStar` | 18.5 ms | 13.0 ms | 1.43x | -29.9% |
| `planning` | `plan / Direct` | 6.92 µs | 7.10 µs | 0.97x | +2.7% |
| `planning` | `plan / PathOptimizer` | 27.4 ms | 18.8 ms | 1.46x | -31.5% |
| `planning` | `plan / Prm` | 72.0 ms | 37.0 ms | 1.95x | -48.6% |
| `planning` | `plan / RrtConnect` | 177 µs | 357 µs | 0.50x | +101.4% |
| `planning` | `plan / RrtStar` | 3.15 ms | 5.04 ms | 0.62x | +60.1% |
| `planning` | `plan / Stomp` | 30.0 ms | 18.8 ms | 1.60x | -37.3% |
| `planning` | `plan_cartesian` | — | 179 µs | — | — |
| `planning` | `plan_constrained_rrt_connect` | — | 158 µs | — | — |
| `planning` | `plan_pose_goal` | — | 11.2 µs | — | — |
| `policy_rl` | `action_chunk_replace` | — | 35.8 ns | — | — |
| `policy_rl` | `action_chunk_temporal_ensemble` | — | 199 ns | — | — |
| `policy_rl` | `cartesian_action_vla` | — | 989 ns | — | — |
| `policy_rl` | `chunk_policy_infer_4_3_2` | — | 4.42 µs | — | — |
| `policy_rl` | `joint_action_delta` | — | 208 ns | — | — |
| `policy_rl` | `joint_reach_observation` | — | 41.3 ns | — | — |
| `policy_rl` | `policy_infer_linear_24_6` | — | 4.08 µs | — | — |
| `safety` | `safety_shield_braking_lookahead` | — | 2.21 µs | — | — |
| `safety` | `safety_shield_clear` | — | 1.22 µs | — | — |
| `trajectory` | `blend_and_time_cartesian_path` | — | 446 µs | — | — |
| `trajectory` | `follow_trajectory_1khz` | — | 568 µs | — | — |
| `trajectory` | `parameterize_profile / Cubic` | 200 µs | 15.0 µs | 13.4x | -92.5% |
| `trajectory` | `parameterize_profile / MinimumJerk` | 124 µs | 22.1 µs | 5.61x | -82.2% |
| `trajectory` | `parameterize_profile / SCurve` | 326 µs | 24.1 µs | 13.5x | -92.6% |
| `trajectory` | `parameterize_profile / Trapezoidal` | 230 µs | 42.7 µs | 5.39x | -81.5% |
| `trajectory` | `sample_quintic_1khz` | 1.36 ms | 573 µs | 2.38x | -58.0% |
| `trajectory` | `setpoint_mux_blend_1khz` | — | 19.9 µs | — | — |
| `trajectory` | `setpoint_mux_passthrough` | — | 66.5 ns | — | — |

