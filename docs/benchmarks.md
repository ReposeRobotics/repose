# Benchmarks

Benchmarks run continuously on every pull request and every push to `master`
with [CodSpeed](https://app.codspeed.io/ReposeRobotics/repose) (Divan through
`codspeed-divan-compat`, CPU simulation instrument on `ubuntu-latest`).
Simulation numbers are stable across runners and are used for regression
detection; they are not wall-clock latencies. Live results, history, and
per-commit comparisons are on the
[CodSpeed dashboard](https://app.codspeed.io/ReposeRobotics/repose).

All scenarios use the 6-DOF igus ReBeL preset. The collision scene contains
11 obstacles; planners run one full anytime job around a sphere placed on the
TCP path of the straight joint line; trajectory parameterization uses a
5-waypoint path.

The table below is a local wall-clock snapshot (Divan median of 100 samples)
for orientation. Reproduce it with `just bench` and
`cargo bench -p repose-kinematics --bench ik`.

| Benchmark | Scenario | Median |
|---|---|---|
| `forward_kinematics` | FK, 6-DOF ReBeL | 312 ns |
| `geometric_jacobian` | Space Jacobian | 325 ns |
| `body_jacobian` | Body Jacobian | 375 ns |
| `differential_ik` | 6D twist → joint velocities | 682 ns |
| `inverse_kinematics_dls` | Seed → reachable pose (DLS) | 10.8 µs |
| `inverse_kinematics_pseudoinverse` | Seed → reachable pose (undamped) | 4.29 µs |
| `check_configuration_self` | Self-collision, one configuration | 427 ns |
| `check_configuration_scene` | Configuration vs 11-obstacle scene | 1.12 µs |
| `is_segment_collision_free_scene` | Swept segment vs scene | 51.6 µs |
| `plan` (RRT-Connect) | Full anytime planning job | 121 µs |
| `plan` (RRT*) | Full anytime planning job | 2.77 ms |
| `plan` (PRM) | Full anytime planning job | 37.3 ms |
| `parameterize` (S-curve) | 5-waypoint trajectory timing | 170 µs |
| `sample_quintic_1khz` | Quintic sampling at 1 kHz | 608 µs |

Snapshot machine: Apple M4 (arm64), rustc 1.99.0, measured 2026-11-04.
Treat these as indicative only; use the CodSpeed dashboard or the historical
trajectory archive below for release-to-release comparisons.

## Tracking performance over time

In addition to per-PR CodSpeed simulation, the `Benchmarks (wall-clock)`
workflow runs `cargo bench -p repose -p repose-policy-rl` across six GitHub-hosted runners
(`linux-x64`, `linux-arm64`, `macos-arm64`, `macos-x64`, `windows-x64`,
`windows-arm64`) on every push to `master`, every `v*` release tag, weekly,
and on manual dispatch. It publishes to the `benchmark-data` branch:

- `benchmarks.json` — latest schema-1 snapshot consumed by `getrepose.dev/benchmarks`.
- `runs/<id>.json` — immutable archive of each full multi-system snapshot.
- `history.json` — append-only chronological time series enriched with commit dates, commit subjects, and release tags.
- `report.html` — self-contained interactive trajectory dashboard (composite geometric-mean speedup, per-subsystem curves, individual benchmark latency, change-impact comparison table, commit timeline, hardware-change flags, and print/PDF + Markdown + CSV export).
- `SUMMARY.md` & `history.csv` — Markdown trajectory summary (also posted to the workflow job summary) and tidy long-format CSV.

### Local trajectory commands

```sh
# Generate the interactive dashboard and Markdown summary from origin/benchmark-data
just bench-report
open target/bench-report/report.html

# Record a controlled local run on this machine and update the local report
just bench-record

# Backfill past releases on one consistent machine (via detached worktrees)
# for a zero-cloud-noise apples-to-apples trajectory
just bench-backfill v0.8.2 v0.8.3 v0.10.0 HEAD
open target/bench-backfill/report.html
```

Shared cloud x64 runners occasionally swap CPU generations between runs;
`report.html` and `SUMMARY.md` default to a hardware-stable system and flag
any CPU transitions explicitly. For investor-grade or release-note comparisons
without runner noise, use `just bench-backfill` on a single machine or the
CodSpeed simulation history.

IK is additionally fuzzed continuously with ClusterFuzzLite (OSS-Fuzz);
see the badges in the [README](../README.md).

