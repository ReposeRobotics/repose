<p align="center">
  <a href="https://getrepose.dev">
    <img src="docs/assets/readme-header.png" alt="Repose: deterministic, real-time manipulation for robot arms" width="100%">
  </a>
</p>

<p align="center">
  <a href="https://github.com/ReposeRobotics/repose/actions/workflows/ci.yml"><img src="https://github.com/ReposeRobotics/repose/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://github.com/ReposeRobotics/repose/actions/workflows/security-cra.yml"><img src="https://github.com/ReposeRobotics/repose/actions/workflows/security-cra.yml/badge.svg" alt="Security, CRA &amp; Post-Quantum Provenance"></a>
  <a href="https://app.codspeed.io/ReposeRobotics/repose?utm_source=badge"><img src="https://img.shields.io/endpoint?url=https://codspeed.io/badge.json" alt="CodSpeed"></a>
  <a href="https://github.com/ReposeRobotics/repose/actions/workflows/cflite_pr.yml"><img src="https://github.com/ReposeRobotics/repose/actions/workflows/cflite_pr.yml/badge.svg" alt="ClusterFuzzLite PR"></a>
  <a href="https://github.com/ReposeRobotics/repose/actions/workflows/cflite_batch.yml"><img src="https://github.com/ReposeRobotics/repose/actions/workflows/cflite_batch.yml/badge.svg" alt="ClusterFuzzLite batch"></a>
  <br>
  <a href="https://crates.io/crates/repose-cli"><img src="https://img.shields.io/crates/v/repose-cli.svg?label=repose-cli&color=C7FF3D&labelColor=09090A" alt="repose-cli on crates.io"></a>
  <a href="components/libs/repose_crypto/README.md"><img src="https://img.shields.io/badge/PQ%20Crypto-Ed25519%20%2B%20ML--DSA--65-C7FF3D.svg?labelColor=09090A" alt="PQ Crypto: Ed25519 + ML-DSA-65"></a>
  <a href="docs/ci-pipeline.md"><img src="https://img.shields.io/badge/SBOM-CycloneDX%201.6-C7FF3D.svg?labelColor=09090A" alt="SBOM: CycloneDX 1.6"></a>
  <a href="docs/ci-pipeline.md"><img src="https://img.shields.io/badge/no__std-Arm64%20%7C%20Cortex--M-C7FF3D.svg?labelColor=09090A" alt="no_std: Arm64 | Cortex-M"></a>
  <a href="License.md"><img src="https://img.shields.io/badge/License-Apache_2.0-C7FF3D.svg?labelColor=09090A" alt="License: Apache 2.0"></a>
</p>

<p align="center">
  <b>Motion, coming to rest.</b><br>
  <a href="https://getrepose.dev">Website</a> ·
  <a href="https://getrepose.dev/get-started">Get started</a> ·
  <a href="https://getrepose.dev/docs">Docs</a> ·
  <a href="ROADMAP.md">Roadmap</a> ·
  <a href="CHANGELOG.md">Changelog</a>
</p>

---

**Repose** by [Repose Robotics](https://reposerobotics.org) is a deterministic,
real-time manipulation stack for robot arms. Kinematics, collision checking,
motion planning, trajectory timing, and control ship as zero-allocation
components for [`copper-rs` (`cu29`)](https://github.com/copper-project/copper-rs).

- **Deterministic.** Built for Copper's record-and-replay. Sampling planners
  draw all randomness from a per-job seed.
- **Real-time.** No heap allocations on the hot path. Joint counts and
  capacities are compile-time constants.
- **Embedded-ready.** The runtime crates build for `no_std` and bare-metal
  targets.
- **Typed.** Angles, lengths, and velocities use SI units in the type system,
  not bare floats.
- **Copper-native.** Every component is a `CuTask` you name directly in RON.
  Nothing is ported from ROS.

## At a glance

| Operation (6-DOF igus ReBeL) | Median |
|---|---|
| Forward kinematics | **312 ns** |
| Differential IK (twist → joint velocities) | **682 ns** |
| Self-collision check, one configuration | **427 ns** |
| Configuration vs 11-obstacle scene | **1.12 µs** |
| Full RRT-Connect planning job | **121 µs** |

These are local wall-clock medians on an Apple M4. Regression tracking runs on
every PR through [CodSpeed](https://app.codspeed.io/ReposeRobotics/repose). The
full table and method are in [docs/benchmarks.md](docs/benchmarks.md).

## Install

Nothing is on crates.io yet. The API is pre-1.0 and may still change, so depend
on a git tag:

```toml
[dependencies]
repose = { git = "https://github.com/ReposeRobotics/repose", tag = "v0.11.0" }
```

The `repose` umbrella crate re-exports every component. You can also depend on
individual crates.

| Repose | Copper (`cu29`) | Rust (MSRV) |
|---|---|---|
| 0.7 – 0.11 (as `repose-*`) | 1.3 | 1.95 |
| 0.1 – 0.6 (as `cu-*`) | 1.3 | 1.95 |

The workspace is versioned and tagged as a whole (`vX.Y.Z`). Before 1.0, a
minor bump can break the Rust API, payload encoding, or RON config; a patch
release never does. See [docs/versioning.md](docs/versioning.md).

## Quick start

### Try it as a library

Depend on the umbrella crate (git tag; nothing is on crates.io yet):

```toml
[dependencies]
repose = { git = "https://github.com/ReposeRobotics/repose", tag = "v0.11.0" }
cu29 = { version = "1.3.1", features = ["units"] }
cu-spatial-payloads = "1.3.0"
```

Or clone this repository and run the simulator-free examples, which use the
built-in 6-DOF igus ReBeL arm with no task graph, network, or extra files:

```sh
cargo run -p repose --example kinematics
cargo run -p repose --example collision
cargo run -p repose --example planning
```

The kinematics example is plain library calls: forward kinematics, then
inverse kinematics from another seed back to the same pose.

```rust
use cu_spatial_payloads::Transform3D;
use cu29::prelude::CuResult;
use cu29::units::si::angle::degree;
use cu29::units::si::f64::Angle;
use repose::kinematics::CuIkParams;
use repose::kinematics::CuJointPosition;
use repose::kinematics::igus_rebel_chain;

/// Joint angles in degrees, as typed revolute positions.
fn deg(values: [f64; 6]) -> [CuJointPosition; 6] {
    values.map(|d| CuJointPosition::Revolute(Angle::new::<degree>(d)))
}

fn main() -> CuResult<()> {
    let chain = igus_rebel_chain();
    let home = deg([0.0, 30.0, 60.0, 0.0, 60.0, 0.0]);
    let seed = deg([-1.1, 45.5, 60.0, -3.3, -80.9, 28.7]);
    let mut tcp = Transform3D::<f64>::identity();
    chain.forward_kinematics(&home, &mut tcp)?;
    let mut solution = seed;
    let status =
        chain.inverse_kinematics_dls(&tcp, &seed, &CuIkParams::default(), &mut solution)?;
    // ...check `status` and print the result; see examples/kinematics.rs.
    Ok(())
}
```

The full example checks that IK converged and prints:

```text
tcp: x=0.4586 m y=0.0000 m z=0.3962 m
ik: converged in 17 iterations, position error 0.0213 mm, orientation error 0.0001°
solution: [0.00 29.99 60.01 -0.00 60.00 0.00]°
```

The collision example checks one free and one colliding configuration:

```text
free: collision-free, clearance 36.6 mm
blocked: in collision, 3 contact(s), min distance -112.0 mm
```

The planning example plans around a blocking sphere and times the path:

```text
straight line: blocked
plan: 4 waypoints, cost 3.580, status Converged
trajectory: 423 points, duration 4.216 s
```

[Library examples](docs/library-examples.md) explains the const generic
capacities in these calls. Run `just` in the repository root to list the
development tasks.

### Create your first robot app

You need Rust 1.98+ (Copper 1.4), Git, and Python 3 with `venv` and pip on
Linux or macOS. Install the `repose` command once. It includes the template generator.

```sh
cargo install repose-cli
```

From a directory outside the Repose checkout:

```sh
repose new my_robot
cd my_robot
cargo run
```

`repose new` also writes `SECURITY.md`, fill-in CRA templates under
`compliance/cra/` and a GitHub Actions workflow. Run
[`repose audit`](tools/repose-cli/README.md#cra-readiness-evidence) in the app
directory to review CRA evidence gaps, verify the signed deployment and
compare its configuration with the project. Use `repose audit init` to add the
templates to an existing project. The [CRA integration guide](docs/cra-integration.md)
walks through roles, setup, release evidence and Repose component checks.

`repose new` pulls the robot-app template from
[repose-bridges](https://github.com/ReposeRobotics/repose-bridges), which keeps
the hardware bridges separate from this repository. The default profile is a
simulated SO-ARM100: the first `cargo run` builds the app and installs MuJoCo
into `.venv`, then Cargo starts the simulator, runs the program, and stops the
simulator on exit. Look for `Release -> Finished`. Use `cargo run -- --viewer`
to watch the arm on a desktop.

Edit **`src/program.rs`** first: change `Wait(1.0)` to `Wait(2.0)` and
`cargo run` again. For real robots, use `repose new my_robot --robot ur5e` or
`--robot igus_rebel`; these profiles move hardware (see the
[URSim guide](https://getrepose.dev/get-started/ursim) to simulate a UR5e).

### Full pipeline: Copper RON and simulation

Every task is generic over its joint count and capacities, and you name it
directly in RON. Applications don't wrap library tasks:

```ron
(
    id: "planner",
    type: "repose_joint_rrt_star::CuJointRrtStarTask<6>",
    background: true,
    config: {"chain": "igus_rebel", "collision_model": "igus_rebel"},
),
(id: "follower", type: "repose_trajectory::CuFollowTrajectoryTask<6, 1024>"),
```

The [MuJoCo simulator example](examples/mujoco_rebel/README.md) runs the full
goal → plan → time → follow → control loop, configured entirely in RON.

## Crates

| Crate | What it does |
|---|---|
| [`repose`](components/libs/repose) | Umbrella crate; re-exports the runtime crates, plus the MuJoCo bridge behind `mujoco-sim` |
| [`repose-kinematics`](components/libs/repose_kinematics) | FK, space/body Jacobians, DLS and differential IK, rigid-body dynamics, servo task, igus ReBeL model |
| [`repose-collision`](components/libs/repose_collision) | Sphere/capsule models, exact signed distance, planning scene, collision tasks and monitor |
| [`repose-robot-description`](components/libs/repose_robot_description) | Startup URDF/SRDF import into fixed-size kinematic, collision, and inertial models |
| [`repose-robot-interface`](components/libs/repose_robot_interface) | Vendor-neutral robot bridge contract: channels and session rules |
| [`repose-trajectory`](components/libs/repose_trajectory) | Fixed-capacity trajectories, timing profiles, Cartesian TCP-zone blending, bumpless classical/policy setpoint mux |
| [`repose-motion-planning`](components/tasks/repose_motion_planning) | `CuJointPlanner` contract, anytime planner task, built-in planners, pose and Cartesian planning |
| [`repose-joint-rrt-star`](components/tasks/repose_joint_rrt_star) | Informed RRT* with rewiring and shortcutting |
| [`repose-policy-rl`](components/tasks/repose_policy_rl) | ONNX RL, ACT, Diffusion, and VLA policy tasks, temporal ensembling, OOD guardrails (`std`) |
| [`repose-safety`](components/tasks/repose_safety) | Real-time safety shield: collision, TCP workspace fence, speed limit, braking lookahead, `CuSafetyReport` |
| [`repose-controller`](components/tasks/repose_controller) | Position, velocity, PD effort, and inverse-dynamics joint controller with watchdog and rate limiting |
| [`repose-incident`](components/libs/repose_incident) | Black-box incident detector, root-cause blame attribution, and counterfactual checkpoint regression gating (`std`) |
| [`repose-io`](components/tasks/repose_io) | Digital IO payloads and an IO-driven gripper task |
| [`repose-mujoco-sim`](components/bridges/repose_mujoco_sim) | Generic `CuMujocoSimBridge<N>` TCP/JSON bridge to a MuJoCo sidecar (`std`) |

## Documentation

| Guide | Covers |
|---|---|
| [Library examples](docs/library-examples.md) | Simulator-free examples, const generic capacities, planner seeds |
| [Robot configuration](docs/robot-configuration.md) | Chain presets, inline chains, typed joint units, URDF/SRDF import |
| [Motion planning](docs/motion-planning.md) | The planner contract, choosing a planner, planning-scene snapshots |
| [Pose planning](docs/pose-planning.md) | Pose goals, straight TCP moves, RON wiring |
| [Continuous motion and TCP zones](docs/trajectories.md) | Cartesian blending, timing profiles, follower interpolation |
| [Benchmarks](docs/benchmarks.md) | Method, full results, how to reproduce them |
| [API conventions](docs/api-conventions.md) | Params structs, constructors, units, visibility |
| [Versioning](docs/versioning.md) · [Migration 0.8](docs/migration-0.8.md) | Release policy and upgrade notes |

Using a coding agent? [`skills/`](skills/README.md) has Agent Skills that teach
it the Repose API, conventions, and RON config shapes.

## Contributing

Read [CONTRIBUTING.md](CONTRIBUTING.md) first. In short, work on a branch, run
`just fmt` and `just pr-check`, and record user-visible changes in
[CHANGELOG.md](CHANGELOG.md).

## License

Apache 2.0. See [License.md](License.md).
