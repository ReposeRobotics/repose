//! Adversarial tests for operational guardrails: zero-velocity teleports,
//! swept tunneling, measured-velocity braking, robot faults, latched holds,
//! fail-closed `require_scene`, non-motion sanitization, and acceleration limits.

use crate::CuHoldRelease;
use crate::CuSafetyReport;
use crate::CuSafetyShieldParams;
use crate::CuSafetyShieldTask;
use crate::CuSafetyVerdict;
use crate::CuSafetyWitness;
use bincode::enc::EncoderImpl;
use bincode::enc::write::SliceWriter;
use cu_spatial_payloads::Transform3D;
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Time;
use cu29::units::si::f64::Velocity;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use cu29::units::si::velocity::meter_per_second;
use repose_collision::CuCollisionShape;
use repose_collision::CuPlanningScene;
use repose_collision::CuSphere;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuRobotPreset;
use repose_kinematics::CuRobotStatus;
use repose_kinematics::igus_rebel_chain;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;

type Shield = CuSafetyShieldTask<6>;

fn params() -> CuSafetyShieldParams<6> {
    CuSafetyShieldParams {
        chain: Some(CuRobotPreset::IgusRebel.into()),
        collision_model: Some(CuRobotPreset::IgusRebel.into()),
        ..Default::default()
    }
}

fn rad_pos(q: [f64; 6]) -> [CuJointPosition; 6] {
    q.map(|v| CuJointPosition::Revolute(Angle::new::<radian>(v)))
}

fn sp_full(
    q: [f64; 6],
    v: [f64; 6],
    a: [f64; 6],
    status: CuFollowStatus,
) -> CuTrajectoryFollowOutput<6> {
    let positions = rad_pos(q);
    CuTrajectoryFollowOutput {
        positions,
        velocities: core::array::from_fn(|j| CuJointVelocity::from_coordinate(positions[j], v[j])),
        accelerations: core::array::from_fn(|j| {
            CuJointAcceleration::from_coordinate(positions[j], a[j])
        }),
        status,
    }
}

fn sp(q: [f64; 6], v: [f64; 6]) -> CuTrajectoryFollowOutput<6> {
    sp_full(q, v, [0.0; 6], CuFollowStatus::Running)
}

fn state(q: [f64; 6], v: [f64; 6], status: CuRobotStatus) -> CuJointStatePayload<6> {
    let positions = rad_pos(q);
    CuJointStatePayload {
        status,
        positions,
        velocities: core::array::from_fn(|j| CuJointVelocity::from_coordinate(positions[j], v[j])),
    }
}

fn tcp(q: [f64; 6]) -> [f64; 3] {
    let mut frames = [Transform3D::<f64>::identity(); 6];
    let mut ee = Transform3D::<f64>::identity();
    igus_rebel_chain()
        .forward_frames(&rad_pos(q), &mut frames, &mut ee)
        .unwrap();
    let m = ee.to_matrix();
    [m[0][3], m[1][3], m[2][3]]
}

/// A thin obstacle at the TCP of the straight-up pose: clear of both
/// `[0, ±0.4, 0, ...]` but in the way of the segment between them.
fn thin_obstacle_scene() -> CuPlanningScene {
    let p = tcp([0.0; 6]);
    let m = Length::new::<meter>;
    let mut scene = CuPlanningScene::new();
    scene
        .add_obstacle(
            CuCollisionShape::Sphere(CuSphere::new([m(p[0]), m(p[1]), m(p[2])], m(0.01)).unwrap()),
            None,
        )
        .unwrap();
    scene
}

const LEFT: [f64; 6] = [0.0, -0.4, 0.0, 0.0, 0.0, 0.0];
const RIGHT: [f64; 6] = [0.0, 0.4, 0.0, 0.0, 0.0, 0.0];

struct Run {
    task: Shield,
    out_sp: CuTrajectoryFollowOutput<6>,
    out_rep: CuSafetyReport,
}

impl Run {
    fn new(params: CuSafetyShieldParams<6>) -> Self {
        Self {
            task: Shield::from_params(params).unwrap(),
            out_sp: CuTrajectoryFollowOutput::default(),
            out_rep: CuSafetyReport::default(),
        }
    }

    fn step(
        &mut self,
        sp: Option<&CuTrajectoryFollowOutput<6>>,
        st: Option<&CuJointStatePayload<6>>,
        scene: Option<&CuPlanningScene>,
    ) -> CuSafetyVerdict {
        self.task
            .evaluate(sp, st, scene, &mut self.out_sp, &mut self.out_rep)
            .unwrap();
        self.out_rep.verdict
    }
}

#[test]
fn zero_velocity_teleport_caught_by_finite_difference() {
    let mut r = Run::new(CuSafetyShieldParams {
        cycle_period: Some(Time::new::<second>(0.01)),
        ..params()
    });
    let home = sp([0.0; 6], [0.0; 6]);
    assert_eq!(r.step(Some(&home), None, None), CuSafetyVerdict::Clear);

    // 0.3 rad in one 10 ms cycle = 30 rad/s on joint 1, commanded at zero velocity.
    let jump = sp([0.0, 0.3, 0.0, 0.0, 0.0, 0.0], [0.0; 6]);
    assert_eq!(
        r.step(Some(&jump), None, None),
        CuSafetyVerdict::HeldJointLimits
    );
    assert_eq!(r.out_rep.witness, CuSafetyWitness::Joint { index: 1 });
    assert_eq!(r.out_sp.positions, home.positions);
    assert_eq!(r.out_sp.status, CuFollowStatus::Finished);

    // Repeating the jumped pose next cycle must not be accepted either.
    assert_eq!(
        r.step(Some(&jump), None, None),
        CuSafetyVerdict::HeldJointLimits
    );

    // A small step within max_velocity passes.
    let small = sp([0.0, 0.01, 0.0, 0.0, 0.0, 0.0], [0.0; 6]);
    assert_eq!(r.step(Some(&small), None, None), CuSafetyVerdict::Clear);
}

#[test]
fn zero_velocity_step_counts_toward_tcp_speed() {
    let mut r = Run::new(CuSafetyShieldParams {
        cycle_period: Some(Time::new::<second>(0.01)),
        max_tcp_speed: Some(Velocity::new::<meter_per_second>(0.5)),
        ..params()
    });
    assert_eq!(
        r.step(Some(&sp([0.0; 6], [0.0; 6])), None, None),
        CuSafetyVerdict::Clear
    );
    // 0.02 rad / 10 ms = 2 rad/s (< 2.16 rad/s joint limit) on the shoulder moves
    // the TCP at roughly 1.4 m/s even though the commanded velocity is zero.
    let step = sp([0.0, 0.02, 0.0, 0.0, 0.0, 0.0], [0.0; 6]);
    assert_eq!(
        r.step(Some(&step), None, None),
        CuSafetyVerdict::HeldTcpSpeed
    );
    assert!(r.out_rep.tcp_speed.get::<meter_per_second>() > 0.5);
}

#[test]
fn measured_velocity_drives_braking_lookahead() {
    let p0 = tcp([0.0; 6]);
    let m = Length::new::<meter>;
    let ws = crate::CuWorkspaceBounds::new(
        [m(p0[0] - 0.05), m(p0[1] - 0.05), m(p0[2] - 0.05)],
        [m(p0[0] + 0.05), m(p0[1] + 0.05), m(p0[2] + 0.05)],
    )
    .unwrap();
    let mut r = Run::new(CuSafetyShieldParams {
        workspace: Some(ws),
        braking_horizon: Some(Time::new::<second>(0.1)),
        ..params()
    });
    let still = sp([0.0; 6], [0.0; 6]);
    let at_rest = state([0.0; 6], [0.0; 6], CuRobotStatus::Ready);
    assert_eq!(
        r.step(Some(&still), Some(&at_rest), None),
        CuSafetyVerdict::Clear
    );

    // The robot is still moving at 2 rad/s on the shoulder although the
    // setpoint commands zero velocity: braking must use the measured velocity.
    let coasting = state(
        [0.0; 6],
        [0.0, 2.0, 0.0, 0.0, 0.0, 0.0],
        CuRobotStatus::Ready,
    );
    assert_eq!(
        r.step(Some(&still), Some(&coasting), None),
        CuSafetyVerdict::HeldBrakingLookahead
    );
    assert!(matches!(
        r.out_rep.witness,
        CuSafetyWitness::WorkspaceAxis { .. }
    ));
}

#[test]
fn braking_sweep_catches_thin_obstacle_between_endpoints() {
    let scene = thin_obstacle_scene();
    // 2 rad/s * 0.4 s carries the shoulder from -0.4 to +0.4 rad through the obstacle.
    let moving = sp(LEFT, [0.0, 2.0, 0.0, 0.0, 0.0, 0.0]);
    let horizon = Some(Time::new::<second>(0.4));

    let mut endpoint_only = Run::new(CuSafetyShieldParams {
        braking_horizon: horizon,
        sweep_resolution: None,
        ..params()
    });
    assert_eq!(
        endpoint_only.step(Some(&moving), None, Some(&scene)),
        CuSafetyVerdict::Clear,
        "endpoint-only lookahead tunnels through the obstacle"
    );

    let mut swept = Run::new(CuSafetyShieldParams {
        braking_horizon: horizon,
        ..params()
    });
    assert_eq!(
        swept.step(Some(&moving), None, Some(&scene)),
        CuSafetyVerdict::HeldBrakingLookahead
    );
    assert!(matches!(
        swept.out_rep.witness,
        CuSafetyWitness::Environment {
            obstacle_index: 0,
            ..
        }
    ));
}

#[test]
fn path_sweep_catches_zero_velocity_teleport_through_obstacle() {
    let scene = thin_obstacle_scene();
    let left = sp(LEFT, [0.0; 6]);
    let right = sp(RIGHT, [0.0; 6]);

    let mut endpoint_only = Run::new(CuSafetyShieldParams {
        sweep_resolution: None,
        ..params()
    });
    assert_eq!(
        endpoint_only.step(Some(&left), None, Some(&scene)),
        CuSafetyVerdict::Clear
    );
    assert_eq!(
        endpoint_only.step(Some(&right), None, Some(&scene)),
        CuSafetyVerdict::Clear
    );

    let mut swept = Run::new(params());
    assert_eq!(
        swept.step(Some(&left), None, Some(&scene)),
        CuSafetyVerdict::Clear
    );
    assert_eq!(
        swept.step(Some(&right), None, Some(&scene)),
        CuSafetyVerdict::HeldCollision
    );
    assert!(matches!(
        swept.out_rep.witness,
        CuSafetyWitness::Environment {
            obstacle_index: 0,
            ..
        }
    ));
    assert_eq!(swept.out_sp.positions, left.positions);
}

#[test]
fn unsweepable_step_fails_closed() {
    let mut r = Run::new(CuSafetyShieldParams {
        sweep_resolution: Some(0.01), // 64 samples cover at most 0.64 rad
        ..params()
    });
    assert_eq!(
        r.step(Some(&sp(LEFT, [0.0; 6])), None, None),
        CuSafetyVerdict::Clear
    );
    assert_eq!(
        r.step(Some(&sp(RIGHT, [0.0; 6])), None, None),
        CuSafetyVerdict::HeldJointLimits
    );
    assert_eq!(r.out_rep.witness, CuSafetyWitness::Joint { index: 1 });
}

#[test]
fn emergency_stop_and_fault_hold_without_motion() {
    let mut r = Run::new(params());
    let target = sp([0.0, 0.1, 0.0, 0.0, 0.0, 0.0], [0.0; 6]);
    let ok = state([0.0; 6], [0.0; 6], CuRobotStatus::Ready);
    assert_eq!(
        r.step(Some(&target), Some(&ok), None),
        CuSafetyVerdict::Clear
    );

    let estop = state(
        [0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0; 6],
        CuRobotStatus::EmergencyStop,
    );
    assert_eq!(
        r.step(Some(&target), Some(&estop), None),
        CuSafetyVerdict::HeldRobotFault
    );
    assert_eq!(r.out_rep.witness, CuSafetyWitness::EmergencyStop);
    assert_eq!(r.out_sp.status, CuFollowStatus::Idle);
    assert_eq!(r.out_sp.positions, estop.positions);
    assert!(r.out_sp.velocities.iter().all(|v| v.si_value() == 0.0));
    assert!(r.task.last_safe().is_none());

    let fault = state(
        [0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0; 6],
        CuRobotStatus::Fault(7),
    );
    assert_eq!(
        r.step(None, Some(&fault), None),
        CuSafetyVerdict::HeldRobotFault
    );
    assert_eq!(r.out_rep.witness, CuSafetyWitness::RobotFault { code: 7 });

    // Recovery re-anchors on the measured configuration.
    let recovered = state(
        [0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0; 6],
        CuRobotStatus::Ready,
    );
    assert_eq!(r.step(None, Some(&recovered), None), CuSafetyVerdict::Clear);
    assert_eq!(r.task.last_safe(), Some(&recovered.positions));
}

#[test]
fn manual_latch_holds_until_reset() {
    let mut r = Run::new(CuSafetyShieldParams {
        hold_release: CuHoldRelease::Manual,
        ..params()
    });
    let home = sp([0.0; 6], [0.0; 6]);
    let too_fast = sp([0.0; 6], [0.0, 0.0, 2.5, 0.0, 0.0, 0.0]);
    assert_eq!(r.step(Some(&home), None, None), CuSafetyVerdict::Clear);
    assert_eq!(
        r.step(Some(&too_fast), None, None),
        CuSafetyVerdict::HeldJointLimits
    );
    assert_eq!(r.task.latched(), Some(CuSafetyWitness::Joint { index: 2 }));

    // Safe setpoints and idle upstream do not release a manual latch.
    for input in [Some(&home), None] {
        assert_eq!(r.step(input, None, None), CuSafetyVerdict::HeldLatched);
        assert_eq!(r.out_rep.witness, CuSafetyWitness::Joint { index: 2 });
        assert_eq!(r.out_sp.positions, home.positions);
        assert!(r.out_sp.velocities.iter().all(|v| v.si_value() == 0.0));
    }

    r.task.reset_hold();
    assert_eq!(r.step(Some(&home), None, None), CuSafetyVerdict::Clear);
    assert_eq!(r.out_sp, home);
}

#[test]
fn on_idle_latch_releases_when_upstream_stops() {
    let mut r = Run::new(CuSafetyShieldParams {
        hold_release: CuHoldRelease::OnIdle,
        ..params()
    });
    let home = sp([0.0; 6], [0.0; 6]);
    let too_fast = sp([0.0; 6], [0.0, 0.0, 2.5, 0.0, 0.0, 0.0]);
    let idle = sp_full([0.0; 6], [0.0; 6], [0.0; 6], CuFollowStatus::Idle);
    assert_eq!(r.step(Some(&home), None, None), CuSafetyVerdict::Clear);
    assert_eq!(
        r.step(Some(&too_fast), None, None),
        CuSafetyVerdict::HeldJointLimits
    );
    assert_eq!(
        r.step(Some(&home), None, None),
        CuSafetyVerdict::HeldLatched
    );
    assert_eq!(r.step(Some(&idle), None, None), CuSafetyVerdict::Clear);
    assert!(r.task.latched().is_none());
    assert_eq!(r.step(Some(&home), None, None), CuSafetyVerdict::Clear);
}

#[test]
fn automatic_release_does_not_latch() {
    let mut r = Run::new(params());
    let home = sp([0.0; 6], [0.0; 6]);
    let too_fast = sp([0.0; 6], [0.0, 0.0, 2.5, 0.0, 0.0, 0.0]);
    assert_eq!(
        r.step(Some(&too_fast), None, None),
        CuSafetyVerdict::HeldJointLimits
    );
    assert!(r.task.latched().is_none());
    assert_eq!(r.step(Some(&home), None, None), CuSafetyVerdict::Clear);
}

#[test]
fn require_scene_fails_closed_while_idle() {
    let mut r = Run::new(CuSafetyShieldParams {
        require_scene: true,
        ..params()
    });
    let idle = sp_full([0.0; 6], [0.0; 6], [0.0; 6], CuFollowStatus::Idle);
    assert_eq!(r.step(None, None, None), CuSafetyVerdict::HeldMissingScene);
    assert_eq!(r.out_sp.status, CuFollowStatus::Idle);
    assert_eq!(
        r.step(Some(&idle), None, None),
        CuSafetyVerdict::HeldMissingScene
    );
    assert_eq!(r.out_sp.status, CuFollowStatus::Idle);
    let scene = CuPlanningScene::new();
    assert_eq!(
        r.step(Some(&idle), None, Some(&scene)),
        CuSafetyVerdict::Clear
    );
}

#[test]
fn non_motion_payloads_are_sanitized() {
    let mut r = Run::new(params());
    let home = sp([0.0; 6], [0.0; 6]);
    assert_eq!(r.step(Some(&home), None, None), CuSafetyVerdict::Clear);

    for status in [CuFollowStatus::Idle, CuFollowStatus::ErrorEmptyTrajectory] {
        let mut bad = sp_full(
            [0.2; 6],
            [0.0, 0.0, 0.0, f64::NAN, 0.0, 0.0],
            [0.0; 6],
            status,
        );
        bad.positions[4] = CuJointPosition::Revolute(Angle::new::<radian>(f64::INFINITY));
        assert_eq!(
            r.step(Some(&bad), None, None),
            CuSafetyVerdict::HeldJointLimits
        );
        assert_eq!(r.out_rep.witness, CuSafetyWitness::Joint { index: 3 });
        assert_eq!(r.out_sp.status, status);
        assert_eq!(r.out_sp.positions, home.positions);
        assert!(r.out_sp.velocities.iter().all(|v| v.si_value() == 0.0));
        assert!(r.out_sp.accelerations.iter().all(|a| a.si_value() == 0.0));
    }

    // A well-formed idle setpoint keeps its positions but carries no motion.
    let idle = sp_full([0.2; 6], [1.0; 6], [3.0; 6], CuFollowStatus::Idle);
    assert_eq!(r.step(Some(&idle), None, None), CuSafetyVerdict::Clear);
    assert_eq!(r.out_sp.positions, idle.positions);
    assert!(r.out_sp.velocities.iter().all(|v| v.si_value() == 0.0));
}

#[test]
fn joint_acceleration_limit_enforced() {
    let mut r = Run::new(CuSafetyShieldParams {
        max_joint_acceleration: Some(5.0),
        ..params()
    });
    let ok = sp_full(
        [0.0; 6],
        [0.0; 6],
        [0.0, 0.0, 0.0, 4.9, 0.0, 0.0],
        CuFollowStatus::Running,
    );
    assert_eq!(r.step(Some(&ok), None, None), CuSafetyVerdict::Clear);
    let hard = sp_full(
        [0.0; 6],
        [0.0; 6],
        [0.0, 0.0, 0.0, -6.0, 0.0, 0.0],
        CuFollowStatus::Running,
    );
    assert_eq!(
        r.step(Some(&hard), None, None),
        CuSafetyVerdict::HeldJointLimits
    );
    assert_eq!(r.out_rep.witness, CuSafetyWitness::Joint { index: 3 });
}

#[test]
fn latch_survives_freeze_thaw_with_fixed_size() {
    fn freeze(task: &Shield, buf: &mut [u8]) -> usize {
        let mut encoder = EncoderImpl::new(SliceWriter::new(buf), bincode::config::standard());
        task.freeze(&mut encoder).unwrap();
        encoder.into_writer().bytes_written()
    }
    let manual = CuSafetyShieldParams {
        hold_release: CuHoldRelease::Manual,
        ..params()
    };
    let mut r = Run::new(manual.clone());
    let mut buf = [0_u8; 512];
    let len_unlatched = freeze(&r.task, &mut buf);

    let fault = state([0.0; 6], [0.0; 6], CuRobotStatus::Fault(0xDEAD_BEEF));
    assert_eq!(
        r.step(None, Some(&fault), None),
        CuSafetyVerdict::HeldRobotFault
    );
    let len_latched = freeze(&r.task, &mut buf);
    assert_eq!(len_unlatched, len_latched);

    let mut restored = Shield::from_params(manual).unwrap();
    let mut decoder = bincode::de::DecoderImpl::new(
        bincode::de::read::SliceReader::new(&buf[..len_latched]),
        bincode::config::standard(),
        (),
    );
    restored.thaw(&mut decoder).unwrap();
    assert_eq!(
        restored.latched(),
        Some(CuSafetyWitness::RobotFault { code: 0xDEAD_BEEF })
    );
}

#[test]
fn every_witness_round_trips_fixed_encoding() {
    let witnesses = [
        CuSafetyWitness::None,
        CuSafetyWitness::SelfCollision {
            shape_a: 1,
            shape_b: 2,
        },
        CuSafetyWitness::Environment {
            robot_shape: 3,
            obstacle_index: 4,
        },
        CuSafetyWitness::AttachedSelf {
            attached_index: 5,
            robot_shape: 6,
        },
        CuSafetyWitness::AttachedAttached {
            attached_a: 7,
            attached_b: 8,
        },
        CuSafetyWitness::AttachedEnvironment {
            attached_index: 9,
            obstacle_index: 10,
        },
        CuSafetyWitness::WorkspaceAxis {
            axis: 2,
            upper: true,
        },
        CuSafetyWitness::Joint { index: 5 },
        CuSafetyWitness::EmergencyStop,
        CuSafetyWitness::RobotFault { code: u32::MAX },
    ];
    for w in witnesses {
        assert_eq!(CuSafetyWitness::from_fixed(w.to_fixed()), w);
    }
}

#[test]
fn new_params_are_validated() {
    let bad = [
        CuSafetyShieldParams {
            cycle_period: Some(Time::new::<second>(0.0)),
            ..params()
        },
        CuSafetyShieldParams {
            max_joint_acceleration: Some(f64::NAN),
            ..params()
        },
        CuSafetyShieldParams {
            sweep_resolution: Some(-0.1),
            ..params()
        },
    ];
    for p in bad {
        assert!(Shield::from_params(p).is_err());
    }
}

#[cfg(feature = "std")]
#[test]
fn ron_configures_guardrails() {
    let cfg: ComponentConfig = ron::from_str(
        r#"#![enable(unwrap_newtypes)] {
            "chain": "igus_rebel",
            "collision_model": "igus_rebel",
            "cycle_period": 0.01,
            "max_joint_acceleration": 10.0,
            "sweep_resolution": 0.02,
            "hold_release": "on_idle",
        }"#,
    )
    .unwrap();
    let task = Shield::new(Some(&cfg), ()).unwrap();
    let p = task.params();
    assert_eq!(p.cycle_period.map(|t| t.get::<second>()), Some(0.01));
    assert_eq!(p.max_joint_acceleration, Some(10.0));
    assert_eq!(p.sweep_resolution, Some(0.02));
    assert_eq!(p.hold_release, CuHoldRelease::OnIdle);

    let defaults = Shield::new(
        Some(
            &ron::from_str::<ComponentConfig>(
                r#"#![enable(unwrap_newtypes)] {"chain": "igus_rebel", "collision_model": "igus_rebel"}"#,
            )
            .unwrap(),
        ),
        (),
    )
    .unwrap();
    assert_eq!(
        defaults.params().sweep_resolution,
        Some(crate::DEFAULT_SWEEP_RESOLUTION)
    );
    assert_eq!(defaults.params().hold_release, CuHoldRelease::Automatic);
}
