//! Unit tests for `repose-controller`.

use crate::CuControllerMode;
use crate::CuControllerParams;
use crate::CuControllerStatus;
use crate::CuControllerTask;
use crate::CuEffortGains;
use crate::CuEffortModel;
use crate::CuJointCommandPayload;
use crate::CuJointEffort;
use crate::CuRateLimit;
use cu29::prelude::*;
use cu29::units::si::acceleration::meter_per_second_squared;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_acceleration::radian_per_second_squared;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::Acceleration;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::AngularAcceleration;
use cu29::units::si::f64::AngularVelocity;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Mass;
use cu29::units::si::f64::MomentOfInertia;
use cu29::units::si::f64::Time;
use cu29::units::si::length::meter;
use cu29::units::si::mass::kilogram;
use cu29::units::si::moment_of_inertia::kilogram_square_meter;
use cu29::units::si::time::second;
use repose_kinematics::CuChainInertia;
use repose_kinematics::CuInverseDynamicsInput;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointAxis;
use repose_kinematics::CuJointLimits;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointSpec;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuKinematicChain;
use repose_kinematics::CuLinkInertia;
use repose_kinematics::CuRobotStatus;
use repose_kinematics::standard_gravity;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;

/// Pins the bincode wire encoding of `CuJointCommandPayload::efforts`: a
/// variant index (`Revolute` 0, `Prismatic` 1, `Fixed` 2) followed by the
/// SI value as a little-endian `f64` (none for `Fixed`). The field is last
/// in the payload, so its bytes are the tail of the encoded payload.
#[test]
fn command_effort_wire_encoding_is_pinned() {
    let payload = CuJointCommandPayload::<3> {
        efforts: [
            CuJointEffort::from_position(CuJointPosition::Revolute(Angle::default()), 1.5),
            CuJointEffort::from_position(CuJointPosition::Prismatic(Length::default()), -2.0),
            CuJointEffort::Fixed,
        ],
        ..CuJointCommandPayload::default()
    };
    let mut expected = [0u8; 19];
    expected[1..9].copy_from_slice(&1.5f64.to_le_bytes());
    expected[9] = 1;
    expected[10..18].copy_from_slice(&(-2.0f64).to_le_bytes());
    expected[18] = 2;

    let mut bytes = [0u8; 512];
    let len =
        bincode::encode_into_slice(&payload, &mut bytes, bincode::config::standard()).unwrap();
    let bytes = &bytes[..len];
    assert!(
        bytes.ends_with(&expected),
        "efforts encoding changed: {bytes:?}"
    );
    let (decoded, _): (CuJointCommandPayload<3>, usize) =
        bincode::decode_from_slice(bytes, bincode::config::standard()).unwrap();
    assert_eq!(decoded, payload);
}

fn follow(pos: f64, status: CuFollowStatus) -> CuTrajectoryFollowOutput<2> {
    CuTrajectoryFollowOutput {
        positions: [CuJointPosition::Revolute(Angle::new::<radian>(pos)); 2],
        velocities: [CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(0.1)); 2],
        accelerations: [CuJointAcceleration::default(); 2],
        status,
    }
}

fn with_limit(limit: f64) -> CuControllerTask<2> {
    CuControllerTask::from_params(CuControllerParams {
        tracking_error_limit: limit,
        ..CuControllerParams::default()
    })
    .unwrap()
}

fn state(pos: f64) -> CuJointStatePayload<2> {
    CuJointStatePayload {
        status: CuRobotStatus::Ready,
        positions: [CuJointPosition::Revolute(Angle::new::<radian>(pos)); 2],
        velocities: [CuJointVelocity::default(); 2],
    }
}

fn run(
    task: &mut CuControllerTask<2>,
    setpoint: Option<CuTrajectoryFollowOutput<2>>,
    state: Option<CuJointStatePayload<2>>,
) -> CuJointCommandPayload<2> {
    let setpoint_msg = CuMsg::new(setpoint);
    let state_msg = CuMsg::new(state);
    let input = (&setpoint_msg, &state_msg);
    let mut output = CuMsg::<CuJointCommandPayload<2>>::default();
    let (ctx, _clock) = CuContext::new_mock_clock();
    task.process(&ctx, &input, &mut output).unwrap();
    output.payload().unwrap().clone()
}

#[test]
fn test_idle_follower_holds_measured_state_not_its_positions() {
    // Follower idle (never started, or cancelled) with placeholder zero
    // positions 0.3 rad from the measured state: hold, never chase zero.
    for held in [0.0, 0.1] {
        let mut task = CuControllerTask::<2>::default();
        let out = run(
            &mut task,
            Some(follow(held, CuFollowStatus::Idle)),
            Some(state(0.3)),
        );
        assert_eq!(out.status, CuControllerStatus::Idle);
        assert_eq!(out.positions[0].si_value(), 0.3);
        assert_eq!(out.positions[1].si_value(), 0.3);
    }
}

#[test]
fn test_follower_cancel_then_idle_cycles_hold_measured_state() {
    use repose_trajectory::{CuFollowTrajectoryTask, CuTrajectoryPayload};
    let (ctx, _clock) = CuContext::new_mock_clock();
    let mut follower = CuFollowTrajectoryTask::<2>::default();
    let mut controller = CuControllerTask::<2>::default();
    let mut follow_out = CuMsg::<CuTrajectoryFollowOutput<2>>::default();
    let state_msg = CuMsg::new(Some(state(0.3)));
    let mut cmd = CuMsg::<CuJointCommandPayload<2>>::default();
    let cancel = CuMsg::new(Some(CuTrajectoryPayload::<2>::new()));
    follower.process(&ctx, &cancel, &mut follow_out).unwrap();
    controller
        .process(&ctx, &(&follow_out, &state_msg), &mut cmd)
        .unwrap();
    assert_eq!(cmd.payload().unwrap().status, CuControllerStatus::Fault);
    assert_eq!(cmd.payload().unwrap().positions[0].si_value(), 0.3);
    for _ in 0..3 {
        follower
            .process(&ctx, &CuMsg::new(None), &mut follow_out)
            .unwrap();
        controller
            .process(&ctx, &(&follow_out, &state_msg), &mut cmd)
            .unwrap();
        let out = cmd.payload().unwrap();
        assert_eq!(out.status, CuControllerStatus::Fault);
        assert_eq!(out.positions[0].si_value(), 0.3);
        assert_eq!(out.positions[1].si_value(), 0.3);
    }
}

#[test]
fn test_idle_holds_measured_state() {
    let mut task = CuControllerTask::<2>::default();
    let out = run(&mut task, None, Some(state(0.3)));
    assert_eq!(out.status, CuControllerStatus::Idle);
    assert_eq!(out.positions[0].si_value(), 0.3);
}

#[test]
fn test_running_mirrors_setpoint() {
    let mut task = CuControllerTask::<2>::default();
    let out = run(
        &mut task,
        Some(follow(0.4, CuFollowStatus::Running)),
        Some(state(0.35)),
    );
    assert_eq!(out.status, CuControllerStatus::Running);
    assert_eq!(out.positions[0].si_value(), 0.4);
    assert!((out.max_tracking_error.si_value() - 0.05).abs() < 1e-12);
}

#[test]
fn test_finished_holds() {
    let mut task = CuControllerTask::<2>::default();
    let out = run(
        &mut task,
        Some(follow(0.4, CuFollowStatus::Finished)),
        Some(state(0.4)),
    );
    assert_eq!(out.status, CuControllerStatus::Holding);
}

#[test]
fn test_tracking_fault_holds_measured() {
    let mut task = with_limit(0.1);
    let out = run(
        &mut task,
        Some(follow(1.0, CuFollowStatus::Running)),
        Some(state(0.0)),
    );
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_eq!(out.positions[0].si_value(), 0.0);
}

#[test]
fn test_setpoint_without_state_faults() {
    let mut task = CuControllerTask::<2>::default();
    let out = run(&mut task, Some(follow(0.4, CuFollowStatus::Running)), None);
    assert_eq!(out.status, CuControllerStatus::Fault);
}

#[test]
fn test_effort_mode_computes_pd_effort() {
    let mut task = with_limit(0.5);
    task.set_mode(CuControllerMode::Effort);
    task.set_effort_gains(CuEffortGains::uniform(10.0, 2.0))
        .unwrap();
    let out = run(
        &mut task,
        Some(follow(0.5, CuFollowStatus::Running)),
        Some(state(0.0)),
    );
    assert_eq!(out.mode, CuControllerMode::Effort);
    assert_eq!(out.status, CuControllerStatus::Running);
    // tau = 10 * (0.5 - 0) + 2 * (0.1 - 0) = 5.2 N m
    assert!((out.efforts[0].si_value() - 5.2).abs() < 1e-9);
}

#[test]
fn test_effort_fault_outputs_zero_effort() {
    let mut task = with_limit(0.1);
    task.set_mode(CuControllerMode::Effort);
    let out = run(
        &mut task,
        Some(follow(1.0, CuFollowStatus::Running)),
        Some(state(0.0)),
    );
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_eq!(out.efforts[0].si_value(), 0.0);
}

#[test]
fn test_velocity_mode_tags_command() {
    let mut task = with_limit(0.5);
    task.set_mode(CuControllerMode::Velocity);
    let out = run(
        &mut task,
        Some(follow(0.4, CuFollowStatus::Running)),
        Some(state(0.35)),
    );
    assert_eq!(out.mode, CuControllerMode::Velocity);
    assert_eq!(out.status, CuControllerStatus::Running);
    assert_eq!(out.efforts[0].si_value(), 0.0);
}

#[test]
fn test_freeze_thaw_round_trip() {
    let mut task = with_limit(0.25);
    let _ = run(
        &mut task,
        Some(follow(0.4, CuFollowStatus::Running)),
        Some(state(0.35)),
    );
    let mut bytes = [0u8; 256];
    let mut encoder = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut bytes),
        bincode::config::standard(),
    );
    task.freeze(&mut encoder).unwrap();
    let len = encoder.into_writer().bytes_written();
    let mut restored = CuControllerTask::<2>::default();
    restored
        .thaw(&mut bincode::de::DecoderImpl::new(
            bincode::de::read::SliceReader::new(&bytes[..len]),
            bincode::config::standard(),
            (),
        ))
        .unwrap();
    assert_eq!(restored.last_command[0].si_value(), 0.4);
    assert_eq!(restored.last_status, CuControllerStatus::Running);
}

#[test]
fn test_invalid_params_rejected() {
    let bad = |p: CuControllerParams<2>| CuControllerTask::<2>::from_params(p).is_err();
    let d = CuControllerParams::<2>::default();
    assert!(bad(CuControllerParams {
        tracking_error_limit: 0.0,
        ..d
    }));
    assert!(bad(CuControllerParams {
        tracking_error_limit: f64::NAN,
        ..d
    }));
    assert!(bad(CuControllerParams {
        state_timeout: Some(Time::new::<second>(0.0)),
        ..d
    }));
    let rate = CuRateLimit {
        max_speed: 1.0,
        max_acceleration: 2.0,
    };
    assert!(bad(CuControllerParams {
        rate_limit: Some(CuRateLimit {
            max_speed: -1.0,
            ..rate
        }),
        ..d
    }));
    assert!(bad(CuControllerParams {
        rate_limit: Some(CuRateLimit {
            max_acceleration: f64::INFINITY,
            ..rate
        }),
        ..d
    }));
    assert!(bad(CuControllerParams {
        mode: CuControllerMode::Velocity,
        rate_limit: Some(rate),
        ..d
    }));
    assert!(bad(CuControllerParams {
        effort_gains: CuEffortGains::uniform(-1.0, 0.0),
        ..d
    }));
    assert!(!bad(CuControllerParams {
        rate_limit: Some(rate),
        ..d
    }));
}

#[test]
fn test_set_effort_gains_rejects_invalid() {
    let mut task = CuControllerTask::<2>::default();
    assert!(
        task.set_effort_gains(CuEffortGains::uniform(f64::NAN, 1.0))
            .is_err()
    );
    // One bad entry is enough, in either array.
    for bad in [
        CuEffortGains {
            kp: [10.0, -1.0],
            kv: [1.0, 1.0],
        },
        CuEffortGains {
            kp: [10.0, 10.0],
            kv: [f64::INFINITY, 1.0],
        },
    ] {
        assert!(task.set_effort_gains(bad).is_err());
    }
    assert_eq!(task.params().effort_gains, CuEffortGains::default());
    assert_eq!(CuEffortGains::<2>::default().kp, [20.0; 2]);
    assert_eq!(CuEffortGains::<2>::default().kv, [0.8; 2]);
}

/// Planar two-link arm swinging about `y`, a point mass on each link.
fn arm_chain() -> CuKinematicChain<2> {
    let joint = |x: f64| {
        CuJointSpec::revolute(
            [x, 0.0, 0.0].map(Length::new::<meter>),
            [Angle::new::<radian>(0.0); 3],
            CuJointAxis::PosY,
            CuJointLimits::revolute(
                Angle::new::<radian>(-3.0),
                Angle::new::<radian>(3.0),
                AngularVelocity::new::<radian_per_second>(2.0),
            ),
        )
    };
    CuKinematicChain::new([joint(0.0), joint(0.3)])
}

fn arm_inertia() -> CuChainInertia<2> {
    let link = |mass: f64, x: f64| {
        CuLinkInertia::new(
            Mass::new::<kilogram>(mass),
            [x, 0.0, 0.0].map(Length::new::<meter>),
            [MomentOfInertia::new::<kilogram_square_meter>(0.0); 6],
        )
        .unwrap()
    };
    CuChainInertia::new([link(2.0, 0.15), link(1.0, 0.1)]).unwrap()
}

fn effort_task(model: bool) -> CuControllerTask<2> {
    CuControllerTask::from_params(CuControllerParams {
        mode: CuControllerMode::Effort,
        effort_gains: CuEffortGains {
            kp: [10.0, 4.0],
            kv: [2.0, 0.5],
        },
        effort_model: model.then(|| CuEffortModel::new(arm_chain(), arm_inertia())),
        ..CuControllerParams::default()
    })
    .unwrap()
}

fn rad(v: [f64; 2]) -> [CuJointPosition; 2] {
    v.map(|v| CuJointPosition::Revolute(Angle::new::<radian>(v)))
}

fn rad_s(v: [f64; 2]) -> [CuJointVelocity; 2] {
    v.map(|v| CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(v)))
}

const Q: [f64; 2] = [0.2, -0.4];
const QD: [f64; 2] = [0.3, -0.2];
const Q_DES: [f64; 2] = [0.25, -0.3];
const QD_DES: [f64; 2] = [0.5, 0.7];
const QDD_DES: [f64; 2] = [1.5, -2.0];

fn rad_s2(v: [f64; 2]) -> [CuJointAcceleration; 2] {
    v.map(|v| {
        CuJointAcceleration::Revolute(AngularAcceleration::new::<radian_per_second_squared>(v))
    })
}

fn arm_state() -> CuJointStatePayload<2> {
    CuJointStatePayload {
        status: CuRobotStatus::Ready,
        positions: rad(Q),
        velocities: rad_s(QD),
    }
}

fn arm_setpoint() -> CuTrajectoryFollowOutput<2> {
    CuTrajectoryFollowOutput {
        positions: rad(Q_DES),
        velocities: rad_s(QD_DES),
        accelerations: rad_s2(QDD_DES),
        status: CuFollowStatus::Running,
    }
}

/// Reference model efforts straight from `repose-kinematics`, at zero
/// acceleration.
fn arm_model_efforts(velocities: [f64; 2]) -> [f64; 2] {
    arm_model_efforts_at(velocities, [0.0; 2])
}

fn arm_model_efforts_at(velocities: [f64; 2], accelerations: [f64; 2]) -> [f64; 2] {
    let accelerations = rad_s2(accelerations);
    let mut out = [CuJointEffort::default(); 2];
    arm_chain()
        .inverse_dynamics(
            &arm_inertia(),
            &CuInverseDynamicsInput::new(
                &rad(Q),
                &rad_s(velocities),
                &accelerations,
                standard_gravity(),
            ),
            &mut out,
        )
        .unwrap();
    out.map(CuJointEffort::si_value)
}

fn assert_efforts(out: &CuJointCommandPayload<2>, expected: [f64; 2]) {
    for (j, (effort, expected)) in out.efforts.iter().zip(expected).enumerate() {
        assert!(
            (effort.si_value() - expected).abs() < 1e-12,
            "joint {j}: {} vs {expected}",
            effort.si_value()
        );
    }
}

/// PD term of `effort_task` for the arm state and setpoint.
fn arm_pd() -> [f64; 2] {
    [
        10.0 * (Q_DES[0] - Q[0]) + 2.0 * (QD_DES[0] - QD[0]),
        4.0 * (Q_DES[1] - Q[1]) + 0.5 * (QD_DES[1] - QD[1]),
    ]
}

#[test]
fn test_effort_gains_apply_per_joint() {
    let mut task = effort_task(false);
    let out = run(&mut task, Some(arm_setpoint()), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Running);
    assert_efforts(&out, arm_pd());
    // Equal errors on both joints (0.5 rad, 0.1 rad/s): each joint
    // answers with its own gains.
    let out = run(
        &mut task,
        Some(follow(0.5, CuFollowStatus::Running)),
        Some(state(0.0)),
    );
    assert_efforts(&out, [10.0 * 0.5 + 2.0 * 0.1, 4.0 * 0.5 + 0.5 * 0.1]);
}

#[test]
fn test_effort_feedforward_is_inverse_dynamics_plus_pd() {
    let mut task = effort_task(true);
    let out = run(&mut task, Some(arm_setpoint()), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Running);
    // Model at the measured positions and the desired velocities and
    // accelerations, so the inertial term is fed forward.
    let model = arm_model_efforts_at(QD_DES, QDD_DES);
    let zero_acceleration = arm_model_efforts(QD_DES);
    assert!(
        (model[0] - zero_acceleration[0]).abs() > 1e-3
            && (model[1] - zero_acceleration[1]).abs() > 1e-3,
        "inertial term matters"
    );
    let gravity = arm_model_efforts([0.0; 2]);
    assert!(
        (model[0] - gravity[0]).abs() > 1e-3,
        "velocity terms matter"
    );
    assert!(gravity[0].abs() > 1.0);
    let pd = arm_pd();
    assert_efforts(&out, [model[0] + pd[0], model[1] + pd[1]]);
}

#[test]
fn test_effort_hold_is_gravity_plus_damping_with_model() {
    let gravity = arm_model_efforts([0.0; 2]);
    let expected = [gravity[0] - 2.0 * QD[0], gravity[1] - 0.5 * QD[1]];
    // Idle: no setpoint yet.
    let mut task = effort_task(true);
    let out = run(&mut task, None, Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Idle);
    assert_efforts(&out, expected);
    // Tracking fault.
    let far = CuTrajectoryFollowOutput {
        positions: rad([2.0, -0.3]),
        ..arm_setpoint()
    };
    let out = run(&mut task, Some(far), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_efforts(&out, expected);
}

#[test]
fn test_effort_hold_is_pure_damping_without_model() {
    let expected = [-2.0 * QD[0], -0.5 * QD[1]];
    let mut task = effort_task(false);
    let out = run(&mut task, None, Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Idle);
    assert_efforts(&out, expected);
    let far = CuTrajectoryFollowOutput {
        positions: rad([2.0, -0.3]),
        ..arm_setpoint()
    };
    let out = run(&mut task, Some(far), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_efforts(&out, expected);
}

#[test]
fn test_effort_without_usable_state_is_zero_with_model() {
    let mut task = effort_task(true);
    let out = run(&mut task, Some(arm_setpoint()), None);
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_efforts(&out, [0.0; 2]);
    let not_ready = CuJointStatePayload {
        status: CuRobotStatus::NotReady,
        ..arm_state()
    };
    let out = run(&mut task, Some(arm_setpoint()), Some(not_ready));
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_efforts(&out, [0.0; 2]);
}

#[test]
fn test_effort_feedforward_acceleration_scales_the_inertial_term() {
    let mut task = effort_task(true);
    let out = run(&mut task, Some(arm_setpoint()), Some(arm_state()));
    let rest = CuTrajectoryFollowOutput {
        accelerations: rad_s2([0.0; 2]),
        ..arm_setpoint()
    };
    let out_rest = run(&mut task, Some(rest), Some(arm_state()));
    // Same PD, so the difference is exactly M(q) * qdd_des.
    let inertial = [
        out.efforts[0].si_value() - out_rest.efforts[0].si_value(),
        out.efforts[1].si_value() - out_rest.efforts[1].si_value(),
    ];
    let expected = arm_model_efforts_at(QD_DES, QDD_DES);
    let baseline = arm_model_efforts(QD_DES);
    for j in 0..2 {
        assert!((inertial[j] - (expected[j] - baseline[j])).abs() < 1e-12);
        assert!(inertial[j].abs() > 1e-3);
    }
}

#[test]
fn test_effort_non_finite_acceleration_faults_with_and_without_model() {
    let bad = CuTrajectoryFollowOutput {
        accelerations: rad_s2([f64::NAN, 0.0]),
        ..arm_setpoint()
    };
    // With a model it never reaches the dynamics: fault, gravity plus
    // damping brake.
    let mut task = effort_task(true);
    let out = run(&mut task, Some(bad.clone()), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_eq!(out.positions, rad(Q));
    let gravity = arm_model_efforts([0.0; 2]);
    assert_efforts(&out, [gravity[0] - 2.0 * QD[0], gravity[1] - 0.5 * QD[1]]);
    // Infinity is rejected the same way.
    let inf = CuTrajectoryFollowOutput {
        accelerations: rad_s2([0.0, f64::INFINITY]),
        ..arm_setpoint()
    };
    let out = run(&mut task, Some(inf), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    // A wrongly typed acceleration is rejected too.
    let mut wrong = arm_setpoint();
    wrong.accelerations[1] =
        CuJointAcceleration::Prismatic(Acceleration::new::<meter_per_second_squared>(1.0));
    let out = run(&mut task, Some(wrong), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    // Without a model a non-finite acceleration still faults with the
    // damping brake.
    let mut task = effort_task(false);
    let out = run(&mut task, Some(bad), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_eq!(out.positions, rad(Q));
    assert_efforts(&out, [-2.0 * QD[0], -0.5 * QD[1]]);
}

#[test]
fn test_effort_pure_pd_is_independent_of_setpoint_acceleration() {
    let mut task = effort_task(false);
    let with = run(&mut task, Some(arm_setpoint()), Some(arm_state()));
    let without = run(
        &mut task,
        Some(CuTrajectoryFollowOutput {
            accelerations: rad_s2([0.0; 2]),
            ..arm_setpoint()
        }),
        Some(arm_state()),
    );
    assert_eq!(with.efforts, without.efforts);
    assert_efforts(&with, arm_pd());
}

#[test]
fn test_effort_model_failure_faults_and_brakes() {
    // A non-finite desired velocity breaks the feedforward but not the
    // gravity load at the measured positions: fault, hold against gravity.
    let mut task = effort_task(true);
    let bad_setpoint = CuTrajectoryFollowOutput {
        velocities: rad_s([f64::NAN, 0.0]),
        ..arm_setpoint()
    };
    let out = run(&mut task, Some(bad_setpoint), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_eq!(out.positions, rad(Q));
    let gravity = arm_model_efforts([0.0; 2]);
    assert_efforts(&out, [gravity[0] - 2.0 * QD[0], gravity[1] - 0.5 * QD[1]]);

    // A measured position of the wrong joint kind breaks the model
    // altogether: fault, damping brake alone, on every path.
    let mut bad_state = arm_state();
    bad_state.positions[1] = CuJointPosition::Prismatic(Length::new::<meter>(Q[1]));
    let damping = [-2.0 * QD[0], -0.5 * QD[1]];
    let out = run(&mut task, Some(arm_setpoint()), Some(bad_state.clone()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_efforts(&out, damping);
    let out = run(&mut task, None, Some(bad_state.clone()));
    assert_eq!(out.status, CuControllerStatus::Fault);
    assert_efforts(&out, damping);

    // The same state without a model is not a fault.
    let mut task = effort_task(false);
    let out = run(&mut task, None, Some(bad_state));
    assert_eq!(out.status, CuControllerStatus::Idle);
    assert_efforts(&out, damping);
}

#[test]
fn test_effort_model_is_ignored_outside_effort_mode() {
    let mut task = effort_task(true);
    task.set_mode(CuControllerMode::Position);
    let out = run(&mut task, Some(arm_setpoint()), Some(arm_state()));
    assert_eq!(out.status, CuControllerStatus::Running);
    assert_efforts(&out, [0.0; 2]);
}

#[test]
fn test_invalid_effort_model_rejected() {
    let model = CuEffortModel::new(arm_chain(), arm_inertia());
    let bad = |effort_model| {
        CuControllerTask::<2>::from_params(CuControllerParams {
            effort_model: Some(effort_model),
            ..CuControllerParams::default()
        })
        .is_err()
    };
    assert!(!bad(model));
    let mut gravity = standard_gravity();
    gravity[2] = Acceleration::new::<meter_per_second_squared>(f64::NAN);
    assert!(bad(model.with_gravity(gravity)));
    // A preset whose joint count differs from N.
    assert!(bad(CuEffortModel::new(
        repose_kinematics::CuRobotPreset::IgusRebel,
        arm_inertia()
    )));
}

#[test]
fn test_freeze_thaw_keeps_per_joint_gains() {
    let mut task = effort_task(false);
    let _ = run(&mut task, Some(arm_setpoint()), Some(arm_state()));
    let mut bytes = [0u8; 256];
    let mut encoder = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut bytes),
        bincode::config::standard(),
    );
    task.freeze(&mut encoder).unwrap();
    let len = encoder.into_writer().bytes_written();
    let mut restored = CuControllerTask::<2>::default();
    restored
        .thaw(&mut bincode::de::DecoderImpl::new(
            bincode::de::read::SliceReader::new(&bytes[..len]),
            bincode::config::standard(),
            (),
        ))
        .unwrap();
    assert_eq!(restored.params().effort_gains, task.params().effort_gains);
    assert_eq!(restored.params().effort_gains.kp, [10.0, 4.0]);
    assert_eq!(restored.params().effort_gains.kv, [2.0, 0.5]);
    assert_eq!(restored.mode(), CuControllerMode::Effort);
    assert_eq!(restored.last_command, rad(Q_DES));
    assert_eq!(restored.last_status, CuControllerStatus::Running);
}

#[cfg(feature = "std")]
#[test]
fn test_reads_effort_gains_config() {
    let gains = |ron: &str| {
        let cfg: ComponentConfig = ron::from_str(&format!(
            "#![enable(unwrap_newtypes)] {{\"effort_gains\": {ron}}}"
        ))
        .unwrap();
        CuControllerTask::<3>::new(Some(&cfg), ()).map(|task| task.params().effort_gains)
    };
    // Per-joint arrays.
    assert_eq!(
        gains(r#"{"kp": [60.0, 40.0, 4.0], "kv": [3.0, 2.0, 0.1]}"#).unwrap(),
        CuEffortGains {
            kp: [60.0, 40.0, 4.0],
            kv: [3.0, 2.0, 0.1],
        }
    );
    // One number per gain is that gain on every joint (the pre-0.9 form).
    assert_eq!(
        gains(r#"{"kp": 10.0, "kv": 2.0}"#).unwrap(),
        CuEffortGains::uniform(10.0, 2.0)
    );
    assert_eq!(
        gains(r#"{"kp": 10, "kv": 2}"#).unwrap(),
        CuEffortGains::uniform(10.0, 2.0)
    );
    // Mixed forms, and a missing gain falls back to its default.
    assert_eq!(
        gains(r#"{"kp": [60.0, 40.0, 4.0], "kv": 0.5}"#).unwrap(),
        CuEffortGains {
            kp: [60.0, 40.0, 4.0],
            kv: [0.5; 3],
        }
    );
    assert_eq!(
        gains(r#"{"kv": [3.0, 2.0, 0.1]}"#).unwrap(),
        CuEffortGains {
            kp: [20.0; 3],
            kv: [3.0, 2.0, 0.1],
        }
    );
    for bad in [
        r#"{"kp": [60.0, 40.0], "kv": 0.5}"#,
        r#"{"kp": [60.0, 40.0, 4.0, 1.0], "kv": 0.5}"#,
        r#"{"kp": [60.0, -40.0, 4.0], "kv": 0.5}"#,
        r#"{"kp": "stiff", "kv": 0.5}"#,
        r#"{"kp": 10.0, "kd": 0.5}"#,
    ] {
        assert!(gains(bad).is_err(), "{bad}");
    }
}

#[cfg(feature = "std")]
#[test]
fn test_reads_effort_model_config() {
    let link = r#"{"mass": 1.5, "center_of_mass": [0.0, 0.0, 0.05],
        "inertia": [0.002, 0.002, 0.001, 0.0, 0.0, 0.0]}"#;
    let links = [link; 6].join(", ");
    let cfg = |extra: &str| -> ComponentConfig {
        ron::from_str(&format!(
            r#"#![enable(unwrap_newtypes)] {{"mode": "effort", "effort_model": {{
            "chain": "igus_rebel", "inertia": {{"links": [{links}]}}{extra}}}}}"#
        ))
        .unwrap()
    };
    let task = CuControllerTask::<6>::new(Some(&cfg("")), ()).unwrap();
    let model = task.params().effort_model.unwrap();
    assert_eq!(model.gravity, standard_gravity());
    assert_eq!(model.inertia.links()[0].mass, Mass::new::<kilogram>(1.5));
    assert_eq!(
        task.model_chain,
        Some(repose_kinematics::igus_rebel_chain())
    );

    let task =
        CuControllerTask::<6>::new(Some(&cfg(r#", "gravity": [0.0, 0.0, 0.0]"#)), ()).unwrap();
    assert_eq!(
        task.params().effort_model.unwrap().gravity,
        [Acceleration::new::<meter_per_second_squared>(0.0); 3]
    );

    // Unknown key, and a model that is missing its inertia.
    assert!(CuControllerTask::<6>::new(Some(&cfg(r#", "payload": 1.0"#)), ()).is_err());
    let cfg: ComponentConfig =
        ron::from_str(r#"#![enable(unwrap_newtypes)] {"effort_model": {"chain": "igus_rebel"}}"#)
            .unwrap();
    assert!(CuControllerTask::<6>::new(Some(&cfg), ()).is_err());
}

#[cfg(feature = "std")]
#[test]
fn test_reads_config() {
    let cfg: ComponentConfig = ron::from_str(
        r#"#![enable(unwrap_newtypes)] {"mode": "position", "tracking_error_limit": 0.25,
        "max_effort": 3.5, "state_timeout": 0.2, "rate_limit": {"max_speed": 1.5, "max_acceleration": 6.0},
        "effort_gains": {"kp": 10.0, "kv": 2.0}}"#,
    )
    .unwrap();
    let task = CuControllerTask::<2>::new(Some(&cfg), ()).unwrap();
    let p = task.params();
    assert_eq!(p.tracking_error_limit, 0.25);
    assert_eq!(p.max_effort, Some(3.5));
    assert_eq!(p.state_timeout, Some(Time::new::<second>(0.2)));
    assert_eq!(task.state_timeout_ns, Some(200_000_000));
    assert_eq!(
        p.rate_limit,
        Some(CuRateLimit {
            max_speed: 1.5,
            max_acceleration: 6.0
        })
    );
    assert_eq!(p.effort_gains, CuEffortGains::uniform(10.0, 2.0));
    let task = CuControllerTask::<2>::new(None, ()).unwrap();
    assert_eq!(task.params(), &CuControllerParams::default());
    for bad in [
        r#"{"tracking_error_limit_rad": 0.5}"#,
        r#"{"rate_limit": {"max_speed": 1.5}}"#,
        r#"{"mode": "effort", "rate_limit": {"max_speed": 1.5, "max_acceleration": 6.0}}"#,
    ] {
        let cfg: ComponentConfig =
            ron::from_str(&format!("#![enable(unwrap_newtypes)] {bad}")).unwrap();
        assert!(CuControllerTask::<2>::new(Some(&cfg), ()).is_err(), "{bad}");
    }
}

#[derive(Clone, Copy)]
enum ModeCase {
    Position,
    Velocity,
    EffortNoModel,
    EffortWithModel,
}

#[derive(Clone, Copy)]
enum BadSlot {
    MeasuredPos,
    MeasuredVel,
    SetpointPos,
    SetpointVel,
    SetpointAcc,
}

fn build_mode_task(case: ModeCase, rate_limit: Option<CuRateLimit>) -> CuControllerTask<2> {
    let (mode, effort_model) = match case {
        ModeCase::Position => (CuControllerMode::Position, None),
        ModeCase::Velocity => (CuControllerMode::Velocity, None),
        ModeCase::EffortNoModel => (CuControllerMode::Effort, None),
        ModeCase::EffortWithModel => (
            CuControllerMode::Effort,
            Some(CuEffortModel::new(arm_chain(), arm_inertia())),
        ),
    };
    CuControllerTask::from_params(CuControllerParams {
        mode,
        rate_limit,
        effort_gains: CuEffortGains {
            kp: [10.0, 4.0],
            kv: [2.0, 0.5],
        },
        effort_model,
        ..CuControllerParams::default()
    })
    .unwrap()
}

fn assert_command_finite(out: &CuJointCommandPayload<2>) {
    assert!(out.positions.iter().all(|p| p.si_value().is_finite()));
    assert!(out.velocities.iter().all(|v| v.si_value().is_finite()));
    assert!(out.efforts.iter().all(|e| e.si_value().is_finite()));
    assert!(out.max_tracking_error.si_value().is_finite());
}

fn run_at(
    task: &mut CuControllerTask<2>,
    ctx: &CuContext,
    setpoint: Option<CuTrajectoryFollowOutput<2>>,
    state: Option<CuJointStatePayload<2>>,
) -> CuJointCommandPayload<2> {
    let setpoint_msg = CuMsg::new(setpoint);
    let state_msg = CuMsg::new(state);
    let input = (&setpoint_msg, &state_msg);
    let mut output = CuMsg::<CuJointCommandPayload<2>>::default();
    task.process(ctx, &input, &mut output).unwrap();
    output.payload().unwrap().clone()
}

fn freeze_and_thaw(
    task: &CuControllerTask<2>,
    mut restored: CuControllerTask<2>,
) -> CuControllerTask<2> {
    let mut bytes = [0u8; 512];
    let mut encoder = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut bytes),
        bincode::config::standard(),
    );
    task.freeze(&mut encoder).unwrap();
    let len = encoder.into_writer().bytes_written();
    restored
        .thaw(&mut bincode::de::DecoderImpl::new(
            bincode::de::read::SliceReader::new(&bytes[..len]),
            bincode::config::standard(),
            (),
        ))
        .unwrap();
    restored
}

fn inject_non_finite(
    slot: BadSlot,
    bad: f64,
) -> (CuTrajectoryFollowOutput<2>, CuJointStatePayload<2>) {
    let mut sp = arm_setpoint();
    let mut st = arm_state();
    match slot {
        BadSlot::MeasuredPos => {
            st.positions[0] = CuJointPosition::Revolute(Angle::new::<radian>(bad));
        }
        BadSlot::MeasuredVel => {
            st.velocities[1] =
                CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(bad));
        }
        BadSlot::SetpointPos => {
            sp.positions[0] = CuJointPosition::Revolute(Angle::new::<radian>(bad));
        }
        BadSlot::SetpointVel => {
            sp.velocities[1] =
                CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(bad));
        }
        BadSlot::SetpointAcc => {
            sp.accelerations[0] = CuJointAcceleration::Revolute(AngularAcceleration::new::<
                radian_per_second_squared,
            >(bad));
        }
    }
    (sp, st)
}

#[test]
fn test_non_finite_inputs_fault_recover_and_freeze_thaw() {
    let modes = [
        ModeCase::Position,
        ModeCase::Velocity,
        ModeCase::EffortNoModel,
        ModeCase::EffortWithModel,
    ];
    let slots = [
        BadSlot::MeasuredPos,
        BadSlot::MeasuredVel,
        BadSlot::SetpointPos,
        BadSlot::SetpointVel,
        BadSlot::SetpointAcc,
    ];
    let bad_values = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];

    for mode in modes {
        for slot in slots {
            for bad in bad_values {
                let (bad_sp, bad_st) = inject_non_finite(slot, bad);
                let (ctx, clock) = CuContext::new_mock_clock();
                let mut task = build_mode_task(mode, None);

                let out = run_at(&mut task, &ctx, Some(bad_sp), Some(bad_st));
                assert_eq!(out.status, CuControllerStatus::Fault);
                assert_command_finite(&out);
                match slot {
                    BadSlot::MeasuredPos | BadSlot::MeasuredVel => {
                        assert_eq!(out.positions, [CuJointPosition::default(); 2]);
                        assert_efforts(&out, [0.0; 2]);
                    }
                    BadSlot::SetpointPos | BadSlot::SetpointVel | BadSlot::SetpointAcc => {
                        assert_eq!(out.positions, arm_state().positions);
                    }
                }

                let mut restored = freeze_and_thaw(&task, build_mode_task(mode, None));
                assert_eq!(
                    run(&mut restored, Some(arm_setpoint()), Some(arm_state())).status,
                    CuControllerStatus::Fault
                );
                task.reset_fault();
                restored.reset_fault();
                let mut reference = build_mode_task(mode, None);

                clock.increment(CuDuration::from_nanos(10_000_000));
                let rec_task = run_at(&mut task, &ctx, Some(arm_setpoint()), Some(arm_state()));
                let rec_restored =
                    run_at(&mut restored, &ctx, Some(arm_setpoint()), Some(arm_state()));
                let rec_ref = run_at(
                    &mut reference,
                    &ctx,
                    Some(arm_setpoint()),
                    Some(arm_state()),
                );

                assert_eq!(rec_task.status, CuControllerStatus::Running);
                assert_command_finite(&rec_task);
                assert_eq!(rec_task, rec_restored);
                assert_eq!(rec_task, rec_ref);
            }
        }
    }
}

#[test]
fn test_non_finite_inputs_with_rate_limiter_fault_recover_and_freeze_thaw() {
    let rate = Some(CuRateLimit {
        max_speed: 1.5,
        max_acceleration: 6.0,
    });
    let slots = [
        BadSlot::MeasuredPos,
        BadSlot::MeasuredVel,
        BadSlot::SetpointPos,
        BadSlot::SetpointVel,
        BadSlot::SetpointAcc,
    ];
    let bad_values = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];

    for slot in slots {
        for bad in bad_values {
            for preseed in [false, true] {
                let (ctx, clock) = CuContext::new_mock_clock();
                let mut task = build_mode_task(ModeCase::Position, rate);
                let mut prior_positions = [CuJointPosition::default(); 2];
                if preseed {
                    let first = run_at(&mut task, &ctx, Some(arm_setpoint()), Some(arm_state()));
                    prior_positions = first.positions;
                    clock.increment(CuDuration::from_nanos(10_000_000));
                }

                let (bad_sp, bad_st) = inject_non_finite(slot, bad);
                let out = run_at(&mut task, &ctx, Some(bad_sp), Some(bad_st));
                assert_eq!(out.status, CuControllerStatus::Fault);
                assert_command_finite(&out);
                match slot {
                    BadSlot::MeasuredPos | BadSlot::MeasuredVel => {
                        assert_eq!(out.positions, prior_positions);
                    }
                    BadSlot::SetpointPos | BadSlot::SetpointVel | BadSlot::SetpointAcc => {
                        assert_eq!(out.positions, arm_state().positions);
                    }
                }

                let mut restored =
                    freeze_and_thaw(&task, build_mode_task(ModeCase::Position, rate));
                assert_eq!(
                    run(&mut restored, Some(arm_setpoint()), Some(arm_state())).status,
                    CuControllerStatus::Fault
                );
                task.reset_fault();
                restored.reset_fault();
                let mut reference = build_mode_task(ModeCase::Position, rate);

                // Recovery cycle 1 (re-seeds rate limiter) and cycle 2 (dt > 0).
                for _ in 0..2 {
                    clock.increment(CuDuration::from_nanos(10_000_000));
                    let rec_task = run_at(&mut task, &ctx, Some(arm_setpoint()), Some(arm_state()));
                    let rec_restored =
                        run_at(&mut restored, &ctx, Some(arm_setpoint()), Some(arm_state()));
                    let rec_ref = run_at(
                        &mut reference,
                        &ctx,
                        Some(arm_setpoint()),
                        Some(arm_state()),
                    );
                    assert_eq!(rec_task.status, CuControllerStatus::Running);
                    assert_command_finite(&rec_task);
                    assert_eq!(rec_task, rec_restored);
                    assert_eq!(rec_task, rec_ref);
                }
            }
        }
    }
}

#[test]
fn test_rate_limiter_does_not_latch_non_finite_on_running_transition() {
    let rate = Some(CuRateLimit {
        max_speed: 1.5,
        max_acceleration: 6.0,
    });
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for after_idle in [false, true] {
            let (ctx, clock) = CuContext::new_mock_clock();
            let mut task = build_mode_task(ModeCase::Position, rate);
            let mut expected_held = [CuJointPosition::default(); 2];
            if after_idle {
                let idle_out = run_at(&mut task, &ctx, None, Some(state(0.2)));
                assert_eq!(idle_out.status, CuControllerStatus::Idle);
                expected_held = state(0.2).positions;
                clock.increment(CuDuration::from_nanos(10_000_000));
            }

            // Mechanism 3: transition toward Running with a non-finite
            // measured position while the rate limiter is enabled.
            let mut bad_state = state(0.2);
            bad_state.positions[0] = CuJointPosition::Revolute(Angle::new::<radian>(bad));
            let fault_out = run_at(
                &mut task,
                &ctx,
                Some(follow(0.4, CuFollowStatus::Running)),
                Some(bad_state),
            );
            assert_eq!(fault_out.status, CuControllerStatus::Fault);
            assert_command_finite(&fault_out);
            assert_eq!(fault_out.positions, expected_held);

            task.reset_fault();
            // Subsequent good cycles must transition into Running cleanly
            // and step toward 0.4 without latching NaN/Inf.
            clock.increment(CuDuration::from_nanos(10_000_000));
            let seed_out = run_at(
                &mut task,
                &ctx,
                Some(follow(0.4, CuFollowStatus::Running)),
                Some(state(0.2)),
            );
            assert_eq!(seed_out.status, CuControllerStatus::Running);
            assert_command_finite(&seed_out);
            assert_eq!(seed_out.positions, state(0.2).positions);

            clock.increment(CuDuration::from_nanos(10_000_000));
            let step_out = run_at(
                &mut task,
                &ctx,
                Some(follow(0.4, CuFollowStatus::Running)),
                Some(state(0.2)),
            );
            assert_eq!(step_out.status, CuControllerStatus::Running);
            assert_command_finite(&step_out);
            assert!(step_out.positions[0].si_value() > 0.2);
            assert!(step_out.velocities[0].si_value() > 0.0);
        }
    }
}

#[test]
fn test_non_finite_state_with_idle_or_not_ready_faults_without_echo() {
    for mode in [
        ModeCase::Position,
        ModeCase::Velocity,
        ModeCase::EffortNoModel,
        ModeCase::EffortWithModel,
    ] {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            for in_vel in [false, true] {
                let mut task = build_mode_task(mode, None);
                // Establish a prior finite command first.
                let good = run(&mut task, Some(arm_setpoint()), Some(arm_state()));
                assert_eq!(good.status, CuControllerStatus::Running);

                let mut bad_state = arm_state();
                if in_vel {
                    bad_state.velocities[0] =
                        CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(bad));
                } else {
                    bad_state.positions[1] = CuJointPosition::Revolute(Angle::new::<radian>(bad));
                }

                // No setpoint, Idle setpoint, and NotReady state must all
                // fault, hold the last finite command, and emit zero effort.
                for (sp, status) in [
                    (None, CuRobotStatus::Ready),
                    (
                        Some(follow(0.0, CuFollowStatus::Idle)),
                        CuRobotStatus::Ready,
                    ),
                    (Some(arm_setpoint()), CuRobotStatus::NotReady),
                ] {
                    let st = CuJointStatePayload {
                        status,
                        ..bad_state.clone()
                    };
                    let out = run(&mut task, sp, Some(st));
                    assert_eq!(out.status, CuControllerStatus::Fault);
                    assert_command_finite(&out);
                    assert_eq!(out.positions, good.positions);
                    assert_efforts(&out, [0.0; 2]);
                }
            }
        }
    }
}

#[test]
fn test_finite_overflow_keeps_command_finite() {
    for mode in [
        ModeCase::Position,
        ModeCase::Velocity,
        ModeCase::EffortNoModel,
        ModeCase::EffortWithModel,
    ] {
        let mut task = build_mode_task(mode, None);
        let huge_sp = CuTrajectoryFollowOutput {
            positions: rad([1e308, 0.0]),
            velocities: rad_s([1e308, 0.0]),
            accelerations: rad_s2([0.0; 2]),
            status: CuFollowStatus::Running,
        };
        let huge_st = CuJointStatePayload {
            status: CuRobotStatus::Ready,
            positions: rad([-1e308, 0.0]),
            velocities: rad_s([-1e308, 0.0]),
        };
        let out = run(&mut task, Some(huge_sp), Some(huge_st));
        assert_eq!(out.status, CuControllerStatus::Fault);
        assert_command_finite(&out);
    }
}

#[test]
fn effort_limit_covers_tracking_and_latched_braking() {
    for limit in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(
            CuControllerParams::<2> {
                max_effort: Some(limit),
                ..Default::default()
            }
            .validate()
            .is_err()
        );
    }
    let task = CuControllerTask::from_params(CuControllerParams {
        mode: CuControllerMode::Effort,
        max_effort: Some(0.1),
        ..Default::default()
    })
    .unwrap();
    let mut task = freeze_and_thaw(&task, CuControllerTask::default());
    let tracking = run(&mut task, Some(arm_setpoint()), Some(arm_state()));
    assert_efforts(&tracking, [0.1, 0.1]);
    let mut bad = arm_setpoint();
    bad.status = CuFollowStatus::ErrorEmptyTrajectory;
    for sp in [Some(bad), None, Some(arm_setpoint())] {
        let out = run(&mut task, sp, Some(arm_state()));
        assert_eq!(out.status, CuControllerStatus::Fault);
        assert_eq!(out.positions, arm_state().positions);
        assert_efforts(&out, [-0.1, 0.1]);
    }
}
