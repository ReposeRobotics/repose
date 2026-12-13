//! Unit tests for [`CuJointActionTask`] and [`CuJointActionParams`].

use super::CuJointActionKind;
use super::CuJointActionParams;
use super::CuJointActionReport;
use super::CuJointActionTask;
use crate::payload::CuPolicyAction;
use crate::payload::CuPolicyStatus;
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Time;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use repose_controller::CuControllerStatus;
use repose_controller::CuControllerTask;
use repose_controller::CuJointCommandPayload;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointAxis;
use repose_kinematics::CuJointLimits;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointSpec;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuJointVelocity as KinVelocity;
use repose_kinematics::CuKinematicChain;
use repose_kinematics::CuRobotStatus;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;

fn rev(value: f64) -> CuJointPosition {
    CuJointPosition::Revolute(Angle::new::<radian>(value))
}

fn rev_spec(lo: f64, hi: f64) -> CuJointSpec {
    CuJointSpec::revolute(
        [Length::new::<meter>(0.0); 3],
        [Angle::new::<radian>(0.0); 3],
        CuJointAxis::PosZ,
        CuJointLimits::revolute(
            Angle::new::<radian>(lo),
            Angle::new::<radian>(hi),
            cu29::units::si::f64::AngularVelocity::new::<
                cu29::units::si::angular_velocity::radian_per_second,
            >(2.0),
        ),
    )
}

fn chain2(lo: f64, hi: f64) -> CuKinematicChain<2> {
    CuKinematicChain::new([rev_spec(lo, hi), rev_spec(lo, hi)])
}

fn params<const N: usize>(
    chain: CuKinematicChain<N>,
    kind: CuJointActionKind,
) -> CuJointActionParams<N> {
    CuJointActionParams {
        chain: Some(chain.into()),
        offset: 0,
        kind,
        scale: [1.0; N],
        default_positions: [CuJointPosition::default(); N],
        max_step: None,
        period: None,
    }
}

fn state<const N: usize>(pos: f64) -> CuJointStatePayload<N> {
    CuJointStatePayload {
        status: CuRobotStatus::Ready,
        positions: [rev(pos); N],
        velocities: [KinVelocity::default(); N],
    }
}

fn action<const N: usize>(value: f32, status: CuPolicyStatus) -> CuPolicyAction<N> {
    CuPolicyAction {
        model_identity: None,
        values: [value; N],
        status,
    }
}

fn run<const N: usize, const ACT: usize>(
    task: &mut CuJointActionTask<N, ACT>,
    act: Option<CuPolicyAction<ACT>>,
    st: Option<CuJointStatePayload<N>>,
) -> CuTrajectoryFollowOutput<N> {
    let (ctx, _clock) = CuContext::new_mock_clock();
    let action_msg = CuMsg::new(act);
    let state_msg = CuMsg::new(st);
    let mut output = (CuMsg::default(), CuMsg::default());
    task.process(&ctx, &(&action_msg, &state_msg), &mut output)
        .unwrap();
    assert_eq!(output.1.payload(), Some(task.last_report()));
    assert_eq!(output.1.tov, output.0.tov);
    output.0.payload().unwrap().clone()
}

fn si<const N: usize>(out: &CuTrajectoryFollowOutput<N>) -> [f64; N] {
    out.positions.map(|p| p.si_value())
}

fn assert_si<const N: usize>(out: &CuTrajectoryFollowOutput<N>, expected: f64) {
    assert!(
        si(out).iter().all(|v| (*v - expected).abs() < 1e-9),
        "{:?} != {expected}",
        si(out)
    );
}

#[test]
fn delta_is_an_offset_from_the_measured_position() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.scale = [0.05; 2];
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    // Measured start is 0.10 even though no target exists yet.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert!(
        si(&out).iter().all(|v| (*v - 0.15).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
    // The measured position has not moved: the next delta is taken from
    // the measurement again and does not accumulate.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    assert!(
        si(&out).iter().all(|v| (*v - 0.15).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
    // The arm moved: the same delta now lands further along.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.15)),
    );
    assert!(
        si(&out).iter().all(|v| (*v - 0.20).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
    // A held delta was already applied: the target stays where it is.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Held)),
        Some(state(0.10)),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert!(
        si(&out).iter().all(|v| (*v - 0.20).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
}

#[test]
fn position_absolute_uses_default_positions() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionAbsolute);
    p.scale = [0.05; 2];
    p.default_positions = [rev(0.30); 2];
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let out = run(
        &mut task,
        Some(action(2.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert!(
        si(&out).iter().all(|v| (*v - 0.40).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
    // Repeating the same absolute action does not accumulate.
    let out = run(
        &mut task,
        Some(action(2.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    assert!(
        si(&out).iter().all(|v| (*v - 0.40).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
}

#[test]
fn max_step_limits_a_large_action() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.max_step = Some(0.03);
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let out = run(
        &mut task,
        Some(action(10.0, CuPolicyStatus::Fresh)),
        Some(state(0.0)),
    );
    assert!(
        si(&out).iter().all(|v| (*v - 0.03).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
    let out = run(
        &mut task,
        Some(action(-10.0, CuPolicyStatus::Fresh)),
        Some(state(0.0)),
    );
    assert!(si(&out).iter().all(|v| v.abs() < 1e-12), "{:?}", si(&out));
}

#[test]
fn joint_limits_clamp_the_target() {
    let p = params(chain2(-0.5, 0.5), CuJointActionKind::PositionDelta);
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let out = run(
        &mut task,
        Some(action(10.0, CuPolicyStatus::Fresh)),
        Some(state(0.0)),
    );
    assert!(
        si(&out).iter().all(|v| (*v - 0.5).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
    let out = run(
        &mut task,
        Some(action(-10.0, CuPolicyStatus::Fresh)),
        Some(state(0.0)),
    );
    assert!(
        si(&out).iter().all(|v| (*v + 0.5).abs() < 1e-12),
        "{:?}",
        si(&out)
    );
}

#[test]
fn hold_cases_emit_the_previous_target_with_documented_status() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.scale = [0.05; 2];
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    assert_si(&out, 0.15);

    // No joint state at all: the previous target is kept and emitted.
    let out = run(&mut task, Some(action(1.0, CuPolicyStatus::Fresh)), None);
    assert_eq!(out.status, CuFollowStatus::Idle);
    assert_si(&out, 0.15);

    // No action yet: the target is dropped, the measured position held.
    let out = run(&mut task, None, Some(state(0.10)));
    assert_eq!(out.status, CuFollowStatus::Idle);
    assert_si(&out, 0.10);
    assert!(out.velocities.iter().all(|v| v.si_value() == 0.0));
    assert!(out.accelerations.iter().all(|v| v.si_value() == 0.0));

    // Action status Idle.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Idle)),
        Some(state(0.10)),
    );
    assert_eq!(out.status, CuFollowStatus::Idle);
    assert_si(&out, 0.10);

    // Action status Fault.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fault)),
        Some(state(0.10)),
    );
    assert_eq!(out.status, CuFollowStatus::ErrorEmptyTrajectory);
    assert_si(&out, 0.10);
    assert!(out.velocities.iter().all(|v| v.si_value() == 0.0));

    // Robot not Ready (every non-Ready status): the target is dropped
    // and the measured position is held.
    for status in [
        CuRobotStatus::NotReady,
        CuRobotStatus::Fault(7),
        CuRobotStatus::EmergencyStop,
    ] {
        let mut st = state::<2>(0.10);
        st.status = status;
        let out = run(
            &mut task,
            Some(action(1.0, CuPolicyStatus::Fresh)),
            Some(st),
        );
        assert_eq!(out.status, CuFollowStatus::Idle, "{status:?}");
        assert_si(&out, 0.10);
    }
}

#[test]
fn recovery_after_not_ready_starts_from_the_measured_position() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.scale = [0.05; 2];
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    assert_si(&out, 0.15);

    // Emergency stop; the arm is moved by hand to 0.60 while it is down.
    let mut down = state::<2>(0.60);
    down.status = CuRobotStatus::EmergencyStop;
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(down),
    );
    assert_eq!(out.status, CuFollowStatus::Idle);
    assert_si(&out, 0.60);

    // Ready again: the delta starts from 0.60, not from the stale 0.15.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.60)),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert_si(&out, 0.65);
}

#[test]
fn hold_before_any_target_uses_the_measured_position() {
    let p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let out = run(&mut task, None, Some(state(0.30)));
    assert_eq!(out.status, CuFollowStatus::Idle);
    assert_si(&out, 0.30);
    let out = run(&mut task, None, None);
    assert_eq!(out.status, CuFollowStatus::Idle);
    assert_si(&out, 0.0);
}

#[test]
fn non_finite_action_value_holds_and_faults() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.scale = [0.05; 2];
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut act = action::<2>(1.0, CuPolicyStatus::Fresh);
        act.values[1] = bad;
        let out = run(&mut task, Some(act), Some(state(0.10)));
        assert_eq!(out.status, CuFollowStatus::ErrorEmptyTrajectory, "{bad}");
        assert_si(&out, 0.10);
    }
    // A valid action resumes from the measured position.
    let out = run(
        &mut task,
        Some(action(2.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert_si(&out, 0.20);
}

#[test]
fn tov_is_propagated_from_the_joint_state() {
    let p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let (ctx, _clock) = CuContext::new_mock_clock();
    let mut action_msg = CuMsg::new(Some(action::<2>(0.0, CuPolicyStatus::Fresh)));
    action_msg.tov = Tov::Time(CuTime::from_secs(10));
    let mut state_msg = CuMsg::new(Some(state::<2>(0.0)));
    state_msg.tov = Tov::Time(CuTime::from_secs(42));
    let mut output = (CuMsg::default(), CuMsg::default());
    task.process(&ctx, &(&action_msg, &state_msg), &mut output)
        .unwrap();
    assert_eq!(output.1.tov, output.0.tov);
    assert_eq!(output.0.tov, Tov::Time(CuTime::from_secs(42)));
}

#[test]
fn freeze_thaw_resumes_identically() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.scale = [0.05; 2];
    p.max_step = Some(0.04);
    let mut original = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    run(
        &mut original,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    run(
        &mut original,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );

    let mut bytes = [0u8; 8192];
    let mut encoder = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut bytes),
        bincode::config::standard(),
    );
    original.freeze(&mut encoder).unwrap();
    let len = encoder.into_writer().bytes_written();
    let mut decoder = bincode::de::DecoderImpl::new(
        bincode::de::read::SliceReader::new(&bytes[..len]),
        bincode::config::standard(),
        (),
    );
    let mut restored = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    restored.thaw(&mut decoder).unwrap();

    for value in [1.0f32, -0.5, 0.25] {
        let a = run(
            &mut original,
            Some(action(value, CuPolicyStatus::Fresh)),
            Some(state(0.10)),
        );
        let b = run(
            &mut restored,
            Some(action(value, CuPolicyStatus::Fresh)),
            Some(state(0.10)),
        );
        assert_eq!(a, b, "value {value}");
    }
}

#[test]
fn prismatic_joint_keeps_its_unit() {
    use cu29::units::si::f64::Velocity;
    use cu29::units::si::velocity::meter_per_second;
    let chain = CuKinematicChain::new([
        rev_spec(-2.0, 2.0),
        CuJointSpec::prismatic(
            [Length::new::<meter>(0.0); 3],
            [Angle::new::<radian>(0.0); 3],
            CuJointAxis::PosZ,
            CuJointLimits::prismatic(
                Length::new::<meter>(0.0),
                Length::new::<meter>(1.0),
                Velocity::new::<meter_per_second>(0.2),
            ),
        ),
    ]);
    let mut p = params(chain, CuJointActionKind::PositionAbsolute);
    p.default_positions = [
        rev(0.10),
        CuJointPosition::Prismatic(Length::new::<meter>(0.20)),
    ];
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let mut st = state::<2>(0.0);
    st.positions[1] = CuJointPosition::Prismatic(Length::new::<meter>(0.20));
    let mut act = action::<2>(0.05, CuPolicyStatus::Fresh);
    act.values = [0.05, -0.05];
    let (ctx, _clock) = CuContext::new_mock_clock();
    let mut output = (CuMsg::default(), CuMsg::default());
    task.process(
        &ctx,
        &(&CuMsg::new(Some(act)), &CuMsg::new(Some(st))),
        &mut output,
    )
    .unwrap();
    let out = output.0.payload().unwrap();
    assert!(matches!(out.positions[0], CuJointPosition::Revolute(_)));
    assert!(matches!(out.positions[1], CuJointPosition::Prismatic(_)));
    assert!((out.positions[0].si_value() - 0.15).abs() < 1e-6);
    assert!((out.positions[1].si_value() - 0.15).abs() < 1e-6);
    // The zero velocity and acceleration carry each joint's unit kind.
    assert!(matches!(out.velocities[0], CuJointVelocity::Revolute(_)));
    assert!(matches!(out.velocities[1], CuJointVelocity::Prismatic(_)));
    assert!(matches!(
        out.accelerations[1],
        CuJointAcceleration::Prismatic(_)
    ));
}

#[test]
fn position_absolute_ramps_to_a_far_target_with_max_step() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionAbsolute);
    p.default_positions = [rev(1.0); 2];
    p.max_step = Some(0.25);
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    // Target 1.0 from a measured 0.0: one step per cycle, and a held
    // action keeps approaching.
    let out = run(
        &mut task,
        Some(action(0.0, CuPolicyStatus::Fresh)),
        Some(state(0.0)),
    );
    assert_si(&out, 0.25);
    let out = run(
        &mut task,
        Some(action(0.0, CuPolicyStatus::Held)),
        Some(state(0.0)),
    );
    assert_si(&out, 0.50);
    for _ in 0..4 {
        run(
            &mut task,
            Some(action(0.0, CuPolicyStatus::Held)),
            Some(state(0.0)),
        );
    }
    let out = run(
        &mut task,
        Some(action(0.0, CuPolicyStatus::Held)),
        Some(state(0.0)),
    );
    assert_si(&out, 1.0);
}

#[test]
fn period_sets_the_setpoint_velocity_from_the_target_change() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.scale = [0.05; 2];
    p.period = Some(Time::new::<second>(0.02));
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    // 0.05 rad in one 0.02 s cycle is 2.5 rad/s.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.10)),
    );
    assert_si(&out, 0.15);
    assert!(
        out.velocities
            .iter()
            .all(|v| (v.si_value() - 2.5).abs() < 1e-9)
    );
    // A held delta keeps the target: no change, zero velocity.
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Held)),
        Some(state(0.10)),
    );
    assert_si(&out, 0.15);
    assert!(out.velocities.iter().all(|v| v.si_value() == 0.0));
    // A hold case has zero velocity too.
    let out = run(&mut task, None, Some(state(0.10)));
    assert!(out.velocities.iter().all(|v| v.si_value() == 0.0));
    // After the hold the reference is the measured position; integrating
    // the velocity over the cycles then reproduces the target.
    let mut integrated = 0.10;
    for _ in 0..5 {
        let out = run(
            &mut task,
            Some(action(-0.5, CuPolicyStatus::Fresh)),
            Some(state(0.10)),
        );
        integrated += out.velocities[0].si_value() * 0.02;
        assert!((integrated - out.positions[0].si_value()).abs() < 1e-9);
    }
}

#[test]
fn absolute_action_after_a_hold_moves_from_the_measured_position() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionAbsolute);
    p.default_positions = [rev(0.5); 2];
    p.period = Some(Time::new::<second>(0.02));
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let out = run(
        &mut task,
        Some(action(0.0, CuPolicyStatus::Fresh)),
        Some(state(0.0)),
    );
    assert_si(&out, 0.5);
    // A hold: the controller holds the measured position, still 0.0.
    run(&mut task, None, Some(state(0.0)));
    // The same absolute action again must command motion, not zero
    // velocity toward a target the arm never reached.
    let out = run(
        &mut task,
        Some(action(0.0, CuPolicyStatus::Fresh)),
        Some(state(0.0)),
    );
    assert_si(&out, 0.5);
    assert!(
        out.velocities
            .iter()
            .all(|v| (v.si_value() - 25.0).abs() < 1e-9)
    );
}

#[test]
fn overflowing_setpoint_velocity_faults() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    // The smallest positive (subnormal) period: any target change overflows.
    p.period = Some(Time::new::<second>(f64::from_bits(1)));
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    let out = run(
        &mut task,
        Some(action(1.0, CuPolicyStatus::Fresh)),
        Some(state(0.0)),
    );
    assert_eq!(out.status, CuFollowStatus::ErrorEmptyTrajectory);
    assert!(out.velocities.iter().all(|v| v.si_value() == 0.0));
}

#[test]
fn mismatched_measured_units_fault_every_action_kind() {
    for kind in [
        CuJointActionKind::PositionDelta,
        CuJointActionKind::PositionAbsolute,
    ] {
        let mut task =
            CuJointActionTask::<2, 2>::from_params(params(chain2(-2.0, 2.0), kind)).unwrap();
        let mut st = state::<2>(0.0);
        st.positions[1] = CuJointPosition::Prismatic(Length::new::<meter>(0.0));
        let out = run(
            &mut task,
            Some(action(0.1, CuPolicyStatus::Fresh)),
            Some(st),
        );
        assert_eq!(out.status, CuFollowStatus::ErrorEmptyTrajectory, "{kind:?}");
    }
}

#[test]
fn period_must_be_positive_and_finite() {
    for bad in [0.0, -0.02, f64::NAN] {
        let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
        p.period = Some(Time::new::<second>(bad));
        assert!(CuJointActionTask::<2, 2>::from_params(p).is_err(), "{bad}");
    }
}

#[test]
fn default_positions_outside_the_limits_are_rejected() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionAbsolute);
    p.default_positions = [rev(3.0); 2];
    assert!(CuJointActionTask::<2, 2>::from_params(p).is_err());
    // Unused in delta mode, so not checked there.
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.default_positions = [rev(3.0); 2];
    assert!(CuJointActionTask::<2, 2>::from_params(p).is_ok());
}

#[cfg(feature = "std")]
#[test]
fn params_ron_round_trip_and_typo_rejection() {
    let cfg: ComponentConfig = ron::from_str(
        r#"#![enable(unwrap_newtypes)] {"chain": "igus_rebel", "kind": "position_absolute",
            "scale": [0.05, 0.05, 0.05, 0.05, 0.05, 0.05],
            "default_positions": [{"revolute": 0.1}, {"revolute": 0.2}, {"revolute": 0.3},
                {"revolute": 0.4}, {"revolute": 0.5}, {"revolute": 0.6}],
            "max_step": 0.03}"#,
    )
    .unwrap();
    let task = CuJointActionTask::<6, 6>::new(Some(&cfg), ()).unwrap();
    let p = task.params();
    assert_eq!(p.kind, CuJointActionKind::PositionAbsolute);
    assert_eq!(p.scale, [0.05; 6]);
    assert_eq!(p.max_step, Some(0.03));
    assert_eq!(
        p.default_positions.map(|q| q.si_value()),
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    );

    // One scale for every joint, delta kind, no step limit.
    let cfg: ComponentConfig = ron::from_str(
        r#"#![enable(unwrap_newtypes)] {"chain": "igus_rebel", "kind": "position_delta", "scale": 0.05}"#,
    )
    .unwrap();
    let task = CuJointActionTask::<6, 6>::new(Some(&cfg), ()).unwrap();
    assert_eq!(task.params().kind, CuJointActionKind::PositionDelta);
    assert_eq!(task.params().scale, [0.05; 6]);
    assert_eq!(task.params().max_step, None);
    assert_eq!(task.params().offset, 0, "offset defaults to 0");

    // An explicit offset is read, and checked against ACT.
    let cfg: ComponentConfig = ron::from_str(
        r#"#![enable(unwrap_newtypes)] {"chain": "igus_rebel", "offset": 1, "scale": 0.05}"#,
    )
    .unwrap();
    let task = CuJointActionTask::<6, 7>::new(Some(&cfg), ()).unwrap();
    assert_eq!(task.params().offset, 1);
    assert!(CuJointActionTask::<6, 6>::new(Some(&cfg), ()).is_err());

    // Serializing params with an inline chain and reading them back
    // gives the same params (a preset serializes as a bare name, which
    // only the config path above reads).
    let mut inline = params(chain2(-2.0, 2.0), CuJointActionKind::PositionAbsolute);
    inline.scale = [0.05, 0.25];
    inline.default_positions = [rev(0.1), rev(-0.2)];
    inline.max_step = Some(0.03);
    inline.offset = 4;
    let text = ron::to_string(&inline).unwrap();
    let back: CuJointActionParams<2> = ron::from_str(&text).unwrap();
    assert_eq!(back, inline);

    for bad in [
        // Typo: unknown key is a startup error, not a silent default.
        r#"{"chain": "igus_rebel", "scalle": 0.05}"#,
        r#"{"chain": "igus_rebel", "kind": "delta"}"#,
        r#"{"chain": "igus_rebel", "scale": [0.05, 0.05]}"#,
        r#"{"chain": "igus_rebel", "max_step": -0.03}"#,
        r#"{"kind": "position_delta"}"#,
        r#"{"chain": "nope", "kind": "position_delta"}"#,
    ] {
        let cfg: ComponentConfig =
            ron::from_str(&format!("#![enable(unwrap_newtypes)] {bad}")).unwrap();
        assert!(
            CuJointActionTask::<6, 6>::new(Some(&cfg), ()).is_err(),
            "{bad}"
        );
    }
    assert!(CuJointActionTask::<6, 6>::new(None, ()).is_err());
}

fn run_values<const N: usize, const ACT: usize>(
    task: &mut CuJointActionTask<N, ACT>,
    values: [f32; ACT],
    st: CuJointStatePayload<N>,
) -> CuTrajectoryFollowOutput<N> {
    run(
        task,
        Some(CuPolicyAction {
            model_identity: None,
            values,
            status: CuPolicyStatus::Fresh,
        }),
        Some(st),
    )
}

#[test]
fn offset_selects_its_slice_of_a_wider_action() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionAbsolute);
    p.offset = 3;
    let mut task = CuJointActionTask::<2, 6>::from_params(p).unwrap();
    let out = run_values(&mut task, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], state(0.0));
    assert_eq!(out.status, CuFollowStatus::Running);
    let got = si(&out);
    assert!(
        (got[0] - 0.4).abs() < 1e-6 && (got[1] - 0.5).abs() < 1e-6,
        "{got:?}"
    );
}

#[test]
fn two_tasks_share_one_action_through_disjoint_slices() {
    let arm = params(chain2(-2.0, 2.0), CuJointActionKind::PositionAbsolute);
    let mut gripper = params(
        CuKinematicChain::new([rev_spec(-2.0, 2.0)]),
        CuJointActionKind::PositionAbsolute,
    );
    gripper.offset = 2;
    let mut arm_task = CuJointActionTask::<2, 3>::from_params(arm).unwrap();
    let mut gripper_task = CuJointActionTask::<1, 3>::from_params(gripper).unwrap();
    let (ctx, _clock) = CuContext::new_mock_clock();
    let action_msg = CuMsg::new(Some(CuPolicyAction::<3> {
        model_identity: None,
        values: [0.1, -0.2, 0.7],
        status: CuPolicyStatus::Fresh,
    }));
    let arm_state = CuMsg::new(Some(state::<2>(0.0)));
    let gripper_state = CuMsg::new(Some(state::<1>(0.0)));
    let mut arm_out = (CuMsg::default(), CuMsg::default());
    let mut gripper_out = (CuMsg::default(), CuMsg::default());
    arm_task
        .process(&ctx, &(&action_msg, &arm_state), &mut arm_out)
        .unwrap();
    gripper_task
        .process(&ctx, &(&action_msg, &gripper_state), &mut gripper_out)
        .unwrap();
    let arm_si = si(arm_out.0.payload().unwrap());
    let gripper_si = si(gripper_out.0.payload().unwrap());
    assert!((arm_si[0] - 0.1).abs() < 1e-6 && (arm_si[1] + 0.2).abs() < 1e-6);
    assert!((gripper_si[0] - 0.7).abs() < 1e-6);
}

#[test]
fn offset_past_the_action_width_is_rejected() {
    for (offset, ok) in [(0, true), (4, true), (5, false), (usize::MAX, false)] {
        let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
        p.offset = offset;
        assert_eq!(
            CuJointActionTask::<2, 6>::from_params(p).is_ok(),
            ok,
            "offset {offset}"
        );
    }
    // ACT smaller than N cannot fit any slice.
    let p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    assert!(CuJointActionTask::<2, 1>::from_params(p).is_err());
}

#[test]
fn non_finite_value_outside_the_slice_does_not_fault() {
    let mut p = params(chain2(-2.0, 2.0), CuJointActionKind::PositionDelta);
    p.offset = 1;
    let mut task = CuJointActionTask::<2, 4>::from_params(p).unwrap();
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let out = run_values(&mut task, [bad, 0.5, 0.5, bad], state(0.0));
        assert_eq!(out.status, CuFollowStatus::Running, "{bad}");
        assert_si(&out, 0.5);
        // Inside the slice it still faults.
        let out = run_values(&mut task, [0.0, 0.5, bad, 0.0], state(0.0));
        assert_eq!(out.status, CuFollowStatus::ErrorEmptyTrajectory, "{bad}");
        assert_si(&out, 0.0);
    }
}

#[test]
fn action_task_drives_the_controller_to_the_goal() {
    // position_absolute: default 0 + scale 1 * action, so a constant
    // synthetic action of 0.4 commands 0.4 rad every cycle.
    let mut p = params(
        CuKinematicChain::new([rev_spec(-2.0, 2.0)]),
        CuJointActionKind::PositionAbsolute,
    );
    p.default_positions = [rev(0.0)];
    let mut action_task = CuJointActionTask::<1, 1>::from_params(p).unwrap();
    let mut controller =
        CuControllerTask::<1>::from_params(repose_controller::CuControllerParams::default())
            .unwrap();
    let (ctx, _clock) = CuContext::new_mock_clock();

    let mut q = 0.0f64;
    let mut last_status = CuControllerStatus::Idle;
    for _ in 0..200 {
        let st = CuJointStatePayload::<1> {
            status: CuRobotStatus::Ready,
            positions: [rev(q)],
            velocities: [KinVelocity::default(); 1],
        };
        let state_msg = CuMsg::new(Some(st));
        let action_msg = CuMsg::new(Some(action::<1>(0.4, CuPolicyStatus::Fresh)));
        let mut follow_out = (CuMsg::default(), CuMsg::default());
        action_task
            .process(&ctx, &(&action_msg, &state_msg), &mut follow_out)
            .unwrap();
        let mut cmd_out = CuMsg::<CuJointCommandPayload<1>>::default();
        controller
            .process(&ctx, &(&follow_out.0, &state_msg), &mut cmd_out)
            .unwrap();
        let cmd = cmd_out.payload().unwrap();
        last_status = cmd.status;
        assert_ne!(last_status, CuControllerStatus::Fault);
        // Simulated first-order joint chasing the commanded position.
        q += 0.3 * (cmd.positions[0].si_value() - q);
    }
    assert!((q - 0.4).abs() < 1e-6, "q = {q}");
    assert_ne!(last_status, CuControllerStatus::Fault);
}

#[test]
fn last_report_records_step_and_joint_clamping_and_resets_on_holds() {
    let mut p = params(chain2(-0.5, 0.5), CuJointActionKind::PositionDelta);
    p.max_step = Some(0.2);
    let mut task = CuJointActionTask::<2, 2>::from_params(p).unwrap();
    assert_eq!(*task.last_report(), CuJointActionReport::default());

    // Joint 0 requests +0.1 (neither step nor limit clamped).
    // Joint 1 requests +0.35 from 0.30 -> delta 0.35 > max_step 0.2 (step clamped to 0.50),
    // then 0.50 is inside [-0.5, 0.5] so not joint-limited.
    let mut st = state::<2>(0.0);
    st.positions = [rev(0.0), rev(0.30)];
    let out = run_values(&mut task, [0.1, 0.35], st.clone());
    assert_eq!(out.status, CuFollowStatus::Running);
    let report = *task.last_report();
    assert_eq!(report.step_limited_mask, 0b10);
    assert_eq!(report.step_limited_count, 1);
    assert_eq!(report.joint_limited_mask, 0);
    assert_eq!(report.joint_limited_count, 0);
    assert!(report.is_step_limited(1));
    assert!(!report.is_step_limited(0));
    assert!(!report.is_joint_limited(1));
    assert!(report.any_limited());
    assert!((report.max_requested_delta_si - 0.35).abs() < 1e-7);

    // Held delta keeps previous target and resets last_report.
    let out = run(
        &mut task,
        Some(action(0.35, CuPolicyStatus::Held)),
        Some(st),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert_eq!(*task.last_report(), CuJointActionReport::default());
    assert!(!task.last_report().any_limited());

    // Joint 0 at 0.45 requests +0.15 -> delta 0.15 <= max_step 0.2 (not step-limited),
    // target 0.60 clamped to 0.50 (joint-limited).
    // Joint 1 at 0.45 requests +0.30 -> delta 0.30 > max_step 0.2 (step-limited to 0.65),
    // then 0.65 clamped to 0.50 (also joint-limited!).
    let mut st2 = state::<2>(0.45);
    st2.positions = [rev(0.45), rev(0.45)];
    // First clear previous target via Idle so reference is measured st2 (0.45).
    run(&mut task, None, Some(st2.clone()));
    assert_eq!(*task.last_report(), CuJointActionReport::default());

    let out = run_values(&mut task, [0.15, 0.30], st2.clone());
    assert_eq!(out.status, CuFollowStatus::Running);
    let report = *task.last_report();
    assert_eq!(report.step_limited_mask, 0b10);
    assert_eq!(report.step_limited_count, 1);
    assert_eq!(report.joint_limited_mask, 0b11);
    assert_eq!(report.joint_limited_count, 2);
    assert!(!report.is_step_limited(0));
    assert!(report.is_step_limited(1));
    assert!(report.is_joint_limited(0));
    assert!(report.is_joint_limited(1));
    assert!(report.any_limited());
    assert!((report.max_requested_delta_si - 0.30).abs() < 1e-7);

    // Fault action resets last_report.
    let out = run(
        &mut task,
        Some(action(0.1, CuPolicyStatus::Fault)),
        Some(st2),
    );
    assert_eq!(out.status, CuFollowStatus::ErrorEmptyTrajectory);
    assert_eq!(*task.last_report(), CuJointActionReport::default());

    // CuJointActionReport round-trips serde and bincode.
    let text = ron::to_string(&report).unwrap();
    let back: CuJointActionReport = ron::from_str(&text).unwrap();
    assert_eq!(back, report);
    let mut bytes = [0u8; 256];
    let len = bincode::encode_into_slice(report, &mut bytes, bincode::config::standard()).unwrap();
    let (decoded, _): (CuJointActionReport, usize) =
        bincode::decode_from_slice(&bytes[..len], bincode::config::standard()).unwrap();
    assert_eq!(decoded, report);
}
