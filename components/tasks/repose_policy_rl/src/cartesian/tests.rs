//! Unit tests for [`CuCartesianActionTask`], [`CuCartesianActionParams`], and rotation math.

use super::CuCartesianActionParams;
use super::CuCartesianActionReport;
use super::CuCartesianActionTask;
use super::CuRotationEncoding;
use super::math::rotation_vector_of;
use super::math::rpy_matrix;
use crate::payload::CuPolicyAction;
use crate::payload::CuPolicyStatus;
use cu_spatial_payloads::Transform3D;
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Time;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use cu29::units::si::velocity::meter_per_second;
use repose_kinematics::CuDiffIkStatus;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity as KinVelocity;
use repose_kinematics::CuRobotStatus;
use repose_kinematics::CuTwistFrame;
use repose_kinematics::igus_rebel_chain;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;

const PERIOD: f64 = 0.02;
/// A well-conditioned igus ReBeL configuration (wrist not straight).
const NOMINAL: [f64; 6] = [0.3, 0.5, 1.0, 0.2, 0.8, 0.1];

fn rev(value: f64) -> CuJointPosition {
    CuJointPosition::Revolute(Angle::new::<radian>(value))
}

fn params() -> CuCartesianActionParams<6> {
    CuCartesianActionParams {
        chain: Some(igus_rebel_chain().into()),
        period: Some(Time::new::<second>(PERIOD)),
        translation_scale: Length::new::<meter>(0.01),
        rotation_scale: Angle::new::<radian>(0.01),
        ..CuCartesianActionParams::default()
    }
}

fn state(q: [f64; 6]) -> CuJointStatePayload<6> {
    CuJointStatePayload {
        status: CuRobotStatus::Ready,
        positions: q.map(rev),
        velocities: [KinVelocity::default(); 6],
    }
}

fn action<const ACT: usize>(values: [f32; ACT], status: CuPolicyStatus) -> CuPolicyAction<ACT> {
    CuPolicyAction {
        model_identity: None,
        values,
        status,
    }
}

fn run<const ACT: usize>(
    task: &mut CuCartesianActionTask<6, ACT>,
    act: Option<CuPolicyAction<ACT>>,
    st: Option<CuJointStatePayload<6>>,
) -> (CuTrajectoryFollowOutput<6>, CuCartesianActionReport) {
    let (ctx, _clock) = CuContext::new_mock_clock();
    let action_msg = CuMsg::new(act);
    let state_msg = CuMsg::new(st);
    let mut output = (
        CuMsg::<CuTrajectoryFollowOutput<6>>::default(),
        CuMsg::<CuCartesianActionReport>::default(),
    );
    task.process(&ctx, &(&action_msg, &state_msg), &mut output)
        .unwrap();
    (
        output.0.payload().unwrap().clone(),
        output.1.payload().unwrap().clone(),
    )
}

fn pose(q: &[CuJointPosition; 6]) -> [[f64; 4]; 4] {
    let mut ee = Transform3D::<f64>::identity();
    igus_rebel_chain().forward_kinematics(q, &mut ee).unwrap();
    ee.to_matrix()
}

fn translation(m: &[[f64; 4]; 4]) -> [f64; 3] {
    [m[0][3], m[1][3], m[2][3]]
}

fn rotation(m: &[[f64; 4]; 4]) -> [[f64; 3]; 3] {
    core::array::from_fn(|i| core::array::from_fn(|j| m[i][j]))
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// Rotation vector of `R_b * R_a^T` (the rotation from `a` to `b`, in
/// the base frame).
fn base_rotation(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [f64; 3] {
    let m: [[f64; 3]; 3] =
        core::array::from_fn(|i| core::array::from_fn(|j| (0..3).map(|k| b[i][k] * a[j][k]).sum()));
    rotation_vector_of(&m)
}

fn assert_close(got: [f64; 3], want: [f64; 3], tol: f64) {
    assert!(
        norm(sub(got, want)) <= tol,
        "{got:?} != {want:?} (tol {tol})"
    );
}

#[test]
fn base_translation_moves_the_tool_along_the_requested_axis() {
    let mut task = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    let start = state(NOMINAL);
    // 0.5 * 0.01 m = 5 mm along base +x.
    let (out, report) = run(
        &mut task,
        Some(action(
            [0.5, 0.0, 0.0, 0.0, 0.0, 0.0],
            CuPolicyStatus::Fresh,
        )),
        Some(start.clone()),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert!(matches!(
        report.ik_status,
        Some(CuDiffIkStatus::Nominal { .. })
    ));
    let before = pose(&start.positions);
    let after = pose(&out.positions);
    // Damped least squares executes slightly less than requested.
    assert_close(
        sub(translation(&after), translation(&before)),
        [0.005, 0.0, 0.0],
        0.0005,
    );
    assert!(norm(base_rotation(&rotation(&before), &rotation(&after))) < 0.005);
    // The setpoint velocity executes the change in one period.
    for ((position, velocity), start) in out.positions.iter().zip(&out.velocities).zip(NOMINAL) {
        let change = position.si_value() - start;
        assert!((velocity.si_value() * PERIOD - change).abs() < 1e-12);
    }
}

#[test]
fn rpy_and_rotation_vector_agree_on_a_single_axis_rotation() {
    for rotation_kind in [CuRotationEncoding::Rpy, CuRotationEncoding::RotationVector] {
        let mut p = params();
        p.rotation = rotation_kind;
        let mut task = CuCartesianActionTask::<6, 6>::from_params(p).unwrap();
        let start = state(NOMINAL);
        // 1.0 * 0.01 rad of yaw about base z.
        let (out, _) = run(
            &mut task,
            Some(action(
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                CuPolicyStatus::Fresh,
            )),
            Some(start.clone()),
        );
        let before = pose(&start.positions);
        let after = pose(&out.positions);
        assert_close(
            base_rotation(&rotation(&before), &rotation(&after)),
            [0.0, 0.0, 0.01],
            0.001,
        );
        assert!(norm(sub(translation(&after), translation(&before))) < 0.0005);
    }
}

#[test]
fn body_frame_translation_follows_the_tool_axis() {
    let mut p = params();
    p.frame = CuTwistFrame::Body;
    let mut task = CuCartesianActionTask::<6, 6>::from_params(p).unwrap();
    let start = state(NOMINAL);
    // 5 mm along the tool z axis (the approach direction).
    let (out, _) = run(
        &mut task,
        Some(action(
            [0.0, 0.0, 0.5, 0.0, 0.0, 0.0],
            CuPolicyStatus::Fresh,
        )),
        Some(start.clone()),
    );
    let before = pose(&start.positions);
    let after = pose(&out.positions);
    let tool_z = [before[0][2], before[1][2], before[2][2]];
    assert_close(
        sub(translation(&after), translation(&before)),
        tool_z.map(|v| v * 0.005),
        0.0005,
    );
}

#[test]
fn closed_loop_tracking_reaches_the_accumulated_displacement() {
    let mut task = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    let mut q = NOMINAL;
    let start = translation(&pose(&state(q).positions));
    // 40 cycles of 2 mm down: 80 mm, with the arm tracking perfectly.
    for _ in 0..40 {
        let (out, _) = run(
            &mut task,
            Some(action(
                [0.0, 0.0, -0.2, 0.0, 0.0, 0.0],
                CuPolicyStatus::Fresh,
            )),
            Some(state(q)),
        );
        assert_eq!(out.status, CuFollowStatus::Running);
        q = out.positions.map(|p| p.si_value());
    }
    let end = translation(&pose(&state(q).positions));
    // DLS shortfall per step does not accumulate into drift sideways.
    let moved = sub(end, start);
    assert!((moved[2] + 0.08).abs() < 0.008, "{moved:?}");
    assert!(
        moved[0].abs() < 0.003 && moved[1].abs() < 0.003,
        "{moved:?}"
    );
}

#[test]
fn cartesian_limits_shorten_the_delta_and_are_reported() {
    let mut p = params();
    p.max_translation = Some(Length::new::<meter>(0.002));
    p.max_rotation = Some(Angle::new::<radian>(0.005));
    let mut task = CuCartesianActionTask::<6, 6>::from_params(p).unwrap();
    let start = state(NOMINAL);
    // 3 * 0.01 = 30 mm requested, 2 mm allowed; 0.03 rad requested, 0.005 allowed.
    let (out, report) = run(
        &mut task,
        Some(action(
            [3.0, 0.0, 0.0, 3.0, 0.0, 0.0],
            CuPolicyStatus::Fresh,
        )),
        Some(start.clone()),
    );
    assert!(report.translation_limited && report.rotation_limited);
    let before = pose(&start.positions);
    let after = pose(&out.positions);
    let moved = norm(sub(translation(&after), translation(&before)));
    assert!(moved <= 0.002 + 1e-4 && moved > 0.0015, "{moved}");
    let turned = norm(base_rotation(&rotation(&before), &rotation(&after)));
    assert!(turned <= 0.005 + 5e-4, "{turned}");
}

#[test]
fn joint_velocity_limits_bound_a_huge_request() {
    let mut p = params();
    p.translation_scale = Length::new::<meter>(1.0);
    let mut task = CuCartesianActionTask::<6, 6>::from_params(p).unwrap();
    // 1 m in one 20 ms cycle: 50 m/s, far beyond the joints.
    let (out, report) = run(
        &mut task,
        Some(action(
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            CuPolicyStatus::Fresh,
        )),
        Some(state(NOMINAL)),
    );
    assert!(matches!(
        report.ik_status,
        Some(CuDiffIkStatus::VelocityScaled { .. })
    ));
    let max_velocity = 2.16;
    for (j, ((position, velocity), start)) in out
        .positions
        .iter()
        .zip(&out.velocities)
        .zip(NOMINAL)
        .enumerate()
    {
        let step = (position.si_value() - start).abs();
        assert!(step <= max_velocity * PERIOD + 1e-9, "joint {j}: {step}");
        assert!(velocity.si_value().abs() <= max_velocity + 1e-9);
    }
}

#[test]
fn a_singular_wrist_is_damped_not_amplified() {
    let mut task = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    // Joint 5 at zero aligns joints 4 and 6: a wrist singularity.
    let singular = [0.3, 0.5, 1.0, 0.2, 0.0, 0.1];
    let (out, report) = run(
        &mut task,
        Some(action(
            [0.0, 0.0, 0.0, 0.5, 0.5, 0.0],
            CuPolicyStatus::Fresh,
        )),
        Some(state(singular)),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert!(
        matches!(
            report.ik_status,
            Some(CuDiffIkStatus::SingularityDamped { .. } | CuDiffIkStatus::VelocityScaled { .. })
        ),
        "{:?}",
        report.ik_status
    );
    for (j, (position, start)) in out.positions.iter().zip(singular).enumerate() {
        let step = (position.si_value() - start).abs();
        assert!(
            step.is_finite() && step <= 2.16 * PERIOD + 1e-9,
            "joint {j}: {step}"
        );
    }
}

#[test]
fn targets_stay_inside_the_joint_limits() {
    let mut task = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    // Joint 5 sits on its upper limit; push the tool every way.
    let mut q = NOMINAL;
    q[4] = 1.65806;
    let chain = igus_rebel_chain();
    for values in [
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, -1.0, 0.0],
        [0.0, -1.0, 1.0, 1.0, 0.0, 1.0],
    ] {
        let (out, _) = run(
            &mut task,
            Some(action(values, CuPolicyStatus::Fresh)),
            Some(state(q)),
        );
        assert!(chain.is_within_limits(&out.positions), "{values:?}");
    }
}

#[test]
fn hold_cases_drop_the_target_and_hold_the_measured_position() {
    let mut task = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    let go = action([0.5, 0.0, 0.0, 0.0, 0.0, 0.0], CuPolicyStatus::Fresh);
    let (moved, _) = run(&mut task, Some(go.clone()), Some(state(NOMINAL)));

    // No joint state: the previous target is kept, Idle.
    let (out, report) = run(&mut task, Some(go.clone()), None);
    assert_eq!(out.status, CuFollowStatus::Idle);
    assert_eq!(out.positions, moved.positions);
    assert_eq!(report.ik_status, None);

    let measured = state(NOMINAL).positions;
    let mut not_ready = state(NOMINAL);
    not_ready.status = CuRobotStatus::EmergencyStop;
    let mut nan_values = go.clone();
    nan_values.values[4] = f32::NAN;
    let mut bad_state = state(NOMINAL);
    bad_state.positions[2] = CuJointPosition::Prismatic(Length::new::<meter>(0.0));
    let cases = [
        (None, state(NOMINAL), CuFollowStatus::Idle),
        (
            Some(action([0.5; 6], CuPolicyStatus::Idle)),
            state(NOMINAL),
            CuFollowStatus::Idle,
        ),
        (Some(go.clone()), not_ready, CuFollowStatus::Idle),
        (
            Some(action([0.5; 6], CuPolicyStatus::Fault)),
            state(NOMINAL),
            CuFollowStatus::ErrorEmptyTrajectory,
        ),
        (
            Some(nan_values),
            state(NOMINAL),
            CuFollowStatus::ErrorEmptyTrajectory,
        ),
    ];
    for (act, st, status) in cases {
        let (out, report) = run(&mut task, act.clone(), Some(st));
        assert_eq!(out.status, status, "{act:?}");
        assert_eq!(out.positions, measured, "{act:?}");
        assert!(out.velocities.iter().all(|v| v.si_value() == 0.0));
        assert_eq!(report.ik_status, None);
    }
    let (out, _) = run(&mut task, Some(go), Some(bad_state));
    assert_eq!(out.status, CuFollowStatus::ErrorEmptyTrajectory);
}

#[test]
fn a_held_delta_keeps_its_target() {
    let mut task = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    let values = [0.5, 0.0, 0.0, 0.0, 0.0, 0.0];
    let (first, _) = run(
        &mut task,
        Some(action(values, CuPolicyStatus::Fresh)),
        Some(state(NOMINAL)),
    );
    let (held, report) = run(
        &mut task,
        Some(action(values, CuPolicyStatus::Held)),
        Some(state(NOMINAL)),
    );
    assert_eq!(held.status, CuFollowStatus::Running);
    assert_eq!(held.positions, first.positions);
    assert!(held.velocities.iter().all(|v| v.si_value() == 0.0));
    assert_eq!(report.ik_status, None);
}

#[test]
fn offset_selects_the_pose_slice_and_is_bounded() {
    let mut p = params();
    p.offset = 1;
    let mut task = CuCartesianActionTask::<6, 7>::from_params(p).unwrap();
    // Element 0 is not ours (NaN must not fault); element 1 is dx.
    let (out, _) = run(
        &mut task,
        Some(action(
            [f32::NAN, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0],
            CuPolicyStatus::Fresh,
        )),
        Some(state(NOMINAL)),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert!(CuCartesianActionTask::<6, 6>::from_params(p).is_err());
    let mut p = params();
    p.offset = usize::MAX;
    assert!(CuCartesianActionTask::<6, 64>::from_params(p).is_err());
}

#[test]
fn freeze_thaw_resumes_identically() {
    let mut original = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    let values = [0.3, -0.2, 0.1, 0.0, 0.2, -0.1];
    run(
        &mut original,
        Some(action(values, CuPolicyStatus::Fresh)),
        Some(state(NOMINAL)),
    );
    let mut bytes = [0u8; 4096];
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
    let mut restored = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    restored.thaw(&mut decoder).unwrap();
    for status in [CuPolicyStatus::Held, CuPolicyStatus::Fresh] {
        let a = run(
            &mut original,
            Some(action(values, status)),
            Some(state(NOMINAL)),
        );
        let b = run(
            &mut restored,
            Some(action(values, status)),
            Some(state(NOMINAL)),
        );
        assert_eq!(a, b, "{status:?}");
    }
}

#[test]
fn rotation_vector_of_handles_small_and_half_turn_rotations() {
    assert_close(
        rotation_vector_of(&rpy_matrix(0.0, 0.0, 0.0)),
        [0.0; 3],
        1e-12,
    );
    assert_close(
        rotation_vector_of(&rpy_matrix(0.0, 0.0, 1e-10)),
        [0.0, 0.0, 1e-10],
        1e-15,
    );
    assert_close(
        rotation_vector_of(&rpy_matrix(0.3, 0.0, 0.0)),
        [0.3, 0.0, 0.0],
        1e-12,
    );
    let half = rotation_vector_of(&rpy_matrix(0.0, core::f64::consts::PI, 0.0));
    assert!(
        (norm(half) - core::f64::consts::PI).abs() < 1e-9,
        "{half:?}"
    );
    assert!(half[0].abs() < 1e-9 && half[2].abs() < 1e-9, "{half:?}");
}

#[test]
fn rotation_vector_of_keeps_the_sense_just_short_of_a_half_turn() {
    let almost = core::f64::consts::PI - 5e-7;
    let v = rotation_vector_of(&rpy_matrix(0.0, 0.0, -almost));
    assert_close(v, [0.0, 0.0, -almost], 1e-6);
    let v = rotation_vector_of(&rpy_matrix(0.0, 0.0, almost));
    assert_close(v, [0.0, 0.0, almost], 1e-6);
}

#[test]
fn a_limited_negative_near_half_turn_keeps_its_direction() {
    let mut p = params();
    p.rotation = CuRotationEncoding::Rpy;
    p.rotation_scale = Angle::new::<radian>(core::f64::consts::PI - 5e-7);
    p.max_rotation = Some(Angle::new::<radian>(0.05));
    let task = CuCartesianActionTask::<6, 6>::from_params(p).unwrap();
    let (twist, _, rotation_limited) = task.twist(&[0.0, 0.0, 0.0, 0.0, 0.0, -1.0]).unwrap();
    assert!(rotation_limited);
    let wz = twist.angular[2].get::<radian_per_second>() * PERIOD;
    assert!((wz + 0.05).abs() < 1e-9, "{wz}");
}

#[test]
fn huge_finite_translation_is_shortened_not_zeroed() {
    let mut p = params();
    p.translation_scale = Length::new::<meter>(1e200);
    p.max_translation = Some(Length::new::<meter>(0.005));
    let task = CuCartesianActionTask::<6, 6>::from_params(p).unwrap();
    let (twist, limited, _) = task.twist(&[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();
    assert!(limited);
    let dx = twist.linear[0].get::<meter_per_second>() * PERIOD;
    assert!((dx - 0.005).abs() < 1e-12, "{dx}");
}

#[test]
fn a_new_action_during_a_state_gap_is_applied_when_held() {
    let mut task = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    let a = [0.5, 0.0, 0.0, 0.0, 0.0, 0.0];
    let b = [0.0, 0.5, 0.0, 0.0, 0.0, 0.0];
    let (first, _) = run(
        &mut task,
        Some(action(a, CuPolicyStatus::Fresh)),
        Some(state(NOMINAL)),
    );
    // B arrives while there is no joint state: the old target is held.
    let (gap, _) = run(&mut task, Some(action(b, CuPolicyStatus::Fresh)), None);
    assert_eq!(gap.status, CuFollowStatus::Idle);
    assert_eq!(gap.positions, first.positions);
    // State is back and B is held: B is applied once, not A's target kept.
    let (out, report) = run(
        &mut task,
        Some(action(b, CuPolicyStatus::Held)),
        Some(state(NOMINAL)),
    );
    assert!(report.ik_status.is_some());
    let moved = sub(
        translation(&pose(&out.positions)),
        translation(&pose(&state(NOMINAL).positions)),
    );
    assert_close(moved, [0.0, 0.005, 0.0], 0.0005);
}

#[test]
fn velocity_shows_the_jump_from_an_out_of_limit_measurement() {
    let mut task = CuCartesianActionTask::<6, 6>::from_params(params()).unwrap();
    let mut q = NOMINAL;
    q[4] = 1.65806 + 0.1;
    let (out, _) = run(
        &mut task,
        Some(action([0.0; 6], CuPolicyStatus::Fresh)),
        Some(state(q)),
    );
    assert_eq!(out.status, CuFollowStatus::Running);
    assert!((out.positions[4].si_value() - 1.65806).abs() < 1e-9);
    assert!((out.velocities[4].si_value() + 0.1 / PERIOD).abs() < 1e-6);
}

#[test]
fn invalid_params_are_rejected() {
    let mut no_period = params();
    no_period.period = None;
    let mut no_chain = params();
    no_chain.chain = None;
    let mut bad_max = params();
    bad_max.max_translation = Some(Length::new::<meter>(0.0));
    let mut bad_rot = params();
    bad_rot.max_rotation = Some(Angle::new::<radian>(f64::NAN));
    let mut bad_scale = params();
    bad_scale.translation_scale = Length::new::<meter>(f64::INFINITY);
    let mut bad_ik = params();
    bad_ik.diff_ik.base_damping = 0.0;
    for p in [no_period, no_chain, bad_max, bad_rot, bad_scale, bad_ik] {
        assert!(
            CuCartesianActionTask::<6, 6>::from_params(p).is_err(),
            "{p:?}"
        );
    }
}

#[cfg(feature = "std")]
#[test]
fn params_read_from_ron_and_reject_typos() {
    let cfg: ComponentConfig = ron::from_str(
        r#"#![enable(unwrap_newtypes)] {"chain": "igus_rebel", "period": 0.02,
            "offset": 0, "frame": "body", "rotation": "rpy",
            "translation_scale": 0.01, "rotation_scale": 0.05,
            "max_translation": 0.005, "max_rotation": 0.05,
            "diff_ik": {"base_damping": 0.03}}"#,
    )
    .unwrap();
    let task = CuCartesianActionTask::<6, 7>::new(Some(&cfg), ()).unwrap();
    let p = task.params();
    assert_eq!(p.frame, CuTwistFrame::Body);
    assert_eq!(p.rotation, CuRotationEncoding::Rpy);
    assert_eq!(p.translation_scale.get::<meter>(), 0.01);
    assert_eq!(p.max_rotation.map(|a| a.get::<radian>()), Some(0.05));
    assert_eq!(p.diff_ik.base_damping, 0.03);

    for bad in [
        r#"{"chain": "igus_rebel"}"#,
        r#"{"period": 0.02}"#,
        r#"{"chain": "igus_rebel", "period": 0.02, "frame": "tool"}"#,
        r#"{"chain": "igus_rebel", "period": 0.02, "scale": 0.01}"#,
    ] {
        let cfg: ComponentConfig =
            ron::from_str(&format!("#![enable(unwrap_newtypes)] {bad}")).unwrap();
        assert!(
            CuCartesianActionTask::<6, 7>::new(Some(&cfg), ()).is_err(),
            "{bad}"
        );
    }
}
