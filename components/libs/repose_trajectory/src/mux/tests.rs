//! Unit tests for [`CuSetpointMuxTask`] and [`CuAuditedSetpointMuxTask`].

use super::CuAuditedSetpointMuxTask;
use super::CuSetpointMuxParams;
use super::CuSetpointMuxReport;
use super::CuSetpointMuxTask;
use super::CuSetpointSource;
use super::CuSetpointSwitchReason;
use super::DEFAULT_MUX_BLEND_TIME_S;
use super::params::quintic_correction;
use crate::CuFollowStatus;
use crate::CuTrajectoryFollowOutput;
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

const MS: u64 = 1_000_000;

fn sp(q: f64, v: f64, status: CuFollowStatus) -> CuTrajectoryFollowOutput<2> {
    let pos = [CuJointPosition::Revolute(Angle::new::<radian>(q)); 2];
    CuTrajectoryFollowOutput {
        positions: pos,
        velocities: pos.map(|p| CuJointVelocity::from_coordinate(p, v)),
        accelerations: pos.map(|p| CuJointAcceleration::from_coordinate(p, 0.0)),
        status,
    }
}

fn at(ns: u64) -> CuTime {
    CuTime::from_nanos(ns)
}

fn mux(blend: f64) -> CuSetpointMuxTask<2> {
    CuSetpointMuxTask::from_params(CuSetpointMuxParams {
        blend_time: Time::new::<second>(blend),
    })
    .unwrap()
}

/// Classical runs to 1.0 and finishes; returns the time of the next cycle.
fn transit(m: &mut CuSetpointMuxTask<2>, policy: Option<&CuTrajectoryFollowOutput<2>>) -> u64 {
    m.step(Some(&sp(0.5, 1.0, CuFollowStatus::Running)), policy, at(0));
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        policy,
        at(MS),
    );
    2 * MS
}

fn q(out: &CuTrajectoryFollowOutput<2>) -> f64 {
    out.positions[0].si_value()
}

fn v(out: &CuTrajectoryFollowOutput<2>) -> f64 {
    out.velocities[0].si_value()
}

#[test]
fn quintic_correction_starts_at_offset_and_settles() {
    let (p, v, a) = quintic_correction(0.3, -1.2, 4.0, 0.5, 0.0);
    assert!((p - 0.3).abs() < 1e-12 && (v + 1.2).abs() < 1e-12 && (a - 4.0).abs() < 1e-12);
    let (p, v, a) = quintic_correction(0.3, -1.2, 4.0, 0.5, 0.5 - 1e-9);
    assert!(p.abs() < 1e-6 && v.abs() < 1e-6 && a.abs() < 1e-3);
    // Velocity is the derivative of position.
    let h = 1e-6;
    let (p0, v0, a0) = quintic_correction(0.3, -1.2, 4.0, 0.5, 0.2);
    let (p1, v1, _) = quintic_correction(0.3, -1.2, 4.0, 0.5, 0.2 + h);
    assert!(((p1 - p0) / h - v0).abs() < 1e-4);
    assert!(((v1 - v0) / h - a0).abs() < 1e-3);
}

#[test]
fn params_reject_negative_blend_and_parse_ron() {
    assert!(
        CuSetpointMuxParams {
            blend_time: Time::new::<second>(-0.1)
        }
        .validate()
        .is_err()
    );
    let p: CuSetpointMuxParams = ron::from_str("(blend_time: 0.5)").unwrap();
    assert_eq!(p.blend_time.get::<second>(), 0.5);
    let p: CuSetpointMuxParams = ron::from_str("()").unwrap();
    assert_eq!(p.blend_time.get::<second>(), DEFAULT_MUX_BLEND_TIME_S);
}

#[test]
fn policy_is_ignored_until_classical_transit_finishes() {
    let mut m = mux(0.1);
    let policy = sp(5.0, 0.0, CuFollowStatus::Running);
    // Classical idle at boot: no handoff, even with a running policy.
    let out = m.step(
        Some(&sp(0.0, 0.0, CuFollowStatus::Idle)),
        Some(&policy),
        at(0),
    );
    assert_eq!(m.source(), CuSetpointSource::Classical);
    assert_eq!(out.status, CuFollowStatus::Idle);
    // A classical Finished that was never Running does not arm either.
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(MS),
    );
    assert_eq!(m.source(), CuSetpointSource::Classical);
    // Running passes through untouched.
    let out = m.step(
        Some(&sp(0.5, 1.0, CuFollowStatus::Running)),
        Some(&policy),
        at(2 * MS),
    );
    assert_eq!(out, sp(0.5, 1.0, CuFollowStatus::Running));
    // An idle policy blocks the handoff at Finished.
    let idle = sp(0.0, 0.0, CuFollowStatus::Idle);
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&idle),
        at(3 * MS),
    );
    assert_eq!(m.source(), CuSetpointSource::Classical);
    // The policy becoming ready later still hands over.
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(4 * MS),
    );
    assert_eq!(m.source(), CuSetpointSource::Policy);
}

#[test]
fn handoff_to_policy_is_bumpless_and_converges() {
    let mut m = mux(0.1);
    let policy = sp(1.2, 0.5, CuFollowStatus::Running);
    let t = transit(&mut m, None);
    assert_eq!(m.source(), CuSetpointSource::Classical);
    let out = m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(t),
    );
    assert_eq!(m.source(), CuSetpointSource::Policy);
    assert!(m.is_blending());
    // First cycle continues exactly from the last classical setpoint.
    assert!((q(&out) - 1.0).abs() < 1e-12);
    assert!(v(&out).abs() < 1e-12);
    assert_eq!(out.status, CuFollowStatus::Running);
    // 1 kHz cycles: no step larger than a smooth motion allows.
    let mut prev = q(&out);
    for k in 1..=100 {
        let out = m.step(
            Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
            Some(&policy),
            at(t + k * MS),
        );
        assert!((q(&out) - prev).abs() < 4e-3, "cycle {k}");
        prev = q(&out);
    }
    assert!(!m.is_blending());
    let out = m.step(None, Some(&policy), at(t + 101 * MS));
    assert_eq!(out, policy);
}

#[test]
fn policy_fault_falls_back_to_hold_and_needs_a_new_plan() {
    let mut m = mux(0.0);
    let policy = sp(1.3, 0.0, CuFollowStatus::Running);
    let t = transit(&mut m, Some(&policy));
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(t),
    );
    let fault = sp(0.9, 0.0, CuFollowStatus::ErrorEmptyTrajectory);
    let out = m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&fault),
        at(t + MS),
    );
    assert_eq!(m.source(), CuSetpointSource::Hold);
    // Holds where the policy left the arm, not the stale pre-grasp pose.
    assert!((q(&out) - 1.3).abs() < 1e-12);
    assert_eq!(out.status, CuFollowStatus::Finished);
    // A recovered policy and a still-finished classical do not resume.
    let out = m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(t + 2 * MS),
    );
    assert_eq!(m.source(), CuSetpointSource::Hold);
    assert!((q(&out) - 1.3).abs() < 1e-12);
    // A new classical plan (retract) takes over.
    let retract = sp(1.29, -0.2, CuFollowStatus::Running);
    let out = m.step(Some(&retract), Some(&policy), at(t + 3 * MS));
    assert_eq!(m.source(), CuSetpointSource::Classical);
    assert_eq!(out, retract);
}

#[test]
fn missing_idle_or_non_finite_policy_holds() {
    for bad in [
        None,
        Some(sp(1.3, 0.0, CuFollowStatus::Idle)),
        Some(sp(f64::NAN, 0.0, CuFollowStatus::Running)),
        Some(sp(1.3, f64::INFINITY, CuFollowStatus::Running)),
    ] {
        let mut m = mux(0.1);
        let policy = sp(1.3, 0.0, CuFollowStatus::Running);
        let t = transit(&mut m, Some(&policy));
        m.step(
            Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
            Some(&policy),
            at(t),
        );
        let out = m.step(
            Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
            bad.as_ref(),
            at(t + MS),
        );
        assert_eq!(m.source(), CuSetpointSource::Hold, "{bad:?}");
        assert!(q(&out).is_finite() && v(&out).is_finite());
    }
}

#[test]
fn hold_blend_carries_velocity_into_a_stop() {
    let mut m = mux(0.1);
    let t = transit(&mut m, None);
    // Policy moving at 1 rad/s when it stops.
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&sp(1.0, 1.0, CuFollowStatus::Running)),
        at(t),
    );
    for k in 1..=200 {
        m.step(
            None,
            Some(&sp(1.0, 1.0, CuFollowStatus::Running)),
            at(t + k * MS),
        );
    }
    let out = m.step(None, None, at(t + 201 * MS));
    assert_eq!(m.source(), CuSetpointSource::Hold);
    // Velocity continuous at the switch, then a stop.
    assert!((v(&out) - 1.0).abs() < 1e-2);
    assert_eq!(out.status, CuFollowStatus::Running);
    let out = m.step(None, None, at(t + 400 * MS));
    assert_eq!(out.status, CuFollowStatus::Finished);
    assert_eq!(v(&out), 0.0);
}

#[test]
fn new_classical_plan_preempts_policy() {
    let mut m = mux(0.05);
    let policy = sp(1.3, 0.0, CuFollowStatus::Running);
    let t = transit(&mut m, Some(&policy));
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(t),
    );
    assert_eq!(m.source(), CuSetpointSource::Policy);
    m.step(
        Some(&sp(1.25, 0.0, CuFollowStatus::Running)),
        Some(&policy),
        at(t + MS),
    );
    assert_eq!(m.source(), CuSetpointSource::Classical);
    // Re-armed: finishing the new plan hands over again.
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(t + 2 * MS),
    );
    assert_eq!(m.source(), CuSetpointSource::Policy);
}

#[test]
fn mismatched_joint_kinds_hold() {
    let mut m = mux(0.1);
    let t = transit(&mut m, None);
    let mut policy = sp(1.3, 0.0, CuFollowStatus::Running);
    policy.positions[1] = CuJointPosition::Fixed;
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(t),
    );
    assert_eq!(m.source(), CuSetpointSource::Classical);
}

#[test]
fn freeze_thaw_mid_blend_resumes_identically() {
    let mut original = mux(0.1);
    let policy = sp(1.2, 0.5, CuFollowStatus::Running);
    let t = transit(&mut original, Some(&policy));
    original.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(t),
    );
    original.step(None, Some(&policy), at(t + 10 * MS));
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
    let mut restored = mux(0.1);
    restored.thaw(&mut decoder).unwrap();
    assert_eq!(restored.source(), CuSetpointSource::Policy);
    for k in 11..60 {
        let a = original.step(None, Some(&policy), at(t + k * MS));
        let b = restored.step(None, Some(&policy), at(t + k * MS));
        assert_eq!(a, b);
    }
}

fn frozen_len(m: &CuSetpointMuxTask<2>) -> usize {
    let mut bytes = [0u8; 4096];
    let mut encoder = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut bytes),
        bincode::config::standard(),
    );
    m.freeze(&mut encoder).unwrap();
    encoder.into_writer().bytes_written()
}

#[test]
fn frozen_size_never_grows() {
    // Copper sizes the keyframe buffer from the frozen size before the
    // first cycle; a larger snapshot later fails the keyframe.
    let mut m = mux(0.1);
    let initial = frozen_len(&m);
    let policy = sp(1.2, 0.5, CuFollowStatus::Running);
    let t = transit(&mut m, None);
    assert!(frozen_len(&m) <= initial);
    m.step(
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        at(t),
    );
    assert!(m.is_blending());
    assert!(frozen_len(&m) <= initial);
    m.step(None, None, at(u64::MAX / 2));
    assert_eq!(m.source(), CuSetpointSource::Hold);
    assert!(frozen_len(&m) <= initial);
}

#[test]
fn process_uses_active_source_tov() {
    let (ctx, _) = CuContext::new_mock_clock();
    let mut m = mux(0.0);
    let mut c = CuMsg::new(Some(sp(0.5, 1.0, CuFollowStatus::Running)));
    c.tov = Tov::Time(at(7 * MS));
    let p = CuMsg::<CuTrajectoryFollowOutput<2>>::new(None);
    let mut out = CuMsg::new(None);
    m.process(&ctx, &(&c, &p), &mut out).unwrap();
    assert_eq!(out.tov, Tov::Time(at(7 * MS)));
    assert_eq!(out.payload().unwrap().status, CuFollowStatus::Running);
}

fn eval_report(
    m: &mut CuSetpointMuxTask<2>,
    classical: Option<&CuTrajectoryFollowOutput<2>>,
    policy: Option<&CuTrajectoryFollowOutput<2>>,
    t_ns: u64,
) -> (CuTrajectoryFollowOutput<2>, CuSetpointMuxReport) {
    let mut out = CuTrajectoryFollowOutput::default();
    let mut report = CuSetpointMuxReport::default();
    m.evaluate(classical, policy, at(t_ns), &mut out, &mut report);
    assert_eq!(*m.last_report(), report);
    (out, report)
}

fn audited_mux(blend: f64) -> CuAuditedSetpointMuxTask<2> {
    CuAuditedSetpointMuxTask::from_params(CuSetpointMuxParams {
        blend_time: Time::new::<second>(blend),
    })
    .unwrap()
}

fn audited_frozen_len(m: &CuAuditedSetpointMuxTask<2>) -> usize {
    let mut bytes = [0u8; 4096];
    let mut encoder = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut bytes),
        bincode::config::standard(),
    );
    m.freeze(&mut encoder).unwrap();
    encoder.into_writer().bytes_written()
}

#[test]
fn switch_reasons_and_switched_edge_trigger() {
    let policy_run = sp(1.2, 0.1, CuFollowStatus::Running);

    // 1. Initial -> Classical running -> TransitFinishedToPolicy -> PolicyMissing -> ClassicalPreempted
    let mut m = mux(0.0);
    assert_eq!(
        *m.last_report(),
        CuSetpointMuxReport {
            source: CuSetpointSource::Classical,
            switched: false,
            reason: CuSetpointSwitchReason::Initial,
            blending: false,
            blend_progress: 1.0,
        }
    );
    let (_, r) = eval_report(
        &mut m,
        Some(&sp(0.5, 1.0, CuFollowStatus::Running)),
        None,
        0,
    );
    assert_eq!(r.source, CuSetpointSource::Classical);
    assert!(!r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::Initial);

    let (_, r) = eval_report(
        &mut m,
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy_run),
        MS,
    );
    assert_eq!(r.source, CuSetpointSource::Policy);
    assert!(r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::TransitFinishedToPolicy);

    // Steady Policy cycle clears `switched` while preserving `reason`.
    let (_, r) = eval_report(
        &mut m,
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy_run),
        2 * MS,
    );
    assert_eq!(r.source, CuSetpointSource::Policy);
    assert!(!r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::TransitFinishedToPolicy);

    // PolicyMissing -> Hold
    let (_, r) = eval_report(
        &mut m,
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        None,
        3 * MS,
    );
    assert_eq!(r.source, CuSetpointSource::Hold);
    assert!(r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::PolicyMissing);

    // Steady Hold clears `switched` and preserves `reason`.
    let (_, r) = eval_report(
        &mut m,
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        None,
        4 * MS,
    );
    assert_eq!(r.source, CuSetpointSource::Hold);
    assert!(!r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::PolicyMissing);

    // ClassicalPreempted from Hold
    let (_, r) = eval_report(
        &mut m,
        Some(&sp(1.0, -0.2, CuFollowStatus::Running)),
        Some(&policy_run),
        5 * MS,
    );
    assert_eq!(r.source, CuSetpointSource::Classical);
    assert!(r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::ClassicalPreempted);

    // ClassicalPreempted from Policy directly
    let (_, r) = eval_report(
        &mut m,
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy_run),
        6 * MS,
    );
    assert_eq!(r.source, CuSetpointSource::Policy);
    assert!(r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::TransitFinishedToPolicy);

    let (_, r) = eval_report(
        &mut m,
        Some(&sp(0.9, -0.1, CuFollowStatus::Running)),
        Some(&policy_run),
        7 * MS,
    );
    assert_eq!(r.source, CuSetpointSource::Classical);
    assert!(r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::ClassicalPreempted);

    // 2. PolicyIdle (including default Fixed/Idle payload), PolicyFinished, PolicyFault, PolicyUnusable
    let default_idle = CuTrajectoryFollowOutput::<2>::default();
    let mut mismatched_policy = policy_run.clone();
    mismatched_policy.positions[1] = CuJointPosition::Fixed;

    let policy_cases = [
        (
            sp(1.2, 0.0, CuFollowStatus::Idle),
            CuSetpointSwitchReason::PolicyIdle,
        ),
        (default_idle, CuSetpointSwitchReason::PolicyIdle),
        (
            sp(1.2, 0.0, CuFollowStatus::Finished),
            CuSetpointSwitchReason::PolicyFinished,
        ),
        (
            sp(1.2, 0.0, CuFollowStatus::ErrorEmptyTrajectory),
            CuSetpointSwitchReason::PolicyFault,
        ),
        (
            sp(f64::NAN, 0.0, CuFollowStatus::Running),
            CuSetpointSwitchReason::PolicyUnusable,
        ),
        (mismatched_policy, CuSetpointSwitchReason::PolicyUnusable),
    ];
    for (bad_policy, expected_reason) in policy_cases {
        let mut m = mux(0.0);
        let t = transit(&mut m, Some(&policy_run));
        let (_, r) = eval_report(
            &mut m,
            Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
            Some(&policy_run),
            t,
        );
        assert_eq!(r.source, CuSetpointSource::Policy);
        assert_eq!(r.reason, CuSetpointSwitchReason::TransitFinishedToPolicy);

        let (_, r) = eval_report(
            &mut m,
            Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
            Some(&bad_policy),
            t + MS,
        );
        assert_eq!(r.source, CuSetpointSource::Hold);
        assert!(r.switched);
        assert_eq!(r.reason, expected_reason);
    }

    // 3. ClassicalUnusable (non-finite and mismatched joint kinds)
    let mut m = mux(0.0);
    let (_, r) = eval_report(
        &mut m,
        Some(&sp(f64::INFINITY, 0.0, CuFollowStatus::Running)),
        None,
        0,
    );
    assert_eq!(r.source, CuSetpointSource::Hold);
    assert!(r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::ClassicalUnusable);

    let mut m = mux(0.0);
    eval_report(
        &mut m,
        Some(&sp(0.5, 1.0, CuFollowStatus::Running)),
        None,
        0,
    );
    let mut bad_classical = sp(0.6, 1.0, CuFollowStatus::Running);
    bad_classical.positions[0] = CuJointPosition::Fixed;
    let (_, r) = eval_report(&mut m, Some(&bad_classical), None, MS);
    assert_eq!(r.source, CuSetpointSource::Hold);
    assert!(r.switched);
    assert_eq!(r.reason, CuSetpointSwitchReason::ClassicalUnusable);
}

#[test]
fn blend_progress_advances_monotonically() {
    let mut m = mux(0.1);
    let policy = sp(1.2, 0.5, CuFollowStatus::Running);
    let t = transit(&mut m, None);
    assert!(!m.last_report().blending);
    assert_eq!(m.last_report().blend_progress, 1.0);

    let (_, r) = eval_report(
        &mut m,
        Some(&sp(1.0, 0.0, CuFollowStatus::Finished)),
        Some(&policy),
        t,
    );
    assert!(r.switched);
    assert!(r.blending);
    assert_eq!(r.blend_progress, 0.0);

    let mut prev_progress = r.blend_progress;
    for k in 1..100 {
        let (_, r) = eval_report(&mut m, None, Some(&policy), t + k * MS);
        assert!(!r.switched);
        assert!(r.blending);
        assert!(r.blend_progress > prev_progress);
        assert!(r.blend_progress < 1.0);
        prev_progress = r.blend_progress;
    }

    // At elapsed == blend_time (100 ms), blend completes.
    let (_, r) = eval_report(&mut m, None, Some(&policy), t + 100 * MS);
    assert!(!r.blending);
    assert_eq!(r.blend_progress, 1.0);
}

#[test]
fn audited_mux_process_emits_matching_tov_and_constant_freezable() {
    let (ctx, _) = CuContext::new_mock_clock();
    let mut m = audited_mux(0.1);
    let initial_len = audited_frozen_len(&m);

    // Check RON config construction and validation.
    let mut cfg = ComponentConfig::default();
    cfg.0.insert("blend_time".into(), 0.1.into());
    let configured = CuAuditedSetpointMuxTask::<2>::new(Some(&cfg), ()).unwrap();
    assert_eq!(configured.params().blend_time.get::<second>(), 0.1);

    let mut bad_cfg = ComponentConfig::default();
    bad_cfg.0.insert("blend_time".into(), (-0.1).into());
    assert!(CuAuditedSetpointMuxTask::<2>::new(Some(&bad_cfg), ()).is_err());

    // Classical running cycle: Tov comes from input.0.
    let mut c = CuMsg::new(Some(sp(0.5, 1.0, CuFollowStatus::Running)));
    c.tov = Tov::Time(at(10 * MS));
    let mut p = CuMsg::<CuTrajectoryFollowOutput<2>>::new(None);
    p.tov = Tov::Time(at(11 * MS));
    let mut out = (CuMsg::new(None), CuMsg::new(None));
    m.process(&ctx, &(&c, &p), &mut out).unwrap();
    assert_eq!(out.0.tov, Tov::Time(at(10 * MS)));
    assert_eq!(out.1.tov, Tov::Time(at(10 * MS)));
    assert_eq!(
        out.1.payload().unwrap().reason,
        CuSetpointSwitchReason::Initial
    );
    assert!(!out.1.payload().unwrap().switched);
    assert_eq!(audited_frozen_len(&m), initial_len);

    // Classical finished + Policy running: switches to Policy, Tov comes from input.1.
    let mut c = CuMsg::new(Some(sp(1.0, 0.0, CuFollowStatus::Finished)));
    c.tov = Tov::Time(at(20 * MS));
    let mut p = CuMsg::new(Some(sp(1.2, 0.5, CuFollowStatus::Running)));
    p.tov = Tov::Time(at(25 * MS));
    m.process(&ctx, &(&c, &p), &mut out).unwrap();
    assert_eq!(out.0.tov, Tov::Time(at(25 * MS)));
    assert_eq!(out.1.tov, Tov::Time(at(25 * MS)));
    let rep = *out.1.payload().unwrap();
    assert_eq!(rep.source, CuSetpointSource::Policy);
    assert!(rep.switched);
    assert_eq!(rep.reason, CuSetpointSwitchReason::TransitFinishedToPolicy);
    assert!(rep.blending);
    assert_eq!(rep.blend_progress, 0.0);
    assert_eq!(audited_frozen_len(&m), initial_len);

    // Freeze/thaw mid-blend preserves report, reason, and future cycles identically.
    let mut p_next = CuMsg::new(Some(sp(1.2, 0.5, CuFollowStatus::Running)));
    p_next.tov = Tov::Time(at(35 * MS));
    m.process(&ctx, &(&c, &p_next), &mut out).unwrap();
    assert_eq!(audited_frozen_len(&m), initial_len);

    let mut bytes = [0u8; 4096];
    let mut encoder = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut bytes),
        bincode::config::standard(),
    );
    m.freeze(&mut encoder).unwrap();
    let len = encoder.into_writer().bytes_written();
    let mut decoder = bincode::de::DecoderImpl::new(
        bincode::de::read::SliceReader::new(&bytes[..len]),
        bincode::config::standard(),
        (),
    );
    let mut restored = audited_mux(0.1);
    restored.thaw(&mut decoder).unwrap();
    assert_eq!(restored.last_report(), m.last_report());

    for k in 4..10 {
        let mut pk = CuMsg::new(Some(sp(1.2, 0.5, CuFollowStatus::Running)));
        pk.tov = Tov::Time(at((25 + k * 10) * MS));
        let mut out_a = (CuMsg::new(None), CuMsg::new(None));
        let mut out_b = (CuMsg::new(None), CuMsg::new(None));
        m.process(&ctx, &(&c, &pk), &mut out_a).unwrap();
        restored.process(&ctx, &(&c, &pk), &mut out_b).unwrap();
        assert_eq!(out_a.0.payload(), out_b.0.payload());
        assert_eq!(out_a.1.payload(), out_b.1.payload());
    }

    // Fault drops to Hold with PolicyFault and constant frozen size.
    let mut p_fault = CuMsg::new(Some(sp(1.2, 0.0, CuFollowStatus::ErrorEmptyTrajectory)));
    p_fault.tov = Tov::Time(at(200 * MS));
    c.tov = Tov::Time(at(200 * MS));
    m.process(&ctx, &(&c, &p_fault), &mut out).unwrap();
    assert_eq!(out.1.payload().unwrap().source, CuSetpointSource::Hold);
    assert!(out.1.payload().unwrap().switched);
    assert_eq!(
        out.1.payload().unwrap().reason,
        CuSetpointSwitchReason::PolicyFault
    );
    assert_eq!(audited_frozen_len(&m), initial_len);

    // Classical preempts Hold with ClassicalPreempted and constant frozen size.
    let mut c_retract = CuMsg::new(Some(sp(1.1, -0.2, CuFollowStatus::Running)));
    c_retract.tov = Tov::Time(at(210 * MS));
    m.process(&ctx, &(&c_retract, &p_fault), &mut out).unwrap();
    assert_eq!(out.1.payload().unwrap().source, CuSetpointSource::Classical);
    assert!(out.1.payload().unwrap().switched);
    assert_eq!(
        out.1.payload().unwrap().reason,
        CuSetpointSwitchReason::ClassicalPreempted
    );
    assert_eq!(audited_frozen_len(&m), initial_len);
}

#[test]
fn switch_reason_serializes_snake_case() {
    let s = ron::to_string(&CuSetpointSwitchReason::TransitFinishedToPolicy).unwrap();
    assert_eq!(s, "transit_finished_to_policy");
    let parsed: CuSetpointSwitchReason = ron::from_str(&s).unwrap();
    assert_eq!(parsed, CuSetpointSwitchReason::TransitFinishedToPolicy);
}
