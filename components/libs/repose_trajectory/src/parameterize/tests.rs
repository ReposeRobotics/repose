//! Unit tests for joint-space time-parameterization.

use super::CuJointTrajectoryLimits;
use super::CuTimingOverrides;
use super::CuTimingParams;
use super::CuTimingStatus;
use super::CuTrajectoryProfile;
use super::cubic::cubic_eval;
use super::parameterize;
use super::quintic::quintic_eval;
use super::scurve::scurve_joint_duration;
use super::scurve::scurve_shape;
use super::segment_minimum;
use super::trapezoid::joint_profile_duration;
use super::validation::vias_nonzero;
use super::validation::waypoint_velocity;
use crate::CuTrajectoryInterpolation;
use crate::CuTrajectoryPayload;
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::AngularVelocity;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointJerk;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

fn rev(q: f64) -> CuJointPosition {
    CuJointPosition::Revolute(Angle::new::<radian>(q))
}

fn rev_acc(a: f64) -> CuJointAcceleration {
    CuJointAcceleration::from_coordinate(rev(0.0), a)
}

fn rev_limits(v: f64, a: f64) -> CuJointTrajectoryLimits<1> {
    CuJointTrajectoryLimits::new(
        [CuJointVelocity::Revolute(AngularVelocity::new::<
            radian_per_second,
        >(v))],
        [rev_acc(a)],
    )
}

fn rev_limits_jerk(v: f64, a: f64, j: f64) -> CuJointTrajectoryLimits<1> {
    rev_limits(v, a).with_jerks([CuJointJerk::from_coordinate(rev(0.0), j)])
}

/// Default params and overrides: the synchronized trapezoidal timing.
fn trapezoid<const N: usize, const M: usize>(
    waypoints: &[[CuJointPosition; N]],
    limits: &CuJointTrajectoryLimits<N>,
    sample_period: Time,
    out: &mut CuTrajectoryPayload<N, M>,
) -> CuResult<CuTimingStatus> {
    let params = CuTimingParams {
        limits: *limits,
        sample_period,
        ..Default::default()
    };
    parameterize(waypoints, &params, CuTimingOverrides::default(), out)
}

fn with_profile<const N: usize, const M: usize>(
    waypoints: &[[CuJointPosition; N]],
    limits: &CuJointTrajectoryLimits<N>,
    profile: CuTrajectoryProfile,
    overrides: &CuTimingOverrides<'_, N>,
    sample_period: Time,
    out: &mut CuTrajectoryPayload<N, M>,
) -> CuResult<CuTimingStatus> {
    let params = CuTimingParams {
        limits: *limits,
        profile,
        sample_period,
    };
    parameterize(waypoints, &params, *overrides, out)
}

fn zero_vel() -> CuJointVelocity {
    CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(0.0))
}

fn rev_vel(v: f64) -> CuJointVelocity {
    CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(v))
}

fn max_sampled_velocity<const M: usize>(traj: &CuTrajectoryPayload<1, M>) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut i = 0;
    while i < traj.len() {
        let v = traj.points()[i].velocities[0].si_value();
        lo = lo.min(v);
        hi = hi.max(v);
        i += 1;
    }
    (lo, hi)
}

fn assert_strictly_increasing<const M: usize>(traj: &CuTrajectoryPayload<1, M>) {
    let mut i = 1;
    while i < traj.len() {
        assert!(
            traj.points()[i].time_from_start > traj.points()[i - 1].time_from_start,
            "times must be strictly increasing"
        );
        i += 1;
    }
}

#[test]
fn test_empty_path_yields_empty_status() {
    let mut out = CuTrajectoryPayload::<1>::new();
    let status = trapezoid(
        &[],
        &rev_limits(1.0, 1.0),
        Time::new::<second>(0.01),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::EmptyPath);
    assert!(out.is_empty());
}

#[test]
fn test_single_waypoint_is_zero_velocity_point() {
    let mut out = CuTrajectoryPayload::<1>::new();
    let status = trapezoid(
        &[[rev(0.5)]],
        &rev_limits(1.0, 1.0),
        Time::new::<second>(0.01),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    assert_eq!(out.len(), 1);
    assert_eq!(out.points()[0].time_from_start.get::<second>(), 0.0);
    assert_eq!(out.points()[0].positions[0].si_value(), 0.5);
    assert_eq!(out.points()[0].velocities[0].si_value(), 0.0);
}

#[test]
fn test_trapezoidal_duration_and_velocity_limits() {
    let mut out = CuTrajectoryPayload::<1, 512>::new();
    let status = trapezoid(
        &[[rev(0.0)], [rev(1.0)]],
        &rev_limits(0.5, 1.0),
        Time::new::<second>(0.02),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    // Trapezoidal: T = D/v + v/a = 2.0 + 0.5.
    assert!((out.duration().get::<second>() - 2.5).abs() < 1e-9);
    let (lo, hi) = max_sampled_velocity(&out);
    assert!(hi <= 0.5 + 1e-9, "velocity limit exceeded: {hi}");
    assert!(lo >= -1e-9, "unexpected reverse motion: {lo}");
    assert_eq!(out.points()[0].velocities[0].si_value(), 0.0);
    let last = out.len() - 1;
    assert_eq!(out.points()[last].positions[0].si_value(), 1.0);
    assert_eq!(out.points()[last].velocities[0].si_value(), 0.0);
}

#[test]
fn test_triangular_duration_matches_formula() {
    let mut out = CuTrajectoryPayload::<1, 256>::new();
    let status = trapezoid(
        &[[rev(0.0)], [rev(0.1)]],
        &rev_limits(1.0, 1.0),
        Time::new::<second>(0.005),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    // Triangular (D < v^2/a): T = 2*sqrt(D/a).
    let expected = 2.0 * (0.1f64).sqrt();
    assert!((out.duration().get::<second>() - expected).abs() < 1e-9);
    let (_, peak) = max_sampled_velocity(&out);
    assert!((peak - (0.1f64).sqrt()).abs() < 0.02);
}

#[test]
fn test_slow_joint_dominates_synchronized_duration() {
    let slow = CuJointTrajectoryLimits::new(
        [
            CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(2.0)),
            CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(0.25)),
        ],
        [rev_acc(2.0), rev_acc(0.5)],
    );
    let mut out = CuTrajectoryPayload::<2, 512>::new();
    let status = trapezoid(
        &[[rev(0.0), rev(0.0)], [rev(0.1), rev(1.0)]],
        &slow,
        Time::new::<second>(0.05),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    // Slow joint trapezoidal: T = 1/0.25 + 0.25/0.5 = 4.5; fast joint ~0.45.
    assert!((out.duration().get::<second>() - 4.5).abs() < 1e-9);
    let last = out.len() - 1;
    assert!((out.points()[last].positions[0].si_value() - 0.1).abs() < 1e-9);
    assert!((out.points()[last].positions[1].si_value() - 1.0).abs() < 1e-9);
}

#[test]
fn test_capacity_exceeded_status() {
    let mut out = CuTrajectoryPayload::<1, 3>::new();
    let status = trapezoid(
        &[[rev(0.0)], [rev(1.0)]],
        &rev_limits(0.5, 1.0),
        Time::new::<second>(0.01),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::CapacityExceeded);
    assert_eq!(out.len(), 3);
}

#[test]
fn test_invalid_limits_rejected() {
    let wps = [[rev(0.0)], [rev(1.0)]];
    let mut out = CuTrajectoryPayload::<1>::new();
    let zero_vel = CuJointTrajectoryLimits::new(
        [CuJointVelocity::Revolute(AngularVelocity::new::<
            radian_per_second,
        >(0.0))],
        [rev_acc(1.0)],
    );
    let status = trapezoid(&wps, &zero_vel, Time::new::<second>(0.01), &mut out).unwrap();
    assert_eq!(status, CuTimingStatus::InvalidInput);
    let neg_acc = rev_limits(1.0, -2.0);
    let status = trapezoid(&wps, &neg_acc, Time::new::<second>(0.01), &mut out).unwrap();
    assert_eq!(status, CuTimingStatus::InvalidInput);
    let status = trapezoid(
        &wps,
        &rev_limits(1.0, 1.0),
        Time::new::<second>(0.0),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::InvalidInput);
}

#[test]
fn test_profile_default_is_trapezoidal() {
    assert_eq!(
        CuTrajectoryProfile::default(),
        CuTrajectoryProfile::Trapezoidal
    );
}

#[test]
fn test_default_profile_matches_legacy_entry_point() {
    let wps = [[rev(0.0)], [rev(0.5)], [rev(1.0)]];
    let limits = rev_limits(0.5, 1.0);
    let dt = Time::new::<second>(0.01);
    let mut legacy = CuTrajectoryPayload::<1, 512>::new();
    let mut profiled = CuTrajectoryPayload::<1, 512>::new();
    let legacy_status = trapezoid(&wps, &limits, dt, &mut legacy).unwrap();
    let profiled_status = with_profile(
        &wps,
        &limits,
        CuTrajectoryProfile::Trapezoidal,
        &CuTimingOverrides::default(),
        dt,
        &mut profiled,
    )
    .unwrap();
    assert_eq!(legacy_status, profiled_status);
    assert_eq!(legacy.points(), profiled.points());
}

#[test]
fn test_cubic_honors_via_velocity() {
    let wps = [[rev(0.0)], [rev(1.0)], [rev(2.0)]];
    let limits = rev_limits(2.0, 5.0);
    let vias = [[zero_vel()], [rev_vel(0.8)], [zero_vel()]];
    let fixed = [Time::new::<second>(1.0), Time::new::<second>(1.0)];
    let timing = CuTimingOverrides {
        segment_durations: Some(fixed.as_slice()),
        waypoint_velocities: Some(vias.as_slice()),
    };
    let mut out = CuTrajectoryPayload::<1, 512>::new();
    let status = with_profile(
        &wps,
        &limits,
        CuTrajectoryProfile::Cubic,
        &timing,
        Time::new::<second>(0.01),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    assert!((out.duration().get::<second>() - 2.0).abs() < 1e-9);
    let mid = out
        .points()
        .iter()
        .find(|p| (p.time_from_start.get::<second>() - 1.0).abs() < 1e-9)
        .expect("resampled interior waypoint");
    assert!((mid.positions[0].si_value() - 1.0).abs() < 1e-9);
    assert!((mid.velocities[0].si_value() - 0.8).abs() < 1e-9);
    assert_eq!(out.points()[0].velocities[0].si_value(), 0.0);
    let last = out.len() - 1;
    assert_eq!(out.points()[last].positions[0].si_value(), 2.0);
    assert_eq!(out.points()[last].velocities[0].si_value(), 0.0);
    assert_strictly_increasing(&out);
}

#[test]
fn test_minimum_jerk_honors_via_and_zero_end_acceleration() {
    let wps = [[rev(0.0)], [rev(1.0)], [rev(2.0)]];
    let limits = rev_limits(2.0, 5.0);
    let vias = [[zero_vel()], [rev_vel(0.8)], [zero_vel()]];
    let fixed = [Time::new::<second>(1.0), Time::new::<second>(1.0)];
    let timing = CuTimingOverrides {
        segment_durations: Some(fixed.as_slice()),
        waypoint_velocities: Some(vias.as_slice()),
    };
    let mut out = CuTrajectoryPayload::<1, 2048>::new();
    let status = with_profile(
        &wps,
        &limits,
        CuTrajectoryProfile::MinimumJerk,
        &timing,
        Time::new::<second>(0.002),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    assert!((out.duration().get::<second>() - 2.0).abs() < 1e-9);
    let mid = out
        .points()
        .iter()
        .find(|p| (p.time_from_start.get::<second>() - 1.0).abs() < 1e-9)
        .expect("resampled interior waypoint");
    assert!((mid.velocities[0].si_value() - 0.8).abs() < 1e-9);
    // Quintic endpoint accelerations are zero; finite differences of the
    // 2 ms resampling only see jerk-bounded growth (~0.04 rad/s^2 here).
    let dt = 0.002;
    let accel_start =
        (out.points()[1].velocities[0].si_value() - out.points()[0].velocities[0].si_value()) / dt;
    assert!(accel_start.abs() < 0.5, "start accel: {accel_start}");
    let last = out.len() - 1;
    let accel_end = (out.points()[last].velocities[0].si_value()
        - out.points()[last - 1].velocities[0].si_value())
        / dt;
    assert!(accel_end.abs() < 0.5, "end accel: {accel_end}");
    assert_strictly_increasing(&out);
}

#[test]
fn test_minimum_jerk_derived_duration_matches_quintic_factors() {
    let wps = [[rev(0.0)], [rev(1.0)]];
    let limits = rev_limits(1.0, 1.0);
    let mut out = CuTrajectoryPayload::<1, 512>::new();
    let status = with_profile(
        &wps,
        &limits,
        CuTrajectoryProfile::MinimumJerk,
        &CuTimingOverrides::default(),
        Time::new::<second>(0.005),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    // Rest-to-rest quintic peaks: |v| = 1.875 D/T, |a| = (10/sqrt(3)) D/T^2.
    let expected = 1.875f64.max((10.0f64 / 3.0f64.sqrt()).sqrt());
    assert!((out.duration().get::<second>() - expected).abs() < 1e-9);
    let (lo, hi) = max_sampled_velocity(&out);
    assert!(hi <= 1.0 + 1e-9, "velocity limit exceeded: {hi}");
    assert!(lo >= -1e-9, "unexpected reverse motion: {lo}");
    assert_strictly_increasing(&out);
}

#[test]
fn test_scurve_respects_velocity_acceleration_and_rest() {
    let wps = [[rev(0.0)], [rev(1.0)]];
    let limits = rev_limits_jerk(0.5, 1.0, 2.0);
    let mut out = CuTrajectoryPayload::<1, 1024>::new();
    let status = with_profile(
        &wps,
        &limits,
        CuTrajectoryProfile::SCurve,
        &CuTimingOverrides::default(),
        Time::new::<second>(0.005),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    // Jerk time 0.5 s, no constant-accel phase, 1 s cruise: T = 3.0.
    assert!((out.duration().get::<second>() - 3.0).abs() < 1e-9);
    let (lo, hi) = max_sampled_velocity(&out);
    assert!(hi <= 0.5 + 1e-9, "velocity limit exceeded: {hi}");
    assert!(lo >= -1e-9, "unexpected reverse motion: {lo}");
    assert_eq!(out.points()[0].velocities[0].si_value(), 0.0);
    let last = out.len() - 1;
    assert_eq!(out.points()[last].positions[0].si_value(), 1.0);
    assert_eq!(out.points()[last].velocities[0].si_value(), 0.0);
    let mut peak_accel: f64 = 0.0;
    let mut i = 1;
    while i + 2 < out.len() {
        let gap = out.points()[i + 1].time_from_start.get::<second>()
            - out.points()[i - 1].time_from_start.get::<second>();
        if (gap - 0.01).abs() < 1e-12 {
            let accel = (out.points()[i + 1].velocities[0].si_value()
                - out.points()[i - 1].velocities[0].si_value())
                / gap;
            peak_accel = peak_accel.max(accel.abs());
        }
        i += 1;
    }
    assert!(
        peak_accel <= 1.0 + 0.05,
        "accel limit exceeded: {peak_accel}"
    );
    assert_strictly_increasing(&out);
}

#[test]
fn test_scurve_infinite_jerk_matches_trapezoidal_timing() {
    let wps = [[rev(0.0)], [rev(1.0)]];
    let limits = rev_limits(0.5, 1.0);
    assert_eq!(limits.max_jerks, None);
    let mut out = CuTrajectoryPayload::<1, 256>::new();
    let status = with_profile(
        &wps,
        &limits,
        CuTrajectoryProfile::SCurve,
        &CuTimingOverrides::default(),
        Time::new::<second>(0.02),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    // Trapezoidal: T = D/v + v/a = 2.0 + 0.5.
    assert!((out.duration().get::<second>() - 2.5).abs() < 1e-9);
    let (_, peak) = max_sampled_velocity(&out);
    assert!(peak <= 0.5 + 1e-9, "velocity limit exceeded: {peak}");
}

#[test]
fn test_scurve_rejects_non_positive_jerk() {
    let wps = [[rev(0.0)], [rev(1.0)]];
    for bad in [0.0, -1.0, f64::NAN, f64::NEG_INFINITY] {
        let limits = rev_limits_jerk(0.5, 1.0, bad);
        let mut out = CuTrajectoryPayload::<1>::new();
        let status = with_profile(
            &wps,
            &limits,
            CuTrajectoryProfile::SCurve,
            &CuTimingOverrides::default(),
            Time::new::<second>(0.01),
            &mut out,
        )
        .unwrap();
        assert_eq!(status, CuTimingStatus::InvalidInput, "jerk: {bad}");
    }
}

#[test]
fn test_rest_only_profiles_reject_nonzero_via() {
    let wps = [[rev(0.0)], [rev(1.0)]];
    let limits = rev_limits(1.0, 1.0);
    let vias = [[zero_vel()], [rev_vel(0.5)]];
    let timing = CuTimingOverrides {
        segment_durations: None,
        waypoint_velocities: Some(vias.as_slice()),
    };
    for profile in [
        CuTrajectoryProfile::Trapezoidal,
        CuTrajectoryProfile::SCurve,
    ] {
        let mut out = CuTrajectoryPayload::<1>::new();
        let status = with_profile(
            &wps,
            &limits,
            profile,
            &timing,
            Time::new::<second>(0.01),
            &mut out,
        )
        .unwrap();
        assert_eq!(status, CuTimingStatus::InvalidInput);
    }
}

#[test]
fn test_timing_shape_violations_rejected() {
    let wps = [[rev(0.0)], [rev(1.0)], [rev(2.0)]];
    let limits = rev_limits(1.0, 1.0);
    let dt = Time::new::<second>(0.01);
    // One duration for two segments.
    let one = [Time::new::<second>(1.0)];
    let short_timing = CuTimingOverrides {
        segment_durations: Some(one.as_slice()),
        waypoint_velocities: None,
    };
    // Via count must match waypoint count.
    let vias = [[zero_vel()], [zero_vel()]];
    let via_timing = CuTimingOverrides {
        segment_durations: None,
        waypoint_velocities: Some(vias.as_slice()),
    };
    // Fixed durations below the trapezoidal minimum (2.0 s here) ...
    let short = [Time::new::<second>(0.5), Time::new::<second>(0.5)];
    let fast_timing = CuTimingOverrides {
        segment_durations: Some(short.as_slice()),
        waypoint_velocities: None,
    };
    // ... and non-positive fixed durations.
    let zero = [Time::new::<second>(0.0), Time::new::<second>(1.0)];
    let zero_timing = CuTimingOverrides {
        segment_durations: Some(zero.as_slice()),
        waypoint_velocities: None,
    };
    for timing in [short_timing, via_timing, fast_timing, zero_timing] {
        let mut out = CuTrajectoryPayload::<1>::new();
        let status = with_profile(
            &wps,
            &limits,
            CuTrajectoryProfile::Trapezoidal,
            &timing,
            dt,
            &mut out,
        )
        .unwrap();
        assert_eq!(status, CuTimingStatus::InvalidInput);
    }
}

#[test]
fn test_fixed_durations_produce_exact_total() {
    let wps = [[rev(0.0)], [rev(1.0)], [rev(1.5)]];
    let limits = rev_limits(3.0, 5.0);
    let fixed = [Time::new::<second>(0.7), Time::new::<second>(1.3)];
    let timing = CuTimingOverrides {
        segment_durations: Some(fixed.as_slice()),
        waypoint_velocities: None,
    };
    for profile in [CuTrajectoryProfile::Cubic, CuTrajectoryProfile::MinimumJerk] {
        let mut out = CuTrajectoryPayload::<1, 512>::new();
        let status = with_profile(
            &wps,
            &limits,
            profile,
            &timing,
            Time::new::<second>(0.01),
            &mut out,
        )
        .unwrap();
        assert_eq!(status, CuTimingStatus::Success);
        assert!((out.duration().get::<second>() - 2.0).abs() < 1e-9);
        let last = out.len() - 1;
        assert_eq!(out.points()[last].positions[0].si_value(), 1.5);
        assert_eq!(out.points()[last].velocities[0].si_value(), 0.0);
        assert_strictly_increasing(&out);
    }
}

#[test]
fn test_cubic_long_segment_stretched_to_velocity_limit() {
    let wps = [[rev(0.0)], [rev(1.0)]];
    let limits = rev_limits(0.5, 5.0);
    let mut out = CuTrajectoryPayload::<1, 512>::new();
    // The trapezoidal minimum (2.1 s) would peak at 1.5 / 2.1 = 0.71
    // rad/s; the cubic duration is stretched to 1.5 * 1.0 / 0.5 = 3 s.
    let status = with_profile(
        &wps,
        &limits,
        CuTrajectoryProfile::Cubic,
        &CuTimingOverrides::default(),
        Time::new::<second>(0.01),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::Success);
    let last = out.points().last().unwrap();
    assert!((last.time_from_start.get::<second>() - 3.0).abs() < 1e-12);
    assert!((last.positions[0].si_value() - 1.0).abs() < 1e-12);
    for p in out.points() {
        assert!(p.velocities[0].si_value().abs() <= 0.5 + 1e-9);
    }
}

#[test]
fn test_cubic_velocity_violation_rejected() {
    let wps = [[rev(0.0)], [rev(1.0)]];
    let limits = rev_limits(0.5, 5.0);
    let mut out = CuTrajectoryPayload::<1, 512>::new();
    // A fixed 2.1 s segment peaks at 1.5 / 2.1 = 0.71 rad/s, above the
    // 0.5 rad/s limit.
    let durations = [Time::new::<second>(2.1)];
    let status = with_profile(
        &wps,
        &limits,
        CuTrajectoryProfile::Cubic,
        &CuTimingOverrides {
            segment_durations: Some(&durations),
            ..Default::default()
        },
        Time::new::<second>(0.01),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::InvalidInput);
    assert!(out.is_empty());
}

#[test]
fn test_parameterize_tags_cubic_interpolation() {
    let mut out = CuTrajectoryPayload::<1, 512>::new();
    trapezoid(
        &[[rev(0.0)], [rev(1.0)]],
        &rev_limits(0.5, 1.0),
        Time::new::<second>(0.02),
        &mut out,
    )
    .unwrap();
    assert_eq!(out.interpolation, CuTrajectoryInterpolation::Cubic);
}

#[test]
fn test_params_validate() {
    assert!(CuTimingParams::<1>::default().validate().is_err());
    let mut params = CuTimingParams {
        limits: rev_limits(0.5, 1.0),
        ..Default::default()
    };
    assert!(params.validate().is_ok());
    assert_eq!(params.sample_period.get::<second>(), 0.02);
    params.sample_period = Time::new::<second>(0.0);
    assert!(params.validate().is_err());
    params.sample_period = Time::new::<second>(0.01);
    params.limits = rev_limits_jerk(0.5, 1.0, -1.0);
    assert!(params.validate().is_err());
    params.limits = rev_limits(0.5, 1.0);
    params.limits.max_accelerations = [CuJointAcceleration::Fixed];
    assert!(params.validate().is_err());
}

#[cfg(feature = "std")]
#[test]
fn test_params_from_ron() {
    let parse = |text: &str| {
        let cfg: ComponentConfig =
            ron::from_str(&format!("#![enable(unwrap_newtypes)] {text}")).unwrap();
        cfg.deserialize_into::<CuTimingParams<1>>()
    };
    let params = parse(
        r#"{"limits": {"max_velocities": [{"revolute": 0.5}], "max_accelerations": [{"revolute": 1.0}]}}"#,
    )
    .unwrap();
    assert_eq!(params.limits, rev_limits(0.5, 1.0));
    assert_eq!(params.profile, CuTrajectoryProfile::Trapezoidal);
    assert_eq!(params.sample_period.get::<second>(), 0.02);
    let params = parse(
        r#"{"limits": {"max_velocities": [{"revolute": 0.5}], "max_accelerations": [{"revolute": 1.0}],
            "max_jerks": [{"revolute": 2.0}]}, "profile": "s_curve", "sample_period": 0.01}"#,
    )
    .unwrap();
    assert_eq!(params.limits, rev_limits_jerk(0.5, 1.0, 2.0));
    assert_eq!(params.profile, CuTrajectoryProfile::SCurve);
    assert_eq!(params.sample_period.get::<second>(), 0.01);
    assert!(
        parse(
            r#"{"limits": {"max_velocities": [{"revolute": 0.5}], "max_accelerations": [{"revolute": 1.0}]},
            "sample_period_s": 0.01}"#
        )
        .is_err()
    );
    assert!(parse(r#"{"profile": "cubic"}"#).is_err());
}

fn pris(q: f64) -> CuJointPosition {
    CuJointPosition::Prismatic(cu29::units::si::f64::Length::new::<
        cu29::units::si::length::meter,
    >(q))
}

fn pris_vel(v: f64) -> CuJointVelocity {
    CuJointVelocity::from_coordinate(pris(0.0), v)
}

fn pris_acc(a: f64) -> CuJointAcceleration {
    CuJointAcceleration::from_coordinate(pris(0.0), a)
}

fn pris_jerk(j: f64) -> CuJointJerk {
    CuJointJerk::from_coordinate(pris(0.0), j)
}

fn rev_jerk(j: f64) -> CuJointJerk {
    CuJointJerk::from_coordinate(rev(0.0), j)
}

fn reference_trapezoid_eval(offset: f64, distance: f64, max_vel: f64, max_acc: f64) -> (f64, f64) {
    if distance <= 0.0 || offset <= 0.0 {
        return (0.0, 0.0);
    }
    let accel_time = max_vel / max_acc;
    if distance >= max_vel * accel_time {
        let cruise = distance / max_vel - accel_time;
        let total = distance / max_vel + accel_time;
        let accel_distance = 0.5 * max_vel * accel_time;
        if offset < accel_time {
            (0.5 * max_acc * offset * offset, max_acc * offset)
        } else if offset < accel_time + cruise {
            (accel_distance + max_vel * (offset - accel_time), max_vel)
        } else if offset < total {
            let remaining = total - offset;
            (
                distance - 0.5 * max_acc * remaining * remaining,
                max_acc * remaining,
            )
        } else {
            (distance, 0.0)
        }
    } else {
        let half = libm::sqrt(distance / max_acc);
        let total = 2.0 * half;
        if offset < half {
            (0.5 * max_acc * offset * offset, max_acc * offset)
        } else if offset < total {
            let remaining = total - offset;
            (
                distance - 0.5 * max_acc * remaining * remaining,
                max_acc * remaining,
            )
        } else {
            (distance, 0.0)
        }
    }
}

fn reference_scurve_eval(
    offset: f64,
    distance: f64,
    max_vel: f64,
    max_acc: f64,
    max_jerk: f64,
) -> (f64, f64) {
    if distance <= 0.0 || offset <= 0.0 {
        return (0.0, 0.0);
    }
    let (jerk_time, accel_time, cruise_time) = scurve_shape(distance, max_vel, max_acc, max_jerk);
    let total = 4.0 * jerk_time + 2.0 * accel_time + cruise_time;
    if offset >= total {
        return (distance, 0.0);
    }
    let mut remaining = offset;
    let mut position = 0.0;
    let mut velocity = 0.0;
    let mut acceleration = 0.0;
    let mut phase = 0;
    while phase < 7 {
        let (jerk, duration) = match phase {
            0 => (max_jerk, jerk_time),
            1 => (0.0, accel_time),
            2 => (-max_jerk, jerk_time),
            3 => (0.0, cruise_time),
            4 => (-max_jerk, jerk_time),
            5 => (0.0, accel_time),
            _ => (max_jerk, jerk_time),
        };
        let step = if remaining < duration {
            remaining
        } else {
            duration
        };
        position +=
            velocity * step + 0.5 * acceleration * step * step + jerk * step * step * step / 6.0;
        velocity += acceleration * step + 0.5 * jerk * step * step;
        acceleration += jerk * step;
        remaining -= step;
        if remaining <= 0.0 {
            break;
        }
        phase += 1;
    }
    (position, velocity)
}

fn reference_eval_at<const N: usize>(
    t: f64,
    waypoints: &[[CuJointPosition; N]],
    limits: &CuJointTrajectoryLimits<N>,
    profile: CuTrajectoryProfile,
    timing: &CuTimingOverrides<'_, N>,
    all_zero_via: bool,
) -> ([CuJointPosition; N], [CuJointVelocity; N]) {
    let mut seg = 0;
    let mut seg_start = 0.0;
    while seg + 2 < waypoints.len() {
        let duration = match timing.segment_durations {
            Some(fixed) => fixed[seg].get::<second>(),
            None => segment_minimum(
                &waypoints[seg],
                &waypoints[seg + 1],
                limits,
                profile,
                all_zero_via,
            ),
        };
        if t < seg_start + duration {
            break;
        }
        seg_start += duration;
        seg += 1;
    }
    let seg_duration = match timing.segment_durations {
        Some(fixed) => fixed[seg].get::<second>(),
        None => segment_minimum(
            &waypoints[seg],
            &waypoints[seg + 1],
            limits,
            profile,
            all_zero_via,
        ),
    };
    let from = waypoints[seg];
    let to = waypoints[seg + 1];
    let start_vel = waypoint_velocity(timing, seg, from);
    let end_vel = waypoint_velocity(timing, seg + 1, to);
    let tau = (t - seg_start).clamp(0.0, seg_duration);
    let mut positions = [CuJointPosition::Fixed; N];
    let mut velocities = [CuJointVelocity::Fixed; N];
    let mut j = 0;
    while j < N {
        let start = from[j].si_value();
        let displacement = to[j].si_value() - start;
        let distance = displacement.abs();
        let max_vel = limits.max_velocities[j].si_value();
        let max_acc = limits.acc(j);
        let max_jerk = limits.jerk(j);
        match profile {
            CuTrajectoryProfile::Trapezoidal | CuTrajectoryProfile::SCurve => {
                let sign = if displacement >= 0.0 { 1.0 } else { -1.0 };
                let jerk_limited = profile == CuTrajectoryProfile::SCurve;
                let own = if jerk_limited {
                    scurve_joint_duration(distance, max_vel, max_acc, max_jerk)
                } else {
                    joint_profile_duration(distance, max_vel, max_acc)
                };
                let (offset, vel) = if seg_duration <= 0.0 || own <= 0.0 {
                    (0.0, 0.0)
                } else {
                    let scale = own / seg_duration;
                    let (off, v) = if jerk_limited && max_jerk.is_finite() {
                        reference_scurve_eval(tau * scale, distance, max_vel, max_acc, max_jerk)
                    } else {
                        reference_trapezoid_eval(tau * scale, distance, max_vel, max_acc)
                    };
                    (off, v * scale)
                };
                positions[j] = from[j].with_si_value(start + sign * offset);
                velocities[j] = CuJointVelocity::from_coordinate(from[j], sign * vel);
            }
            CuTrajectoryProfile::MinimumJerk | CuTrajectoryProfile::Cubic => {
                let u = if seg_duration > 0.0 {
                    (tau / seg_duration).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let (position, vel) = if profile == CuTrajectoryProfile::MinimumJerk {
                    quintic_eval(
                        u,
                        start,
                        start + displacement,
                        start_vel[j].si_value(),
                        end_vel[j].si_value(),
                        seg_duration,
                    )
                } else {
                    cubic_eval(
                        u,
                        start,
                        start + displacement,
                        start_vel[j].si_value(),
                        end_vel[j].si_value(),
                        seg_duration,
                    )
                };
                positions[j] = from[j].with_si_value(position);
                velocities[j] = CuJointVelocity::from_coordinate(from[j], vel);
            }
        }
        j += 1;
    }
    (positions, velocities)
}

fn assert_matches_reference<const N: usize, const M: usize>(
    waypoints: &[[CuJointPosition; N]],
    limits: &CuJointTrajectoryLimits<N>,
    profile: CuTrajectoryProfile,
    overrides: &CuTimingOverrides<'_, N>,
    sample_period: Time,
    out: &mut CuTrajectoryPayload<N, M>,
) {
    let status = with_profile(waypoints, limits, profile, overrides, sample_period, out).unwrap();
    assert_eq!(status, CuTimingStatus::Success, "{profile:?}");
    assert!(out.len() >= 2, "{profile:?}");
    let all_zero_via = !vias_nonzero(overrides);
    let pts = out.points();
    let mut i = 1;
    while i < pts.len() {
        assert!(
            pts[i].time_from_start > pts[i - 1].time_from_start,
            "{profile:?}: non-increasing time at {i}"
        );
        i += 1;
    }
    let mut k = 1;
    while k + 1 < pts.len() {
        let t = pts[k].time_from_start.get::<second>();
        let (exp_pos, exp_vel) =
            reference_eval_at(t, waypoints, limits, profile, overrides, all_zero_via);
        let mut j = 0;
        while j < N {
            assert_eq!(
                core::mem::discriminant(&pts[k].positions[j]),
                core::mem::discriminant(&exp_pos[j]),
                "{profile:?}: position kind mismatch at knot {k} joint {j}"
            );
            assert_eq!(
                core::mem::discriminant(&pts[k].velocities[j]),
                core::mem::discriminant(&exp_vel[j]),
                "{profile:?}: velocity kind mismatch at knot {k} joint {j}"
            );
            let dp = (pts[k].positions[j].si_value() - exp_pos[j].si_value()).abs();
            let dv = (pts[k].velocities[j].si_value() - exp_vel[j].si_value()).abs();
            assert!(
                dp <= 1e-12,
                "{profile:?}: position drift {dp} at knot {k} joint {j} (t={t})"
            );
            assert!(
                dv <= 1e-12,
                "{profile:?}: velocity drift {dv} at knot {k} joint {j} (t={t})"
            );
            j += 1;
        }
        k += 1;
    }
}

#[test]
fn test_cursor_matches_reference_all_profiles_multi_segment() {
    // Exercises all 4 S-curve regimes (cruise + const-accel, accel-limited
    // no cruise, jerk-only short move, vel-limited no const-accel) as well
    // as trapezoidal/triangular legs, reversals, and stationary joints.
    let waypoints = [
        [rev(0.0), rev(0.0), rev(0.5), rev(0.0)],
        [rev(3.0), rev(-0.4), rev(0.5), rev(0.02)],
        [rev(2.95), rev(0.8), rev(-0.2), rev(1.5)],
        [rev(0.2), rev(0.8), rev(0.1), rev(1.48)],
        [rev(-1.0), rev(-0.5), rev(0.9), rev(0.0)],
    ];
    let limits = CuJointTrajectoryLimits::new(
        [rev_vel(1.0), rev_vel(0.8), rev_vel(1.2), rev_vel(0.6)],
        [rev_acc(2.0), rev_acc(3.0), rev_acc(2.5), rev_acc(4.0)],
    )
    .with_jerks([
        rev_jerk(10.0),
        rev_jerk(2.0), // accel_full < 0: vel-limited without const-accel
        rev_jerk(8.0),
        rev_jerk(12.0),
    ]);
    let dt = Time::new::<second>(0.05);
    let mut out = CuTrajectoryPayload::<4, 512>::new();
    for profile in [
        CuTrajectoryProfile::Trapezoidal,
        CuTrajectoryProfile::SCurve,
        CuTrajectoryProfile::MinimumJerk,
        CuTrajectoryProfile::Cubic,
    ] {
        assert_matches_reference(
            &waypoints,
            &limits,
            profile,
            &CuTimingOverrides::default(),
            dt,
            &mut out,
        );
        let last = out.len() - 1;
        assert_eq!(out.points()[0].positions, waypoints[0]);
        assert_eq!(out.points()[last].positions, waypoints[4]);
    }
}

#[test]
fn test_zero_displacement_and_short_segments_all_profiles() {
    // Leading zero segment, consecutive middle zero segments, a tiny
    // segment shorter than sample_period, and a trailing zero segment.
    let waypoints = [
        [rev(0.0), rev(1.0)],
        [rev(0.0), rev(1.0)],    // leading zero-duration
        [rev(1.0), rev(0.2)],    // normal move
        [rev(1.0), rev(0.2)],    // middle zero-duration #1
        [rev(1.0), rev(0.2)],    // middle zero-duration #2
        [rev(1.0001), rev(0.2)], // shorter than dt = 0.05 s
        [rev(0.3), rev(-0.6)],   // normal move
        [rev(0.3), rev(-0.6)],   // trailing zero-duration
    ];
    let limits =
        CuJointTrajectoryLimits::new([rev_vel(1.0), rev_vel(1.0)], [rev_acc(2.0), rev_acc(2.0)])
            .with_jerks([rev_jerk(10.0), rev_jerk(10.0)]);
    let dt = Time::new::<second>(0.05);
    let mut out = CuTrajectoryPayload::<2, 256>::new();
    for profile in [
        CuTrajectoryProfile::Trapezoidal,
        CuTrajectoryProfile::SCurve,
        CuTrajectoryProfile::MinimumJerk,
        CuTrajectoryProfile::Cubic,
    ] {
        assert_matches_reference(
            &waypoints,
            &limits,
            profile,
            &CuTimingOverrides::default(),
            dt,
            &mut out,
        );
    }

    // All-zero-displacement path collapses to a single point for all profiles.
    let stationary = [
        [rev(0.5), rev(-0.2)],
        [rev(0.5), rev(-0.2)],
        [rev(0.5), rev(-0.2)],
    ];
    let mut single = CuTrajectoryPayload::<2, 16>::new();
    for profile in [
        CuTrajectoryProfile::Trapezoidal,
        CuTrajectoryProfile::SCurve,
        CuTrajectoryProfile::MinimumJerk,
        CuTrajectoryProfile::Cubic,
    ] {
        let status = with_profile(
            &stationary,
            &limits,
            profile,
            &CuTimingOverrides::default(),
            dt,
            &mut single,
        )
        .unwrap();
        assert_eq!(status, CuTimingStatus::Success);
        assert_eq!(single.len(), 1);
        assert_eq!(single.points()[0].positions, stationary[0]);
    }
}

#[test]
fn test_fixed_durations_all_profiles_match_reference() {
    let waypoints = [
        [rev(0.0), rev(0.0)],
        [rev(0.5), rev(-0.3)],
        [rev(0.5), rev(-0.3)], // zero displacement with positive fixed duration
        [rev(1.2), rev(0.4)],
    ];
    let limits =
        CuJointTrajectoryLimits::new([rev_vel(1.0), rev_vel(1.0)], [rev_acc(2.0), rev_acc(2.0)])
            .with_jerks([rev_jerk(10.0), rev_jerk(10.0)]);
    // Include an exact sample-boundary alignment (dt = 0.05 divides 2.0, 0.25, 2.5).
    let fixed = [
        Time::new::<second>(2.0),
        Time::new::<second>(0.25),
        Time::new::<second>(2.5),
    ];
    let overrides = CuTimingOverrides {
        segment_durations: Some(&fixed),
        waypoint_velocities: None,
    };
    let dt = Time::new::<second>(0.05);
    let mut out = CuTrajectoryPayload::<2, 256>::new();
    for profile in [
        CuTrajectoryProfile::Trapezoidal,
        CuTrajectoryProfile::SCurve,
        CuTrajectoryProfile::MinimumJerk,
        CuTrajectoryProfile::Cubic,
    ] {
        assert_matches_reference(&waypoints, &limits, profile, &overrides, dt, &mut out);
        assert!((out.duration().get::<second>() - 4.75).abs() < 1e-12);
    }
}

#[test]
fn test_nonzero_via_velocities_match_reference() {
    let waypoints = [
        [rev(0.0), rev(0.0), rev(1.0)],
        [rev(1.0), rev(-0.6), rev(0.5)],
        [rev(2.2), rev(-0.2), rev(-0.3)],
        [rev(1.8), rev(0.4), rev(0.0)],
    ];
    let vias = [
        [rev_vel(0.1), rev_vel(-0.1), rev_vel(0.0)],
        [rev_vel(0.6), rev_vel(-0.2), rev_vel(-0.4)],
        [rev_vel(0.2), rev_vel(0.3), rev_vel(-0.1)],
        [zero_vel(), zero_vel(), zero_vel()],
    ];
    let limits = CuJointTrajectoryLimits::new(
        [rev_vel(2.0), rev_vel(2.0), rev_vel(2.0)],
        [rev_acc(4.0), rev_acc(4.0), rev_acc(4.0)],
    );
    let fixed = [
        Time::new::<second>(1.5),
        Time::new::<second>(1.8),
        Time::new::<second>(1.2),
    ];
    let dt = Time::new::<second>(0.02);
    let mut out = CuTrajectoryPayload::<3, 512>::new();
    for durations in [None, Some(fixed.as_slice())] {
        let overrides = CuTimingOverrides {
            segment_durations: durations,
            waypoint_velocities: Some(&vias),
        };
        for profile in [CuTrajectoryProfile::MinimumJerk, CuTrajectoryProfile::Cubic] {
            assert_matches_reference(&waypoints, &limits, profile, &overrides, dt, &mut out);
        }
    }
}

#[test]
fn test_mixed_joint_kinds_all_profiles_match_reference() {
    let waypoints = [
        [rev(0.0), pris(0.0), CuJointPosition::Fixed],
        [rev(0.8), pris(0.3), CuJointPosition::Fixed],
        [rev(0.8), pris(0.3), CuJointPosition::Fixed],
        [rev(-0.4), pris(0.05), CuJointPosition::Fixed],
    ];
    let limits = CuJointTrajectoryLimits::new(
        [rev_vel(0.8), pris_vel(0.25), CuJointVelocity::Fixed],
        [rev_acc(1.5), pris_acc(0.6), CuJointAcceleration::Fixed],
    )
    .with_jerks([rev_jerk(6.0), pris_jerk(3.0), CuJointJerk::Fixed]);
    let dt = Time::new::<second>(0.02);
    let mut out = CuTrajectoryPayload::<3, 512>::new();
    for profile in [
        CuTrajectoryProfile::Trapezoidal,
        CuTrajectoryProfile::SCurve,
        CuTrajectoryProfile::MinimumJerk,
        CuTrajectoryProfile::Cubic,
    ] {
        assert_matches_reference(
            &waypoints,
            &limits,
            profile,
            &CuTimingOverrides::default(),
            dt,
            &mut out,
        );
        for p in out.points() {
            assert_eq!(p.positions[2], CuJointPosition::Fixed);
            assert_eq!(p.velocities[2], CuJointVelocity::Fixed);
            assert_eq!(p.accelerations[2], CuJointAcceleration::Fixed);
        }
    }
}

#[test]
fn test_scurve_infinite_and_mixed_jerks_match_reference() {
    let waypoints = [
        [rev(0.0), pris(0.0), CuJointPosition::Fixed],
        [rev(1.2), pris(0.4), CuJointPosition::Fixed],
        [rev(0.2), pris(0.1), CuJointPosition::Fixed],
    ];
    let dt = Time::new::<second>(0.02);

    // Mixed finite + infinite jerk + fixed joint.
    let mixed_limits = CuJointTrajectoryLimits::new(
        [rev_vel(0.8), pris_vel(0.3), CuJointVelocity::Fixed],
        [rev_acc(1.6), pris_acc(0.8), CuJointAcceleration::Fixed],
    )
    .with_jerks([rev_jerk(5.0), pris_jerk(f64::INFINITY), CuJointJerk::Fixed]);
    let fixed = [Time::new::<second>(3.0), Time::new::<second>(2.5)];
    let mut out = CuTrajectoryPayload::<3, 512>::new();
    for durations in [None, Some(fixed.as_slice())] {
        let overrides = CuTimingOverrides {
            segment_durations: durations,
            waypoint_velocities: None,
        };
        assert_matches_reference(
            &waypoints,
            &mixed_limits,
            CuTrajectoryProfile::SCurve,
            &overrides,
            dt,
            &mut out,
        );
    }

    // `max_jerks: None` on SCurve must match Trapezoidal point-for-point.
    let unbounded_limits = CuJointTrajectoryLimits::new(
        [rev_vel(0.8), pris_vel(0.3), CuJointVelocity::Fixed],
        [rev_acc(1.6), pris_acc(0.8), CuJointAcceleration::Fixed],
    );
    let mut scurve_out = CuTrajectoryPayload::<3, 512>::new();
    assert_matches_reference(
        &waypoints,
        &unbounded_limits,
        CuTrajectoryProfile::SCurve,
        &CuTimingOverrides::default(),
        dt,
        &mut scurve_out,
    );
    let mut trap_out = CuTrajectoryPayload::<3, 512>::new();
    assert_matches_reference(
        &waypoints,
        &unbounded_limits,
        CuTrajectoryProfile::Trapezoidal,
        &CuTimingOverrides::default(),
        dt,
        &mut trap_out,
    );
    assert_eq!(scurve_out.points(), trap_out.points());
}
