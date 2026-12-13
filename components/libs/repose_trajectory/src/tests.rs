//! Unit tests for [`CuTrajectoryPayload`] and its interpolation samplers.

use crate::CuJointTrajectoryLimits;
use crate::CuTrajectoryInterpolation;
use crate::CuTrajectoryPayload;
use crate::CuTrajectoryPoint;
use crate::quintic;
use crate::sample::segment_index;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_acceleration::radian_per_second_squared;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::AngularAcceleration;
use cu29::units::si::f64::AngularVelocity;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use cu29::units::si::velocity::meter_per_second;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

fn point(t: f64, q: f64, v: f64) -> CuTrajectoryPoint<1> {
    CuTrajectoryPoint {
        time_from_start: Time::new::<second>(t),
        positions: [CuJointPosition::Revolute(
            cu29::units::si::f64::Angle::new::<radian>(q),
        )],
        velocities: [CuJointVelocity::Revolute(AngularVelocity::new::<
            radian_per_second,
        >(v))],
        ..Default::default()
    }
}

fn two_point_traj() -> CuTrajectoryPayload<1> {
    let mut traj = CuTrajectoryPayload::new();
    traj.push(point(0.0, 0.0, 0.0)).unwrap();
    traj.push(point(2.0, 2.0, 4.0)).unwrap();
    traj
}

#[test]
fn test_push_duration_and_points() {
    let traj = two_point_traj();
    assert_eq!(traj.len(), 2);
    assert!(!traj.is_empty());
    assert_eq!(traj.duration().get::<second>(), 2.0);
    assert_eq!(traj.points().len(), 2);
}

#[test]
fn test_push_rejects_full_and_non_monotonic() {
    let mut traj = CuTrajectoryPayload::<1, 2>::new();
    traj.push(point(0.0, 0.0, 0.0)).unwrap();
    traj.push(point(1.0, 1.0, 1.0)).unwrap();
    assert!(traj.push(point(2.0, 2.0, 2.0)).is_err());
    let mut traj = CuTrajectoryPayload::<1>::new();
    traj.push(point(1.0, 0.0, 0.0)).unwrap();
    assert!(traj.push(point(1.0, 1.0, 1.0)).is_err());
    assert!(traj.push(point(0.5, 1.0, 1.0)).is_err());
    assert_eq!(traj.len(), 1);
    traj.clear();
    assert!(traj.is_empty());
    assert_eq!(traj.duration().get::<second>(), 0.0);
}

#[test]
fn test_sample_endpoints_midpoint_and_clamping() {
    let traj = two_point_traj();
    let mut q = [CuJointPosition::default(); 1];
    let mut qd = [CuJointVelocity::default(); 1];
    traj.sample(Time::new::<second>(0.0), &mut q, &mut qd)
        .unwrap();
    assert_eq!(q[0].si_value(), 0.0);
    traj.sample(Time::new::<second>(1.0), &mut q, &mut qd)
        .unwrap();
    assert!((q[0].si_value() - 1.0).abs() < 1e-12);
    assert!((qd[0].si_value() - 2.0).abs() < 1e-12);
    traj.sample(Time::new::<second>(2.0), &mut q, &mut qd)
        .unwrap();
    assert_eq!(q[0].si_value(), 2.0);
    traj.sample(Time::new::<second>(-5.0), &mut q, &mut qd)
        .unwrap();
    assert_eq!(q[0].si_value(), 0.0);
    traj.sample(Time::new::<second>(99.0), &mut q, &mut qd)
        .unwrap();
    assert_eq!(q[0].si_value(), 2.0);
    assert_eq!(qd[0].si_value(), 4.0);
}

#[test]
fn test_sample_empty_errors() {
    let traj = CuTrajectoryPayload::<1>::new();
    let mut q = [CuJointPosition::default(); 1];
    let mut qd = [CuJointVelocity::default(); 1];
    assert!(
        traj.sample(Time::new::<second>(0.0), &mut q, &mut qd)
            .is_err()
    );
}

#[test]
fn test_sample_dispatches_on_payload_interpolation() {
    let mut traj = two_point_traj();
    let mut q = [CuJointPosition::default(); 1];
    let mut qd = [CuJointVelocity::default(); 1];
    let mut q2 = q;
    let mut qd2 = qd;
    let t = Time::new::<second>(1.0);
    for interpolation in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        traj.interpolation = interpolation;
        traj.sample(t, &mut q, &mut qd).unwrap();
        match interpolation {
            CuTrajectoryInterpolation::Linear => traj.sample_linear(t, &mut q2, &mut qd2),
            CuTrajectoryInterpolation::Cubic => traj.sample_cubic(t, &mut q2, &mut qd2),
            CuTrajectoryInterpolation::Quintic => traj.sample_quintic(t, &mut q2, &mut qd2),
        }
        .unwrap();
        assert_eq!((q, qd), (q2, qd2), "{interpolation:?}");
    }
}

#[test]
fn test_bincode_round_trip_keeps_interpolation() {
    let mut traj = CuTrajectoryPayload::<1, 4>::new();
    traj.push(point(0.0, 0.0, 0.0)).unwrap();
    traj.push(point(1.0, 1.0, 0.0)).unwrap();
    traj.interpolation = CuTrajectoryInterpolation::Quintic;
    let mut bytes = [0u8; 1024];
    let len = bincode::encode_into_slice(&traj, &mut bytes, bincode::config::standard()).unwrap();
    let (decoded, _): (CuTrajectoryPayload<1, 4>, usize) =
        bincode::decode_from_slice(&bytes[..len], bincode::config::standard()).unwrap();
    assert_eq!(decoded, traj);
}

#[test]
fn test_stretch_time_scales_and_limit_ratio_drops() {
    let mut traj = CuTrajectoryPayload::<1, 4>::new();
    traj.push(point(0.0, 0.0, 0.0)).unwrap();
    traj.push(point(1.0, 1.0, 0.0)).unwrap();
    let limits = CuJointTrajectoryLimits::new(
        [CuJointVelocity::Revolute(AngularVelocity::new::<
            radian_per_second,
        >(1.0))],
        [CuJointAcceleration::from_coordinate(
            traj.points()[0].positions[0],
            10.0,
        )],
    );
    let before = traj.quintic_limit_ratio(&limits).unwrap();
    traj.stretch_time(2.0).unwrap();
    assert_eq!(traj.duration().get::<second>(), 2.0);
    let after = traj.quintic_limit_ratio(&limits).unwrap();
    assert!(after < before);
    assert!(traj.stretch_time(0.0).is_err());
}

fn mixed_point(t: f64, q: [f64; 2], v: [f64; 2], a: [f64; 2]) -> CuTrajectoryPoint<2> {
    use cu29::units::si::acceleration::meter_per_second_squared;
    use cu29::units::si::angular_acceleration::radian_per_second_squared;
    use cu29::units::si::f64::{Acceleration, AngularAcceleration, Length, Velocity};
    use cu29::units::si::length::meter;
    CuTrajectoryPoint {
        time_from_start: Time::new::<second>(t),
        positions: [
            CuJointPosition::Revolute(cu29::units::si::f64::Angle::new::<radian>(q[0])),
            CuJointPosition::Prismatic(Length::new::<meter>(q[1])),
        ],
        velocities: [
            CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(v[0])),
            CuJointVelocity::Prismatic(Velocity::new::<meter_per_second>(v[1])),
        ],
        accelerations: [
            CuJointAcceleration::Revolute(AngularAcceleration::new::<radian_per_second_squared>(
                a[0],
            )),
            CuJointAcceleration::Prismatic(Acceleration::new::<meter_per_second_squared>(a[1])),
        ],
    }
}

fn three_knot_traj() -> CuTrajectoryPayload<2> {
    let mut traj = CuTrajectoryPayload::new();
    traj.push(mixed_point(0.0, [0.0, 0.1], [0.0, 0.0], [0.0, 0.0]))
        .unwrap();
    traj.push(mixed_point(1.0, [0.5, 0.3], [1.2, -0.4], [2.0, 0.7]))
        .unwrap();
    traj.push(mixed_point(2.5, [0.9, -0.2], [0.0, 0.0], [-1.0, 0.0]))
        .unwrap();
    traj
}

fn sample_all(
    traj: &CuTrajectoryPayload<2>,
    kind: CuTrajectoryInterpolation,
    t: f64,
) -> (
    [CuJointPosition; 2],
    [CuJointVelocity; 2],
    [CuJointAcceleration; 2],
) {
    let mut q = [CuJointPosition::default(); 2];
    let mut v = [CuJointVelocity::default(); 2];
    let mut a = [CuJointAcceleration::default(); 2];
    traj.sample_with_acceleration(kind, Time::new::<second>(t), &mut q, &mut v, &mut a)
        .unwrap();
    (q, v, a)
}

/// The reported acceleration is the derivative of the reported velocity
/// (and, for the smooth kinds, the second derivative of position),
/// checked here against high-resolution central differences.
#[test]
fn acceleration_matches_finite_difference_of_velocity_for_each_kind() {
    let traj = three_knot_traj();
    let h = 1e-6;
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        let mut checked = 0;
        let mut t: f64 = 0.013;
        while t < 2.5 {
            // Stay clear of the knots, where one-sided values differ.
            if (t - 1.0).abs() > 1e-3 && (t - 2.5).abs() > 1e-3 {
                let (_, _, acc) = sample_all(&traj, kind, t);
                let (q_hi, v_hi, _) = sample_all(&traj, kind, t + h);
                let (q_lo, v_lo, _) = sample_all(&traj, kind, t - h);
                let (q_mid, _, _) = sample_all(&traj, kind, t);
                for j in 0..2 {
                    let fd = (v_hi[j].si_value() - v_lo[j].si_value()) / (2.0 * h);
                    assert!(
                        (acc[j].si_value() - fd).abs() < 1e-5 * (1.0 + fd.abs()),
                        "{kind:?} t={t} j={j}: {} vs {fd}",
                        acc[j].si_value()
                    );
                    if kind != CuTrajectoryInterpolation::Linear {
                        // Smooth kinds: velocity is also d(position)/dt and
                        // acceleration the second difference of position.
                        let second_diff = (q_hi[j].si_value() - 2.0 * q_mid[j].si_value()
                            + q_lo[j].si_value())
                            / (h * h);
                        assert!(
                            (acc[j].si_value() - second_diff).abs() < 5e-2 * (1.0 + fd.abs()),
                            "{kind:?} t={t} j={j}: {} vs second diff {second_diff}",
                            acc[j].si_value()
                        );
                    }
                }
                checked += 1;
            }
            t += 0.037;
        }
        assert!(checked > 50);
    }
}

#[test]
fn acceleration_units_follow_the_joint_kind() {
    let traj = three_knot_traj();
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        let (_, _, acc) = sample_all(&traj, kind, 0.5);
        assert!(matches!(acc[0], CuJointAcceleration::Revolute(_)));
        assert!(matches!(acc[1], CuJointAcceleration::Prismatic(_)));
    }
}

#[test]
fn quintic_acceleration_is_continuous_and_hits_the_knot_value() {
    let traj = three_knot_traj();
    let kind = CuTrajectoryInterpolation::Quintic;
    let (_, _, before) = sample_all(&traj, kind, 1.0 - 1e-9);
    let (_, _, after) = sample_all(&traj, kind, 1.0 + 1e-9);
    let (_, _, at) = sample_all(&traj, kind, 1.0);
    for j in 0..2 {
        let knot = traj.points()[1].accelerations[j].si_value();
        for acc in [before, after, at] {
            assert!((acc[j].si_value() - knot).abs() < 1e-5);
        }
    }
}

#[test]
fn linear_and_cubic_knot_acceleration_is_left_sided() {
    let traj = three_knot_traj();
    // Linear: at the knot the ending segment's constant (1.2 - 0) / 1.
    let (_, _, at) = sample_all(&traj, CuTrajectoryInterpolation::Linear, 1.0);
    let (_, _, after) = sample_all(&traj, CuTrajectoryInterpolation::Linear, 1.0 + 1e-9);
    assert!((at[0].si_value() - 1.2).abs() < 1e-12);
    assert!((after[0].si_value() - (0.0 - 1.2) / 1.5).abs() < 1e-12);
    // Cubic: equals the value just before the knot.
    let (_, _, at) = sample_all(&traj, CuTrajectoryInterpolation::Cubic, 1.0);
    let (_, _, before) = sample_all(&traj, CuTrajectoryInterpolation::Cubic, 1.0 - 1e-9);
    assert!((at[0].si_value() - before[0].si_value()).abs() < 1e-6);
}

#[test]
fn held_endpoints_report_zero_acceleration() {
    let traj = three_knot_traj();
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        for t in [-1.0, 0.0, 2.5, 9.0] {
            let (_, _, acc) = sample_all(&traj, kind, t);
            assert_eq!(acc[0].si_value(), 0.0, "{kind:?} t={t}");
            assert_eq!(acc[1].si_value(), 0.0, "{kind:?} t={t}");
            assert!(matches!(acc[1], CuJointAcceleration::Prismatic(_)));
        }
    }
    // A single-point trajectory holds its point.
    let mut one = CuTrajectoryPayload::<2>::new();
    one.push(mixed_point(0.0, [0.1, 0.2], [0.3, 0.4], [5.0, 6.0]))
        .unwrap();
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        let (_, _, acc) = sample_all(&one, kind, 0.4);
        assert_eq!(acc[0].si_value(), 0.0);
    }
}

#[test]
fn sample_with_acceleration_matches_sample_with_for_positions_and_velocities() {
    let traj = three_knot_traj();
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        for t in [0.0, 0.3, 1.0, 1.7, 2.5, 3.0] {
            let (q, v, _) = sample_all(&traj, kind, t);
            let mut q2 = [CuJointPosition::default(); 2];
            let mut v2 = [CuJointVelocity::default(); 2];
            traj.sample_with(kind, Time::new::<second>(t), &mut q2, &mut v2)
                .unwrap();
            assert_eq!(q, q2);
            assert_eq!(v, v2);
        }
    }
}

#[test]
fn test_segment_index_left_sided_and_bounds() {
    let empty: [CuTrajectoryPoint<1>; 0] = [];
    assert_eq!(segment_index(&empty, 0.5), 0);

    let one = [point(0.0, 0.0, 0.0)];
    assert_eq!(segment_index(&one, 0.5), 0);

    let two = [point(0.0, 0.0, 0.0), point(2.0, 1.0, 0.0)];
    for ts in [-1.0, 0.0, 1.0, 2.0, 5.0, f64::NAN] {
        assert_eq!(segment_index(&two, ts), 0, "two-point ts={ts}");
    }

    let five = [
        point(0.0, 0.0, 0.0),
        point(0.5, 1.0, 0.0),
        point(1.25, 2.0, 0.0),
        point(3.0, 3.0, 0.0),
        point(4.0, 4.0, 0.0),
    ];
    // Exact interior knots k in 1..=last select segment k - 1 (left-sided).
    assert_eq!(segment_index(&five, 0.0), 0);
    assert_eq!(segment_index(&five, 0.25), 0);
    assert_eq!(segment_index(&five, 0.5), 0);
    assert_eq!(segment_index(&five, 0.5 + 1e-12), 1);
    assert_eq!(segment_index(&five, 1.25), 1);
    assert_eq!(segment_index(&five, 1.25 + 1e-12), 2);
    assert_eq!(segment_index(&five, 3.0), 2);
    assert_eq!(segment_index(&five, 3.0 + 1e-12), 3);
    assert_eq!(segment_index(&five, 4.0), 3);
    // Out-of-range and NaN remain strictly in-bounds (`i + 1 < len`).
    assert_eq!(segment_index(&five, 99.0), 3);
    assert_eq!(segment_index(&five, f64::NAN), 0);
}

#[test]
fn test_quintic_basis_matches_quintic_eval() {
    let cases = [
        ([0.0, 1.5], [0.0, 0.0], [0.0, 0.0], 1.0),
        ([-0.7, 2.3], [1.2, -0.8], [3.5, -2.1], 0.01),
        ([100.0, 100.05], [-0.4, 0.9], [-1.5, 4.2], 2.75),
        ([0.2, -1.8], [0.5, 0.5], [0.0, 0.0], 0.25),
    ];
    for (q, v, a, duration) in cases {
        let quintic = quintic::Quintic::new(q, v, a, duration);
        for step in 0..=20 {
            let u = step as f64 / 20.0;
            let (eq, ev, ea) = quintic.eval(u);
            let basis = quintic::QuinticBasis::try_new(u, duration, true).unwrap();
            let (bq, bv) = basis.eval_pv(q, v, a);
            let ba = basis.eval_acc(q, v, a);
            let basis_no_acc = quintic::QuinticBasis::try_new(u, duration, false).unwrap();
            let (bq2, bv2) = basis_no_acc.eval_pv(q, v, a);
            assert_eq!((bq, bv), (bq2, bv2));
            assert!(
                (bq - eq).abs() <= 1e-11 * (1.0 + eq.abs()),
                "pos mismatch u={u}: {bq} vs {eq}"
            );
            assert!(
                (bv - ev).abs() <= 1e-10 * (1.0 + ev.abs()),
                "vel mismatch u={u}: {bv} vs {ev}"
            );
            assert!(
                (ba - ea).abs() <= 1e-9 * (1.0 + ea.abs()),
                "acc mismatch u={u}: {ba} vs {ea}"
            );
        }
    }
}

#[test]
fn test_sample_boundary_times_one_and_two_point_all_kinds() {
    let mut one = CuTrajectoryPayload::<2, 4>::new();
    one.push(mixed_point(0.5, [0.3, -0.2], [0.7, 0.4], [2.0, -1.0]))
        .unwrap();
    let mut q = [CuJointPosition::default(); 2];
    let mut v = [CuJointVelocity::default(); 2];
    let mut a = [CuJointAcceleration::default(); 2];
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        for t in [-1.0, 0.0, 0.5, 2.0] {
            one.sample_with(kind, Time::new::<second>(t), &mut q, &mut v)
                .unwrap();
            assert_eq!(q, one.points()[0].positions, "{kind:?} t={t}");
            assert_eq!(v, one.points()[0].velocities, "{kind:?} t={t}");
            one.sample_with_acceleration(kind, Time::new::<second>(t), &mut q, &mut v, &mut a)
                .unwrap();
            assert_eq!(q, one.points()[0].positions, "{kind:?} acc t={t}");
            assert_eq!(v, one.points()[0].velocities, "{kind:?} acc t={t}");
            assert_eq!(a[0].si_value(), 0.0);
            assert_eq!(a[1].si_value(), 0.0);
        }
    }

    let mut two = CuTrajectoryPayload::<2, 4>::new();
    two.push(mixed_point(0.0, [0.0, 0.1], [0.2, -0.1], [1.0, 0.5]))
        .unwrap();
    two.push(mixed_point(2.0, [1.0, 0.5], [0.6, 0.3], [-0.5, 0.2]))
        .unwrap();
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        for (t, expected_idx) in [(-0.5, 0), (0.0, 0), (2.0, 1), (4.0, 1)] {
            two.sample_with_acceleration(kind, Time::new::<second>(t), &mut q, &mut v, &mut a)
                .unwrap();
            assert_eq!(q, two.points()[expected_idx].positions, "{kind:?} t={t}");
            assert_eq!(v, two.points()[expected_idx].velocities, "{kind:?} t={t}");
            assert_eq!(a[0].si_value(), 0.0, "{kind:?} t={t}");
            assert_eq!(a[1].si_value(), 0.0, "{kind:?} t={t}");
        }
        // Mid-segment sample is finite and consistent between sample_with and sample_with_acceleration.
        let mut q2 = [CuJointPosition::default(); 2];
        let mut v2 = [CuJointVelocity::default(); 2];
        two.sample_with(kind, Time::new::<second>(1.0), &mut q2, &mut v2)
            .unwrap();
        two.sample_with_acceleration(kind, Time::new::<second>(1.0), &mut q, &mut v, &mut a)
            .unwrap();
        assert_eq!((q, v), (q2, v2), "{kind:?}");
        assert!(a[0].si_value().is_finite() && a[1].si_value().is_finite());
    }
}

#[test]
fn test_sample_interior_knot_left_sided_all_kinds() {
    let traj = three_knot_traj();
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        let (q_at, v_at, a_at) = sample_all(&traj, kind, 1.0);
        let (_, _, a_before) = sample_all(&traj, kind, 1.0 - 1e-9);
        let (_, _, a_after) = sample_all(&traj, kind, 1.0 + 1e-9);
        for j in 0..2 {
            assert!(
                (q_at[j].si_value() - traj.points()[1].positions[j].si_value()).abs() < 1e-12,
                "{kind:?} j={j}"
            );
            assert!(
                (v_at[j].si_value() - traj.points()[1].velocities[j].si_value()).abs() < 1e-12,
                "{kind:?} j={j}"
            );
            // Left-sided: matches the segment ending at t=1.0.
            assert!(
                (a_at[j].si_value() - a_before[j].si_value()).abs() < 1e-5,
                "{kind:?} j={j}: at={} vs before={}",
                a_at[j].si_value(),
                a_before[j].si_value()
            );
        }
        // Linear and cubic have an acceleration jump across t=1.0 on joint 0,
        // confirming the left segment (not the right) was selected.
        if kind != CuTrajectoryInterpolation::Quintic {
            assert!(
                (a_at[0].si_value() - a_after[0].si_value()).abs() > 0.5,
                "{kind:?} expected jump across knot"
            );
        }
    }
}

#[test]
fn test_sample_large_trajectory_512_knots() {
    const KNOTS: usize = 512;
    let mut traj = CuTrajectoryPayload::<1, KNOTS>::new();
    let mut t = 0.0_f64;
    for k in 0..KNOTS {
        let dt = if k == 0 {
            0.0
        } else {
            0.005 + 0.001 * ((k % 7) as f64)
        };
        t += dt;
        // Exact cubic polynomial in t: q(t) = 0.02 t^3 - 0.15 t^2 + 0.4 t + 0.1
        // so both cubic and quintic Hermite reproduce it identically on every segment.
        let q = ((0.02 * t - 0.15) * t + 0.4) * t + 0.1;
        let v = (0.06 * t - 0.30) * t + 0.4;
        let a = 0.12 * t - 0.30;
        traj.push(CuTrajectoryPoint {
            time_from_start: Time::new::<second>(t),
            positions: [CuJointPosition::Revolute(Angle::new::<radian>(q))],
            velocities: [CuJointVelocity::Revolute(AngularVelocity::new::<
                radian_per_second,
            >(v))],
            accelerations: [CuJointAcceleration::Revolute(AngularAcceleration::new::<
                radian_per_second_squared,
            >(a))],
        })
        .unwrap();
    }

    let mut q = [CuJointPosition::default(); 1];
    let mut v = [CuJointVelocity::default(); 1];
    let mut a = [CuJointAcceleration::default(); 1];
    let pts = traj.points();
    let total = traj.duration().get::<second>();

    // Verify clamped endpoints on large trajectory.
    for kind in [
        CuTrajectoryInterpolation::Linear,
        CuTrajectoryInterpolation::Cubic,
        CuTrajectoryInterpolation::Quintic,
    ] {
        traj.sample_with_acceleration(kind, Time::new::<second>(-1.0), &mut q, &mut v, &mut a)
            .unwrap();
        assert_eq!(q[0], pts[0].positions[0]);
        assert_eq!(a[0].si_value(), 0.0);

        traj.sample_with_acceleration(
            kind,
            Time::new::<second>(total + 1.0),
            &mut q,
            &mut v,
            &mut a,
        )
        .unwrap();
        assert_eq!(q[0], pts[KNOTS - 1].positions[0]);
        assert_eq!(a[0].si_value(), 0.0);
    }

    // Verify every interior knot and every segment midpoint across all 511 segments.
    for k in 0..(KNOTS - 1) {
        let t0 = pts[k].time_from_start.get::<second>();
        let t1 = pts[k + 1].time_from_start.get::<second>();
        let t_mid = 0.5 * (t0 + t1);
        let q_exact = ((0.02 * t_mid - 0.15) * t_mid + 0.4) * t_mid + 0.1;
        let v_exact = (0.06 * t_mid - 0.30) * t_mid + 0.4;
        let a_exact = 0.12 * t_mid - 0.30;

        for kind in [
            CuTrajectoryInterpolation::Cubic,
            CuTrajectoryInterpolation::Quintic,
        ] {
            traj.sample_with_acceleration(kind, Time::new::<second>(t_mid), &mut q, &mut v, &mut a)
                .unwrap();
            assert!(
                (q[0].si_value() - q_exact).abs() < 1e-10,
                "{kind:?} seg {k} pos"
            );
            assert!(
                (v[0].si_value() - v_exact).abs() < 1e-9,
                "{kind:?} seg {k} vel"
            );
            assert!(
                (a[0].si_value() - a_exact).abs() < 1e-8,
                "{kind:?} seg {k} acc"
            );
        }

        // Linear midpoint and left-sided interior knot check.
        traj.sample_with_acceleration(
            CuTrajectoryInterpolation::Linear,
            Time::new::<second>(t_mid),
            &mut q,
            &mut v,
            &mut a,
        )
        .unwrap();
        let q_lin = 0.5 * (pts[k].positions[0].si_value() + pts[k + 1].positions[0].si_value());
        let v_lin = 0.5 * (pts[k].velocities[0].si_value() + pts[k + 1].velocities[0].si_value());
        let a_lin =
            (pts[k + 1].velocities[0].si_value() - pts[k].velocities[0].si_value()) / (t1 - t0);
        assert!((q[0].si_value() - q_lin).abs() < 1e-12);
        assert!((v[0].si_value() - v_lin).abs() < 1e-12);
        assert!((a[0].si_value() - a_lin).abs() < 1e-11);

        if k + 1 < KNOTS - 1 {
            // Sampling at interior knot t1 uses left segment [k, k+1].
            traj.sample_with_acceleration(
                CuTrajectoryInterpolation::Linear,
                Time::new::<second>(t1),
                &mut q,
                &mut v,
                &mut a,
            )
            .unwrap();
            assert!((a[0].si_value() - a_lin).abs() < 1e-11, "knot {}", k + 1);
        }
    }
}

#[test]
fn test_sample_rejects_non_finite_knots_and_times() {
    let mut q = [CuJointPosition::default(); 1];
    let mut v = [CuJointVelocity::default(); 1];
    let mut a = [CuJointAcceleration::default(); 1];
    let mid = Time::new::<second>(0.5);

    // Non-finite sample times.
    let valid = two_point_traj();
    for bad_t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let t = Time::new::<second>(bad_t);
        assert!(valid.sample_cubic(t, &mut q, &mut v).is_err());
        assert!(valid.sample_quintic(t, &mut q, &mut v).is_err());
    }
    assert!(
        valid
            .sample_linear(Time::new::<second>(f64::NAN), &mut q, &mut v)
            .is_err()
    );

    // Non-finite position and velocity knots in cubic & quintic.
    for bad in [f64::NAN, f64::INFINITY] {
        let mut bad_pos = two_point_traj();
        bad_pos.points[1].positions[0] = CuJointPosition::Revolute(Angle::new::<radian>(bad));
        assert!(bad_pos.sample_cubic(mid, &mut q, &mut v).is_err());
        assert!(bad_pos.sample_quintic(mid, &mut q, &mut v).is_err());

        let mut bad_vel = two_point_traj();
        bad_vel.points[0].velocities[0] =
            CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(bad));
        assert!(bad_vel.sample_cubic(mid, &mut q, &mut v).is_err());
        assert!(bad_vel.sample_quintic(mid, &mut q, &mut v).is_err());

        // Non-finite stored acceleration must error in sample_quintic even when
        // out_accelerations is None.
        let mut bad_acc = two_point_traj();
        bad_acc.points[1].accelerations[0] = CuJointAcceleration::Revolute(
            AngularAcceleration::new::<radian_per_second_squared>(bad),
        );
        assert!(bad_acc.sample_quintic(mid, &mut q, &mut v).is_err());
        assert!(
            bad_acc
                .sample_with_acceleration(
                    CuTrajectoryInterpolation::Quintic,
                    mid,
                    &mut q,
                    &mut v,
                    &mut a
                )
                .is_err()
        );

        // Same for a Fixed joint carrying a non-finite stored acceleration.
        let mut bad_fixed = CuTrajectoryPayload::<1, 4>::new();
        bad_fixed
            .push(CuTrajectoryPoint {
                time_from_start: Time::new::<second>(0.0),
                positions: [CuJointPosition::Fixed],
                velocities: [CuJointVelocity::Fixed],
                accelerations: [CuJointAcceleration::Revolute(AngularAcceleration::new::<
                    radian_per_second_squared,
                >(bad))],
            })
            .unwrap();
        bad_fixed
            .push(CuTrajectoryPoint {
                time_from_start: Time::new::<second>(1.0),
                positions: [CuJointPosition::Fixed],
                velocities: [CuJointVelocity::Fixed],
                accelerations: [CuJointAcceleration::Fixed],
            })
            .unwrap();
        assert!(bad_fixed.sample_quintic(mid, &mut q, &mut v).is_err());
    }
}

#[test]
fn test_push_rejects_non_finite_timestamps() {
    for bad_t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut traj = CuTrajectoryPayload::<1, 4>::new();
        assert!(traj.push(point(bad_t, 0.0, 0.0)).is_err());
        assert!(traj.is_empty());

        traj.push(point(0.0, 0.0, 0.0)).unwrap();
        assert!(traj.push(point(bad_t, 0.0, 0.0)).is_err());
        assert_eq!(traj.len(), 1);
    }
}

#[test]
fn test_sample_extreme_durations_stationary_no_nan() {
    let mut q = [CuJointPosition::default(); 1];
    let mut v = [CuJointVelocity::default(); 1];
    let mut a = [CuJointAcceleration::default(); 1];

    let stationary_traj = |duration: f64| {
        let mut traj = CuTrajectoryPayload::<1, 4>::new();
        traj.push(point(0.0, 0.75, 0.0)).unwrap();
        traj.push(point(duration, 0.75, 0.0)).unwrap();
        traj
    };

    // Tiny durations where 1 / dt overflows (linear & cubic velocity).
    for dt in [5e-309, 1e-310] {
        let traj = stationary_traj(dt);
        let mid = Time::new::<second>(0.5 * dt);
        for kind in [
            CuTrajectoryInterpolation::Linear,
            CuTrajectoryInterpolation::Cubic,
            CuTrajectoryInterpolation::Quintic,
        ] {
            traj.sample_with(kind, mid, &mut q, &mut v).unwrap();
            assert_eq!(q[0].si_value(), 0.75, "{kind:?} dt={dt}");
            assert_eq!(v[0].si_value(), 0.0, "{kind:?} dt={dt}");
        }
        traj.sample_with_acceleration(
            CuTrajectoryInterpolation::Linear,
            mid,
            &mut q,
            &mut v,
            &mut a,
        )
        .unwrap();
        assert_eq!(a[0].si_value(), 0.0, "Linear acc dt={dt}");
    }

    // Tiny duration where (1 / dt)^2 overflows (cubic & quintic acceleration).
    {
        let dt = 1e-155;
        let traj = stationary_traj(dt);
        let mid = Time::new::<second>(0.5 * dt);
        for kind in [
            CuTrajectoryInterpolation::Cubic,
            CuTrajectoryInterpolation::Quintic,
        ] {
            traj.sample_with_acceleration(kind, mid, &mut q, &mut v, &mut a)
                .unwrap();
            assert_eq!(q[0].si_value(), 0.75, "{kind:?} dt={dt}");
            assert_eq!(v[0].si_value(), 0.0, "{kind:?} dt={dt}");
            assert_eq!(a[0].si_value(), 0.0, "{kind:?} dt={dt}");
        }
    }

    // Huge duration where dt^2 overflows (quintic position basis weights).
    {
        let dt = 1e155;
        let traj = stationary_traj(dt);
        let mid = Time::new::<second>(0.5 * dt);
        traj.sample_quintic(mid, &mut q, &mut v).unwrap();
        assert_eq!(q[0].si_value(), 0.75);
        assert_eq!(v[0].si_value(), 0.0);

        traj.sample_with_acceleration(
            CuTrajectoryInterpolation::Quintic,
            mid,
            &mut q,
            &mut v,
            &mut a,
        )
        .unwrap();
        assert_eq!(q[0].si_value(), 0.75);
        assert_eq!(v[0].si_value(), 0.0);
        assert_eq!(a[0].si_value(), 0.0);
    }
}

#[test]
fn trajectory_decode_checks_capacity() {
    let config = bincode::config::standard();
    let mut bytes = [0; 1024];
    for len in [2, 3, u32::MAX] {
        let mut traj = CuTrajectoryPayload::<1, 2>::new();
        traj.len = len;
        let size = bincode::encode_into_slice(&traj, &mut bytes, config).unwrap();
        let data = &bytes[..size];
        assert_eq!(
            bincode::decode_from_slice::<CuTrajectoryPayload<1, 2>, _>(data, config).is_ok(),
            len == 2
        );
        assert_eq!(
            bincode::borrow_decode_from_slice::<CuTrajectoryPayload<1, 2>, _>(data, config).is_ok(),
            len == 2
        );
    }
}
