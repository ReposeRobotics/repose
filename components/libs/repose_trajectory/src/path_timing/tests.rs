//! Unit tests for Cartesian path time-parameterization.

use super::CuPathTimingParams;
use super::parameterize_cartesian_path;
use crate::CuCartesianBlendParams;
use crate::CuCartesianBlendPath;
use crate::CuCartesianBlendStatus;
use crate::CuCartesianPathPoint;
use crate::CuCartesianWaypoint;
use crate::CuTcpZone;
use crate::CuTrajectoryInterpolation;
use crate::CuTrajectoryPayload;
use crate::CuTrajectoryPoint;
use crate::blend_cartesian_path;
use crate::parameterize::CuJointTrajectoryLimits;
use crate::parameterize::CuTimingParams;
use crate::parameterize::CuTimingStatus;
use crate::parameterize::CuTrajectoryProfile;
use crate::test_support::limits;
use crate::test_support::obstacle;
use crate::test_support::q;
use crate::test_support::robot;
use crate::test_support::waypoints;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Time;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use repose_collision::CuCollisionEnv;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointJerk;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

const PROFILES: [CuTrajectoryProfile; 4] = [
    CuTrajectoryProfile::Trapezoidal,
    CuTrajectoryProfile::SCurve,
    CuTrajectoryProfile::MinimumJerk,
    CuTrajectoryProfile::Cubic,
];

fn timing(profile: CuTrajectoryProfile) -> CuPathTimingParams<3> {
    let jerk = CuJointJerk::from_coordinate(q(0.0, 0.0)[0], 4.0);
    CuPathTimingParams {
        timing: CuTimingParams {
            limits: limits().with_jerks([jerk; 3]),
            profile,
            sample_period: Time::new::<second>(0.02),
        },
        collision_step: CuCartesianBlendParams::default().collision_step,
    }
}

fn timed<const K: usize>(
    points: &[[CuJointPosition; 3]; K],
    zones: [f64; K],
    profile: CuTrajectoryProfile,
) -> (CuTimingStatus, CuTrajectoryPayload<3, 512>) {
    let (chain, model) = robot();
    let env = CuCollisionEnv::EMPTY;
    let mut path = CuCartesianBlendPath::<3, 256>::default();
    assert_eq!(
        blend_cartesian_path(
            &chain,
            &model,
            &env,
            &waypoints(points, zones),
            &CuCartesianBlendParams::default(),
            &mut path
        )
        .unwrap(),
        CuCartesianBlendStatus::Success
    );
    let mut out = CuTrajectoryPayload::<3, 512>::new();
    let status =
        parameterize_cartesian_path(&chain, &model, &env, &path, &timing(profile), &mut out)
            .unwrap();
    (status, out)
}

fn duration(out: &CuTrajectoryPayload<3, 512>) -> f64 {
    out.points().last().unwrap().time_from_start.get::<second>()
}

fn at_rest(p: &CuTrajectoryPoint<3>, x: f64, y: f64) -> bool {
    (p.positions[0].si_value() - x).abs() < 1e-9
        && (p.positions[1].si_value() - y).abs() < 1e-9
        && p.velocities.iter().all(|v| v.si_value().abs() < 1e-9)
}

/// Sampled velocity and finite-difference acceleration stay within limits.
fn assert_within_limits(out: &CuTrajectoryPayload<3, 512>) {
    for w in out.points().windows(2) {
        let dt = (w[1].time_from_start - w[0].time_from_start).get::<second>();
        assert!(dt > 0.0, "times must be strictly increasing");
        for j in 0..3 {
            let v = w[1].velocities[j].si_value();
            assert!(v.abs() <= 0.4 * (1.0 + 1e-6), "velocity {v}");
            let a = (v - w[0].velocities[j].si_value()) / dt;
            assert!(a.abs() <= 1.0 * (1.0 + 1e-3), "acceleration {a}");
        }
    }
}

#[test]
fn every_profile_flies_through_a_positive_zone() {
    let points = [q(0.0, 0.0), q(0.3, 0.0), q(0.3, 0.3)];
    for profile in PROFILES {
        let (status, out) = timed(&points, [0.0, 0.1, 0.0], profile);
        assert_eq!(status, CuTimingStatus::Success, "{profile:?}");
        assert_within_limits(&out);
        assert!(at_rest(&out.points()[0], 0.0, 0.0));
        assert!(at_rest(out.points().last().unwrap(), 0.3, 0.3));
        let interior = &out.points()[1..out.len() - 1];
        assert!(
            interior
                .iter()
                .all(|p| p.velocities.iter().any(|v| v.si_value().abs() > 1e-6)),
            "{profile:?} must not stop before the path end"
        );
    }
}

#[test]
fn every_profile_stops_exactly_at_a_zero_zone() {
    let points = [q(0.0, 0.0), q(0.3, 0.0), q(0.3, 0.3)];
    for profile in PROFILES {
        let (status, out) = timed(&points, [0.0; 3], profile);
        assert_eq!(status, CuTimingStatus::Success, "{profile:?}");
        assert_within_limits(&out);
        assert!(out.points().iter().any(|p| at_rest(p, 0.3, 0.0)));
    }
}

#[test]
fn flying_through_a_zone_is_faster_than_stopping() {
    let points = [q(0.0, 0.0), q(0.3, 0.0), q(0.3, 0.3)];
    for profile in PROFILES {
        let (_, blended) = timed(&points, [0.0, 0.1, 0.0], profile);
        let (_, stopped) = timed(&points, [0.0; 3], profile);
        assert!(
            duration(&blended) < duration(&stopped),
            "{profile:?}: {} >= {}",
            duration(&blended),
            duration(&stopped)
        );
    }
}

#[test]
fn zones_are_per_waypoint_on_one_path() {
    let points = [q(0.0, 0.0), q(0.3, 0.0), q(0.3, 0.3), q(0.0, 0.3)];
    for profile in PROFILES {
        let (status, out) = timed(&points, [0.0, 0.1, 0.0, 0.0], profile);
        assert_eq!(status, CuTimingStatus::Success, "{profile:?}");
        assert_within_limits(&out);
        assert!(!out.points().iter().any(|p| at_rest(p, 0.3, 0.0)));
        assert!(out.points().iter().any(|p| at_rest(p, 0.3, 0.3)));
        assert!(at_rest(out.points().last().unwrap(), 0.0, 0.3));
    }
}

#[test]
fn sample_cubic_is_continuous_across_stored_points() {
    let points = [q(0.0, 0.0), q(0.3, 0.0), q(0.3, 0.3)];
    let (status, out) = timed(&points, [0.0, 0.1, 0.0], CuTrajectoryProfile::Cubic);
    assert_eq!(status, CuTimingStatus::Success);
    for p in &out.points()[1..out.len() - 1] {
        let t = p.time_from_start.get::<second>();
        let mut before = (q(0.0, 0.0), [CuJointVelocity::default(); 3]);
        let mut after = before;
        out.sample_cubic(Time::new::<second>(t - 1e-7), &mut before.0, &mut before.1)
            .unwrap();
        out.sample_cubic(Time::new::<second>(t + 1e-7), &mut after.0, &mut after.1)
            .unwrap();
        for j in 0..3 {
            assert!((before.0[j].si_value() - after.0[j].si_value()).abs() < 1e-5);
            assert!((before.1[j].si_value() - after.1[j].si_value()).abs() < 1e-4);
        }
    }
}

#[test]
fn scurve_path_acceleration_is_continuous() {
    let points = [q(0.0, 0.0), q(0.3, 0.0)];
    let (status, out) = timed(&points, [0.0, 0.0], CuTrajectoryProfile::SCurve);
    assert_eq!(status, CuTimingStatus::Success);
    // Straight line: joint 0 carries the path motion, so the change of
    // its stored acceleration between knots is bounded by the jerk limit.
    for w in out.points().windows(2) {
        let dt = (w[1].time_from_start - w[0].time_from_start).get::<second>();
        let jerk = (w[1].accelerations[0].si_value() - w[0].accelerations[0].si_value()) / dt;
        assert!(jerk.abs() <= 4.0 * (1.0 + 1e-6), "jerk {jerk}");
    }
}

#[test]
fn interpolated_path_is_rechecked_for_collisions() {
    let (chain, model) = robot();
    let points = [q(0.0, 0.0), q(0.3, 0.0), q(0.3, 0.3)];
    let mut path = CuCartesianBlendPath::<3, 256>::default();
    blend_cartesian_path(
        &chain,
        &model,
        &CuCollisionEnv::EMPTY,
        &waypoints(&points, [0.0, 0.1, 0.0]),
        &CuCartesianBlendParams::default(),
        &mut path,
    )
    .unwrap();
    let obstacles = [obstacle()];
    let env = CuCollisionEnv::new(&obstacles);
    let mut out = CuTrajectoryPayload::<3, 512>::new();
    let status = parameterize_cartesian_path(
        &chain,
        &model,
        &env,
        &path,
        &timing(CuTrajectoryProfile::Cubic),
        &mut out,
    )
    .unwrap();
    assert!(matches!(status, CuTimingStatus::Collision { .. }));
    assert!(out.is_empty());
}

#[test]
fn reversal_inside_a_zone_cannot_keep_moving() {
    let (chain, model) = robot();
    let env = CuCollisionEnv::EMPTY;
    let zone = CuTcpZone {
        waypoint: 1,
        center: [0.3, 0.0, 0.0].map(Length::new::<meter>),
        radius: Length::new::<meter>(0.1),
    };
    let mut path = CuCartesianBlendPath::<3, 8>::default();
    path.points[0] = CuCartesianPathPoint {
        positions: q(0.0, 0.0),
        stop: true,
        zone: None,
    };
    path.points[1] = CuCartesianPathPoint {
        positions: q(0.3, 0.0),
        stop: false,
        zone: Some(zone),
    };
    path.points[2] = CuCartesianPathPoint {
        positions: q(0.0, 0.0),
        stop: true,
        zone: None,
    };
    path.len = 3;
    let mut out = CuTrajectoryPayload::<3, 512>::new();
    let status = parameterize_cartesian_path(
        &chain,
        &model,
        &env,
        &path,
        &timing(CuTrajectoryProfile::Trapezoidal),
        &mut out,
    )
    .unwrap();
    assert_eq!(status, CuTimingStatus::NoContinuousMotion { waypoint: 1 });
    assert!(out.is_empty());
}

#[test]
fn invalid_period_and_small_capacity_leave_no_output() {
    let (chain, model) = robot();
    let env = CuCollisionEnv::EMPTY;
    let points = [q(0.0, 0.0), q(0.3, 0.0), q(0.3, 0.3)];
    let mut path = CuCartesianBlendPath::<3, 256>::default();
    blend_cartesian_path(
        &chain,
        &model,
        &env,
        &waypoints(&points, [0.0, 0.1, 0.0]),
        &CuCartesianBlendParams::default(),
        &mut path,
    )
    .unwrap();
    let mut config = timing(CuTrajectoryProfile::Cubic);
    config.timing.sample_period = Time::new::<second>(0.0);
    let mut out = CuTrajectoryPayload::<3, 512>::new();
    assert_eq!(
        parameterize_cartesian_path(&chain, &model, &env, &path, &config, &mut out).unwrap(),
        CuTimingStatus::InvalidInput
    );
    assert!(out.is_empty());
    let mut small = CuTrajectoryPayload::<3, 8>::new();
    assert_eq!(
        parameterize_cartesian_path(
            &chain,
            &model,
            &env,
            &path,
            &timing(CuTrajectoryProfile::Cubic),
            &mut small
        )
        .unwrap(),
        CuTimingStatus::CapacityExceeded
    );
    assert!(small.is_empty());
}

#[test]
fn rebel_flyby_is_timed_with_every_profile() {
    use cu29::units::si::angle::radian;
    use cu29::units::si::angular_velocity::radian_per_second;
    use cu29::units::si::f64::Angle;
    use cu29::units::si::f64::AngularVelocity;
    let chain = repose_kinematics::igus_rebel_chain();
    let model = repose_collision::igus_rebel_collision_model();
    let env = CuCollisionEnv::EMPTY;
    let to_q = |j1: f64| [j1, 0.75, -0.25, 0.0, -0.3, 0.0].map(|v| Angle::new::<radian>(v).into());
    let points = [to_q(-0.75), to_q(0.0), to_q(0.75)];
    let zones = [0.0, 0.03, 0.0].map(Length::new::<meter>);
    let waypoints: [CuCartesianWaypoint<6>; 3] =
        core::array::from_fn(|i| CuCartesianWaypoint::new(points[i], zones[i]));
    let mut blend = CuCartesianBlendParams::default();
    blend.ik.max_iterations = 256;
    let mut path = CuCartesianBlendPath::<6, 256>::default();
    assert_eq!(
        blend_cartesian_path(&chain, &model, &env, &waypoints, &blend, &mut path).unwrap(),
        CuCartesianBlendStatus::Success
    );
    let velocity = CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(1.0));
    for profile in PROFILES {
        let rev = points[0][0];
        let config = CuPathTimingParams {
            timing: CuTimingParams {
                limits: CuJointTrajectoryLimits::new(
                    [velocity; 6],
                    [CuJointAcceleration::from_coordinate(rev, 2.0); 6],
                )
                .with_jerks([CuJointJerk::from_coordinate(rev, 10.0); 6]),
                profile,
                sample_period: Time::new::<second>(0.02),
            },
            collision_step: blend.collision_step,
        };
        let mut out = CuTrajectoryPayload::<6, 1024>::new();
        assert_eq!(
            parameterize_cartesian_path(&chain, &model, &env, &path, &config, &mut out).unwrap(),
            CuTimingStatus::Success,
            "{profile:?}"
        );
    }
}

#[test]
fn output_interpolation_matches_the_validated_reconstruction() {
    let points = [q(0.0, 0.0), q(0.3, 0.0)];
    for profile in PROFILES {
        let (status, out) = timed(&points, [0.0, 0.0], profile);
        assert_eq!(status, CuTimingStatus::Success);
        let expected = if profile == CuTrajectoryProfile::SCurve {
            CuTrajectoryInterpolation::Quintic
        } else {
            CuTrajectoryInterpolation::Cubic
        };
        assert_eq!(out.interpolation, expected, "{profile:?}");
    }
}
