//! Input validation, path-parameter arc length, and spline geometry recheck.

use super::CuPathTimingParams;
use super::curve::Curve;
use super::curve::step;
use crate::cartesian_blend::CuCartesianBlendPath;
use crate::parameterize::CuTimingStatus;
use crate::parameterize::CuTrajectoryProfile;
use cu_spatial_payloads::Transform3D;
use cu29::prelude::*;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use repose_collision::CuCollisionEnv;
use repose_collision::CuRobotCollisionModel;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointJerk;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuKinematicChain;

/// Validates the input path, timing limits, and computes speed-weighted
/// joint-space arc lengths `s`.
pub(super) fn validate_and_parameterize_arc<const N: usize, const CAP: usize>(
    chain: &CuKinematicChain<N>,
    path: &CuCartesianBlendPath<N, CAP>,
    config: &CuPathTimingParams<N>,
) -> Result<[f64; CAP], CuTimingStatus> {
    let limits = &config.timing.limits;
    let profile = config.timing.profile;
    let count = path.len;
    let dt = config.timing.sample_period.get::<second>();
    if count < 2
        || count > CAP
        || !path.points[0].stop
        || !path.points[count - 1].stop
        || !dt.is_finite()
        || dt <= 0.0
        || config.collision_step.metric().validate().is_err()
    {
        return Err(CuTimingStatus::InvalidInput);
    }
    let first = path.points[0].positions;
    for (j, &joint) in first.iter().enumerate() {
        let valid_kind = matches!(
            (joint, limits.max_velocities[j]),
            (CuJointPosition::Revolute(_), CuJointVelocity::Revolute(_))
                | (CuJointPosition::Prismatic(_), CuJointVelocity::Prismatic(_))
                | (CuJointPosition::Fixed, CuJointVelocity::Fixed)
        ) && core::mem::discriminant(&limits.max_accelerations[j])
            == core::mem::discriminant(&CuJointAcceleration::from_coordinate(joint, 0.0))
            && (profile != CuTrajectoryProfile::SCurve
                || matches!(joint, CuJointPosition::Fixed)
                || limits.max_jerks.is_none_or(|jerks| {
                    core::mem::discriminant(&jerks[j])
                        == core::mem::discriminant(&CuJointJerk::from_coordinate(joint, 0.0))
                }));
        if !valid_kind {
            return Err(CuTimingStatus::InvalidInput);
        }
        if matches!(joint, CuJointPosition::Fixed) {
            continue;
        }
        let v = limits.max_velocities[j].si_value();
        let a = limits.acc(j);
        let jerk = limits.jerk(j);
        if !v.is_finite()
            || v <= 0.0
            || !a.is_finite()
            || a <= 0.0
            || (profile == CuTrajectoryProfile::SCurve && (jerk.is_nan() || jerk <= 0.0))
        {
            return Err(CuTimingStatus::InvalidInput);
        }
    }

    // Path parameter: speed-weighted joint-space arc length.
    let points = path.points();
    let mut s = [0.0_f64; CAP];
    for i in 0..count {
        let q = points[i].positions;
        if !chain.is_within_limits(&q)
            || (0..N).any(|j| core::mem::discriminant(&q[j]) != core::mem::discriminant(&first[j]))
        {
            return Err(CuTimingStatus::InvalidInput);
        }
        if i > 0 {
            let h = step(&points[i - 1].positions, &q, limits);
            if !h.is_finite() || h <= 1e-15 {
                return Err(CuTimingStatus::InvalidInput);
            }
            s[i] = s[i - 1] + h;
        }
    }
    Ok(s)
}

/// Checks continuous motion across non-stop knots and rechecks joint limits,
/// collisions, and zone containment along `q(s)`.
pub(super) fn check_spline_geometry<const N: usize, const M: usize, const CAP: usize>(
    chain: &CuKinematicChain<N>,
    model: &CuRobotCollisionModel<N, M>,
    env: &CuCollisionEnv<'_>,
    curve: &Curve<'_, N, CAP>,
    config: &CuPathTimingParams<N>,
) -> CuResult<Option<CuTimingStatus>> {
    let points = curve.points;
    let s = curve.s;
    let count = points.len();
    let first = points[0].positions;
    for (i, _) in points.iter().enumerate().take(count - 1).skip(1) {
        if points[i].stop {
            continue;
        }
        let (_, slope, _) = curve.eval(i, 0.0);
        if slope.iter().all(|m| libm::fabs(*m) <= 1e-12) {
            return Ok(Some(match points[i].zone {
                Some(zone) => CuTimingStatus::NoContinuousMotion {
                    waypoint: zone.waypoint,
                },
                None => CuTimingStatus::UnexpectedStop { sample: i },
            }));
        }
    }

    // Geometry recheck: joint limits, collisions and zone containment along q(s).
    let metric = config.collision_step.metric();
    for i in 0..count - 1 {
        let h = s[i + 1] - s[i];
        let (slope, _, _) = curve.bounds(i);
        let mut checks = 1.0_f64;
        for (j, &peak) in slope.iter().enumerate() {
            checks = checks.max(libm::ceil(peak * h / metric.scale(first[j])));
        }
        if !checks.is_finite() || checks > 100_000.0 {
            return Ok(Some(CuTimingStatus::InvalidInput));
        }
        let zone = points[i + 1].zone;
        let mut previous = points[i].positions;
        for k in 1..=checks as usize {
            let (q, _, _) = curve.eval(i, h * k as f64 / checks);
            if !chain.is_within_limits(&q) {
                return Ok(Some(CuTimingStatus::InvalidInput));
            }
            if !model.is_configuration_collision_free(chain, &q, env)?
                || !model.is_segment_collision_free(
                    chain,
                    &previous,
                    &q,
                    config.collision_step,
                    env,
                )?
            {
                return Ok(Some(CuTimingStatus::Collision { sample: i }));
            }
            if let Some(zone) = zone {
                let mut pose = Transform3D::<f64>::identity();
                chain.forward_kinematics(&q, &mut pose)?;
                let m = pose.to_matrix();
                let c = zone.center.map(|c| c.get::<meter>());
                let d = [m[0][3] - c[0], m[1][3] - c[1], m[2][3] - c[2]];
                if libm::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) > zone.radius.get::<meter>()
                {
                    return Ok(Some(CuTimingStatus::ZoneExceeded {
                        waypoint: zone.waypoint,
                    }));
                }
            }
            previous = q;
        }
    }
    Ok(None)
}
