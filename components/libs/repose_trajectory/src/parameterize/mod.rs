//! Synchronized time-parameterization for joint-space paths.
//!
//! [`parameterize`] converts an untimed waypoint sequence into a timestamped
//! [`CuTrajectoryPayload`] with a selectable [`CuTrajectoryProfile`] family
//! (trapezoidal, jerk-limited S-curve, minimum-jerk quintic, cubic Hermite)
//! under the per-joint [`CuJointTrajectoryLimits`] of a [`CuTimingParams`].
//! Per-call [`CuTimingOverrides`] fix segment durations and waypoint
//! velocities; the default overrides give synchronized rest-to-rest timing.

mod cubic;
mod cursor;
mod params;
mod quintic;
mod scurve;
#[cfg(test)]
mod tests;
mod trapezoid;
mod validation;

pub(crate) use cubic::cubic_eval;
pub use params::CuJointTrajectoryLimits;
pub use params::CuTimingOverrides;
pub use params::CuTimingParams;
pub use params::CuTimingStatus;
pub use params::CuTrajectoryProfile;
pub(crate) use quintic::quintic_eval;

use crate::CuTrajectoryInterpolation;
use crate::CuTrajectoryPayload;
use crate::CuTrajectoryPoint;
use cu29::prelude::*;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use cubic::cubic_segment_duration;
use cursor::SegmentCursor;
use quintic::minjerk_segment_duration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;
use scurve::scurve_segment_duration;
use trapezoid::segment_duration;
use validation::jerks_valid;
use validation::limits_valid;
use validation::segment_within_limits;
use validation::validate_waypoints;
use validation::vias_nonzero;
use validation::vias_valid;
use validation::vias_within_limits;
use validation::waypoint_velocity;
use validation::zero_accelerations;

/// Times a joint-space waypoint path, writing timestamped points into `out`
/// in place without allocating.
///
/// Only fixed-size stack buffers are used; nothing is heap-allocated. `out`
/// gets [`CuTrajectoryInterpolation::Cubic`]: the stored points carry exact
/// positions and velocities (accelerations are stored as zero), and the
/// velocity limits of the polynomial profiles are certified on the cubic
/// Hermite segments.
///
/// # Profiles
///
/// - `Trapezoidal`: each segment duration is the maximum over joints of the
///   trapezoidal (triangular when the displacement is too short to reach full
///   speed) time under the velocity/acceleration limits, so every joint has
///   zero velocity at each waypoint. Requires zero waypoint velocities (any
///   non-zero entry is [`CuTimingStatus::InvalidInput`]). A fixed segment
///   duration must be at least the synchronized minimum for that segment
///   (else `InvalidInput`); the profile is stretched onto it exactly, lowering
///   peak velocity accordingly.
/// - `SCurve`: jerk-limited symmetric 7-segment rest-to-rest S-curve per
///   segment, synchronized across joints. Requires zero waypoint velocities.
///   The segment duration derives from the velocity, acceleration, and jerk
///   limits (infinite jerk reproduces trapezoidal timing); a fixed duration
///   at least the minimum is honored exactly (else `InvalidInput`).
/// - `MinimumJerk`: quintic minimum-jerk polynomial per segment per joint
///   with zero endpoint accelerations, honoring the specified waypoint
///   velocities. Duration: fixed when given, otherwise derived so zero-via
///   peak velocity (`|v| <= 1.875 * distance / duration`) and acceleration
///   (`|a| <= (10 / sqrt(3)) * distance / duration^2`) satisfy the limits;
///   with any non-zero waypoint velocity the derived duration falls back to
///   the trapezoidal minimum. The exact velocity extrema of every segment,
///   waypoint velocities included, are validated against the limits
///   (exceeding is `InvalidInput`).
/// - `Cubic`: cubic Hermite polynomial per segment per joint honoring the
///   specified waypoint velocities exactly. Duration: fixed when given,
///   otherwise the trapezoidal minimum, stretched for rest-to-rest segments
///   so the cubic peak `1.5 * distance / duration` stays within the velocity
///   limit (with non-zero waypoint velocities the trapezoidal minimum is
///   used as is); the exact velocity extrema of every
///   segment, waypoint velocities included, are validated against the limits
///   (exceeding is `InvalidInput`).
///
/// # Guarantees (all profiles)
///
/// The first point is at `t = 0` at `waypoints[0]` with its specified
/// velocity, the last point is exactly at the final waypoint with its
/// specified velocity, times are strictly increasing, and the total duration
/// equals the sum of the segment durations. Points are resampled at
/// `params.sample_period`. An empty path yields `EmptyPath`, a single
/// waypoint yields one point (`Success`), and a full buffer yields
/// `CapacityExceeded`.
///
/// # Example
///
/// ```rust
/// use repose_kinematics::CuJointAcceleration;
/// use repose_kinematics::CuJointPosition;
/// use repose_kinematics::CuJointVelocity;
/// use repose_trajectory::CuJointTrajectoryLimits;
/// use repose_trajectory::CuTimingOverrides;
/// use repose_trajectory::CuTimingParams;
/// use repose_trajectory::CuTimingStatus;
/// use repose_trajectory::CuTrajectoryPayload;
/// use repose_trajectory::parameterize;
/// use cu29::units::si::angle::radian;
/// use cu29::units::si::angular_acceleration::radian_per_second_squared;
/// use cu29::units::si::angular_velocity::radian_per_second;
/// use cu29::units::si::f64::Angle;
/// use cu29::units::si::f64::AngularAcceleration;
/// use cu29::units::si::f64::AngularVelocity;
/// use cu29::units::si::f64::Time;
/// use cu29::units::si::time::second;
///
/// let waypoints = [
///     [CuJointPosition::Revolute(Angle::new::<radian>(0.0))],
///     [CuJointPosition::Revolute(Angle::new::<radian>(1.0))],
/// ];
/// let params = CuTimingParams {
///     limits: CuJointTrajectoryLimits::new(
///         [CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(0.5))],
///         [CuJointAcceleration::Revolute(
///             AngularAcceleration::new::<radian_per_second_squared>(1.0),
///         )],
///     ),
///     sample_period: Time::new::<second>(0.02),
///     ..Default::default()
/// };
/// let mut out = CuTrajectoryPayload::<1, 512>::new();
/// let status = parameterize(&waypoints, &params, CuTimingOverrides::default(), &mut out).unwrap();
/// assert_eq!(status, CuTimingStatus::Success);
/// ```
pub fn parameterize<const N: usize, const MAX_POINTS: usize>(
    waypoints: &[[CuJointPosition; N]],
    params: &CuTimingParams<N>,
    overrides: CuTimingOverrides<'_, N>,
    out: &mut CuTrajectoryPayload<N, MAX_POINTS>,
) -> CuResult<CuTimingStatus> {
    out.clear();
    out.interpolation = CuTrajectoryInterpolation::Cubic;
    let limits = &params.limits;
    let profile = params.profile;
    let timing = &overrides;
    if waypoints.is_empty() {
        return Ok(CuTimingStatus::EmptyPath);
    }
    let dt = params.sample_period.get::<second>();
    if !dt.is_finite() || dt <= 0.0 {
        return Ok(CuTimingStatus::InvalidInput);
    }
    validate_waypoints(waypoints)?;
    if !limits_valid(waypoints[0], limits) {
        return Ok(CuTimingStatus::InvalidInput);
    }
    if profile == CuTrajectoryProfile::SCurve && !jerks_valid(waypoints[0], limits) {
        return Ok(CuTimingStatus::InvalidInput);
    }
    let last = waypoints.len() - 1;
    if let Some(durations) = timing.segment_durations {
        if durations.len() != last {
            return Ok(CuTimingStatus::InvalidInput);
        }
        let mut s = 0;
        while s < last {
            let span = durations[s].get::<second>();
            if !span.is_finite() || span <= 0.0 {
                return Ok(CuTimingStatus::InvalidInput);
            }
            s += 1;
        }
    }
    if timing.waypoint_velocities.is_some_and(|vias| {
        vias.len() != waypoints.len()
            || !vias_valid(waypoints, vias)
            || !vias_within_limits(waypoints, vias, limits)
    }) {
        return Ok(CuTimingStatus::InvalidInput);
    }
    let rest_only = matches!(
        profile,
        CuTrajectoryProfile::Trapezoidal | CuTrajectoryProfile::SCurve
    );
    let all_zero_via = !vias_nonzero(timing);
    if rest_only && !all_zero_via {
        return Ok(CuTimingStatus::InvalidInput);
    }
    if waypoints.len() == 1 {
        let solo = waypoint_velocity(timing, 0, waypoints[0]);
        return push_single_point(out, Time::default(), waypoints[0], solo);
    }
    let quintic = profile == CuTrajectoryProfile::MinimumJerk;
    let check_poly_limits = matches!(
        profile,
        CuTrajectoryProfile::MinimumJerk | CuTrajectoryProfile::Cubic
    );
    let mut total = 0.0;
    let mut first_duration = 0.0;
    let mut s = 0;
    while s < last {
        let duration = match timing.segment_durations {
            Some(fixed) => {
                let exact = fixed[s].get::<second>();
                if rest_only {
                    let minimum = segment_minimum(
                        &waypoints[s],
                        &waypoints[s + 1],
                        limits,
                        profile,
                        all_zero_via,
                    );
                    if exact < minimum && minimum - exact > 1e-9 * minimum.max(1.0) {
                        return Ok(CuTimingStatus::InvalidInput);
                    }
                }
                exact
            }
            None => segment_minimum(
                &waypoints[s],
                &waypoints[s + 1],
                limits,
                profile,
                all_zero_via,
            ),
        };
        if check_poly_limits
            && duration > 0.0
            && !segment_within_limits(
                &waypoints[s],
                &waypoints[s + 1],
                s,
                duration,
                limits,
                quintic,
                timing,
            )
        {
            return Ok(CuTimingStatus::InvalidInput);
        }
        if s == 0 {
            first_duration = duration;
        }
        total += duration;
        s += 1;
    }
    if total <= 0.0 {
        let solo = waypoint_velocity(timing, 0, waypoints[0]);
        return push_single_point(out, Time::default(), waypoints[0], solo);
    }
    let zero_acc = zero_accelerations(waypoints[0]);
    if !try_push(
        out,
        CuTrajectoryPoint {
            time_from_start: Time::default(),
            positions: waypoints[0],
            velocities: waypoint_velocity(timing, 0, waypoints[0]),
            accelerations: zero_acc,
        },
    ) {
        return Ok(CuTimingStatus::CapacityExceeded);
    }
    let mut cursor = SegmentCursor::new(
        waypoints,
        limits,
        profile,
        timing,
        all_zero_via,
        first_duration,
    );
    let mut k = 1u64;
    loop {
        let t = k as f64 * dt;
        if t >= total {
            break;
        }
        let (positions, velocities) = cursor.eval_at(t);
        if !try_push(
            out,
            CuTrajectoryPoint {
                time_from_start: Time::new::<second>(t),
                positions,
                velocities,
                accelerations: zero_acc,
            },
        ) {
            return Ok(CuTimingStatus::CapacityExceeded);
        }
        k += 1;
    }
    if !try_push(
        out,
        CuTrajectoryPoint {
            time_from_start: Time::new::<second>(total),
            positions: waypoints[last],
            velocities: waypoint_velocity(timing, last, waypoints[last]),
            accelerations: zero_acc,
        },
    ) {
        return Ok(CuTimingStatus::CapacityExceeded);
    }
    Ok(CuTimingStatus::Success)
}

/// Synchronized minimum duration for one segment under the profile.
///
/// Trapezoidal and cubic use the slowest joint's trapezoidal time. S-curve
/// uses the slowest joint's jerk-limited time. Minimum-jerk uses the slowest
/// joint's quintic rest-to-rest time when every waypoint velocity is zero,
/// and the trapezoidal minimum otherwise.
fn segment_minimum<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
    profile: CuTrajectoryProfile,
    all_zero_via: bool,
) -> f64 {
    match profile {
        CuTrajectoryProfile::MinimumJerk if all_zero_via => {
            minjerk_segment_duration(from, to, limits)
        }
        CuTrajectoryProfile::Cubic if all_zero_via => cubic_segment_duration(from, to, limits),
        CuTrajectoryProfile::MinimumJerk | CuTrajectoryProfile::Cubic => {
            segment_duration(from, to, limits)
        }
        CuTrajectoryProfile::Trapezoidal => segment_duration(from, to, limits),
        CuTrajectoryProfile::SCurve => scurve_segment_duration(from, to, limits),
    }
}

/// Pushes one fully-specified point; a full buffer maps to `CapacityExceeded`.
fn push_single_point<const N: usize, const MAX_POINTS: usize>(
    out: &mut CuTrajectoryPayload<N, MAX_POINTS>,
    time_from_start: Time,
    q: [CuJointPosition; N],
    velocities: [CuJointVelocity; N],
) -> CuResult<CuTimingStatus> {
    match out.push(CuTrajectoryPoint {
        time_from_start,
        positions: q,
        velocities,
        accelerations: zero_accelerations(q),
    }) {
        Ok(()) => Ok(CuTimingStatus::Success),
        Err(_) => Ok(CuTimingStatus::CapacityExceeded),
    }
}

/// Pushes a point, returning `false` when `out` is full.
fn try_push<const N: usize, const MAX_POINTS: usize>(
    out: &mut CuTrajectoryPayload<N, MAX_POINTS>,
    point: CuTrajectoryPoint<N>,
) -> bool {
    out.push(point).is_ok()
}
