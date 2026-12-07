//! Input validation and limit-checking helpers for joint-space parameterization.

use super::CuJointTrajectoryLimits;
use super::CuTimingOverrides;
use crate::quintic::polynomial_extrema;
use cu29::prelude::*;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointJerk;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

/// Checks that all waypoints share joint kinds and hold finite coordinates.
pub(super) fn validate_waypoints<const N: usize>(
    waypoints: &[[CuJointPosition; N]],
) -> CuResult<()> {
    let mut i = 0;
    while i < waypoints.len() {
        let mut j = 0;
        while j < N {
            if core::mem::discriminant(&waypoints[i][j])
                != core::mem::discriminant(&waypoints[0][j])
                || !waypoints[i][j].si_value().is_finite()
            {
                return Err(CuError::from(
                    "Waypoint joint kinds must match and be finite",
                ));
            }
            j += 1;
        }
        i += 1;
    }
    Ok(())
}

/// Checks limit positivity, finiteness, and kind agreement with the joints.
pub(super) fn limits_valid<const N: usize>(
    reference: [CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
) -> bool {
    let mut j = 0;
    while j < N {
        let acc = limits.acc(j);
        if !acc.is_finite() {
            return false;
        }
        let vel = limits.max_velocities[j];
        if core::mem::discriminant(&vel)
            != core::mem::discriminant(&coordinate_velocity_kind(reference[j]))
            || core::mem::discriminant(&limits.max_accelerations[j])
                != core::mem::discriminant(&CuJointAcceleration::from_coordinate(reference[j], 0.0))
        {
            return false;
        }
        match reference[j] {
            CuJointPosition::Fixed => {
                if acc < 0.0 {
                    return false;
                }
            }
            _ => {
                if !vel.si_value().is_finite() || vel.si_value() <= 0.0 || acc <= 0.0 {
                    return false;
                }
            }
        }
        j += 1;
    }
    true
}

/// Checks jerk kind and positivity for joints that move; fixed-joint entries
/// are ignored and `None` limits are always valid.
///
/// Each entry must be strictly positive; `f64::INFINITY` is explicitly
/// allowed and means "no jerk bound" (the S-curve then coincides with the
/// trapezoid). NaN, non-positive, and negative-infinite entries fail.
pub(super) fn jerks_valid<const N: usize>(
    reference: [CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
) -> bool {
    let mut j = 0;
    while j < N {
        if matches!(reference[j], CuJointPosition::Fixed) {
            j += 1;
            continue;
        }
        if let Some(jerks) = limits.max_jerks
            && core::mem::discriminant(&jerks[j])
                != core::mem::discriminant(&CuJointJerk::from_coordinate(reference[j], 0.0))
        {
            return false;
        }
        let jerk = limits.jerk(j);
        if jerk <= 0.0 || jerk.is_nan() {
            return false;
        }
        j += 1;
    }
    true
}

/// Checks waypoint-velocity kind agreement and finiteness against the joints.
pub(super) fn vias_valid<const N: usize>(
    waypoints: &[[CuJointPosition; N]],
    vias: &[[CuJointVelocity; N]],
) -> bool {
    let mut i = 0;
    while i < waypoints.len() {
        let mut j = 0;
        while j < N {
            if core::mem::discriminant(&vias[i][j])
                != core::mem::discriminant(&coordinate_velocity_kind(waypoints[i][j]))
                || !vias[i][j].si_value().is_finite()
            {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    true
}

/// Returns `true` when any specified waypoint velocity is non-zero.
pub(super) fn vias_nonzero<const N: usize>(timing: &CuTimingOverrides<'_, N>) -> bool {
    match timing.waypoint_velocities {
        Some(vias) => {
            let mut i = 0;
            while i < vias.len() {
                let mut j = 0;
                while j < N {
                    if vias[i][j].si_value() != 0.0 {
                        return true;
                    }
                    j += 1;
                }
                i += 1;
            }
            false
        }
        None => false,
    }
}

/// Resolves the specified velocity at waypoint `index`, defaulting to rest.
pub(super) fn waypoint_velocity<const N: usize>(
    timing: &CuTimingOverrides<'_, N>,
    index: usize,
    reference: [CuJointPosition; N],
) -> [CuJointVelocity; N] {
    match timing.waypoint_velocities {
        Some(vias) => vias[index],
        None => core::array::from_fn(|j| CuJointVelocity::from_coordinate(reference[j], 0.0)),
    }
}

/// Zero accelerations of the joint kinds of `reference`.
pub(super) fn zero_accelerations<const N: usize>(
    reference: [CuJointPosition; N],
) -> [CuJointAcceleration; N] {
    reference.map(|q| CuJointAcceleration::from_coordinate(q, 0.0))
}

/// Maps a joint kind to the matching zero-magnitude velocity variant.
fn coordinate_velocity_kind(q: CuJointPosition) -> CuJointVelocity {
    CuJointVelocity::from_coordinate(q, 0.0)
}

/// Checks waypoint-velocity magnitudes against the per-joint velocity limits.
pub(super) fn vias_within_limits<const N: usize>(
    waypoints: &[[CuJointPosition; N]],
    vias: &[[CuJointVelocity; N]],
    limits: &CuJointTrajectoryLimits<N>,
) -> bool {
    let mut i = 0;
    while i < vias.len() {
        let mut j = 0;
        while j < N {
            if matches!(waypoints[i][j], CuJointPosition::Fixed) {
                j += 1;
                continue;
            }
            let bound = limits.max_velocities[j].si_value() * (1.0 + 1e-9) + 1e-12;
            if vias[i][j].si_value().abs() > bound {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    true
}

/// Checks the exact velocity extrema of one Hermite segment — waypoint
/// velocities at the ends included — against the velocity limits, with a
/// small float tolerance.
///
/// Sampling alone cannot certify this: a segment shorter than the sample
/// period receives no interior samples, and a peak between two samples stays
/// unseen, so the analytic extrema are checked instead.
pub(super) fn segment_within_limits<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    seg: usize,
    duration: f64,
    limits: &CuJointTrajectoryLimits<N>,
    quintic: bool,
    timing: &CuTimingOverrides<'_, N>,
) -> bool {
    let mut j = 0;
    while j < N {
        if matches!(from[j], CuJointPosition::Fixed) {
            j += 1;
            continue;
        }
        let distance = to[j].si_value() - from[j].si_value();
        let (v0, v1) = match timing.waypoint_velocities {
            Some(vias) => (vias[seg][j].si_value(), vias[seg + 1][j].si_value()),
            None => (0.0, 0.0),
        };
        let (high, low, _) = polynomial_extrema(quintic, distance, v0, v1, duration);
        let bound = limits.max_velocities[j].si_value() * (1.0 + 1e-9) + 1e-12;
        if !high.is_finite() || !low.is_finite() || high > bound || low < -bound {
            return false;
        }
        j += 1;
    }
    true
}
