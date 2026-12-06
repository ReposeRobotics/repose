//! Trajectory sampling dispatch, linear interpolation, and shared helpers.

use crate::CuTrajectoryInterpolation;
use crate::CuTrajectoryPayload;
use crate::CuTrajectoryPoint;
use cu29::prelude::*;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::AngularVelocity;
use cu29::units::si::f64::Time;
use cu29::units::si::f64::Velocity;
use cu29::units::si::time::second;
use cu29::units::si::velocity::meter_per_second;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

impl<const N: usize, const MAX_POINTS: usize> CuTrajectoryPayload<N, MAX_POINTS> {
    /// Samples joint positions and velocities at `t` in place with the
    /// payload's [`interpolation`](Self::interpolation).
    ///
    /// Dispatches to [`sample_linear`](Self::sample_linear),
    /// [`sample_cubic`](Self::sample_cubic) or
    /// [`sample_quintic`](Self::sample_quintic). Sampling before the first or
    /// after the last waypoint holds that endpoint.
    pub fn sample(
        &self,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
    ) -> CuResult<()> {
        self.sample_with(self.interpolation, t, out_positions, out_velocities)
    }

    /// Samples at `t` with an explicit `interpolation`, ignoring the payload's.
    pub fn sample_with(
        &self,
        interpolation: CuTrajectoryInterpolation,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
    ) -> CuResult<()> {
        match interpolation {
            CuTrajectoryInterpolation::Linear => {
                self.sample_linear(t, out_positions, out_velocities)
            }
            CuTrajectoryInterpolation::Cubic => self.sample_cubic(t, out_positions, out_velocities),
            CuTrajectoryInterpolation::Quintic => {
                self.sample_quintic(t, out_positions, out_velocities)
            }
        }
    }

    /// Samples at `t` like [`sample_with`](Self::sample_with) and also writes
    /// the desired joint accelerations in place.
    ///
    /// Acceleration is the analytic time derivative of the velocity that the
    /// chosen interpolation emits, never a finite difference:
    /// - [`Linear`](CuTrajectoryInterpolation::Linear): the segment's constant
    ///   `(v1 - v0) / dt` (the derivative of the interpolated velocity).
    /// - [`Cubic`](CuTrajectoryInterpolation::Cubic): the Hermite segment's
    ///   second derivative, linear in time within a segment.
    /// - [`Quintic`](CuTrajectoryInterpolation::Quintic): the quintic's
    ///   acceleration, which interpolates the stored knot accelerations and is
    ///   continuous across knots.
    ///
    /// At an interior knot the segment ending there is used (the left-sided
    /// value), so linear and cubic accelerations may jump across a knot. Held
    /// endpoints (`t` at or before the first knot, at or after the last, or a
    /// single-point trajectory) report zero acceleration: the setpoint is
    /// stationary there, whatever the stored endpoint accelerations are. The
    /// units follow the position kind of each joint.
    pub fn sample_with_acceleration(
        &self,
        interpolation: CuTrajectoryInterpolation,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
        out_accelerations: &mut [CuJointAcceleration; N],
    ) -> CuResult<()> {
        let acc = Some(out_accelerations);
        match interpolation {
            CuTrajectoryInterpolation::Linear => {
                self.sample_linear_impl(t, out_positions, out_velocities, acc)
            }
            CuTrajectoryInterpolation::Cubic => {
                self.sample_cubic_impl(t, out_positions, out_velocities, acc)
            }
            CuTrajectoryInterpolation::Quintic => {
                self.sample_quintic_impl(t, out_positions, out_velocities, acc)
            }
        }
    }

    /// Samples joint positions and velocities at `t` in place by linear
    /// interpolation between the bracketing waypoints.
    ///
    /// `t` is clamped to `[0, duration]`; sampling before the first or after
    /// the last waypoint holds that endpoint. Errors on an empty trajectory or
    /// on mismatched joint coordinate types.
    pub fn sample_linear(
        &self,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
    ) -> CuResult<()> {
        self.sample_linear_impl(t, out_positions, out_velocities, None)
    }

    #[inline]
    fn sample_linear_impl(
        &self,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
        mut out_accelerations: Option<&mut [CuJointAcceleration; N]>,
    ) -> CuResult<()> {
        if self.is_empty() {
            return Err(CuError::from("Cannot sample an empty trajectory"));
        }
        if self.len() > MAX_POINTS {
            return Err(CuError::from("Trajectory length exceeds capacity"));
        }
        let pts = self.points();
        let last = pts.len() - 1;
        if last == 0 {
            *out_positions = pts[0].positions;
            *out_velocities = pts[0].velocities;
            hold_accelerations(out_positions, out_accelerations.as_deref_mut());
            return Ok(());
        }
        let duration = pts[last].time_from_start;
        let zero = Time::default();
        let clamped = if t <= zero {
            zero
        } else if t >= duration {
            duration
        } else {
            t
        };
        let t_s = clamped.get::<second>();
        if t_s <= pts[0].time_from_start.get::<second>() {
            *out_positions = pts[0].positions;
            *out_velocities = pts[0].velocities;
            hold_accelerations(out_positions, out_accelerations.as_deref_mut());
            return Ok(());
        }
        if t_s >= pts[last].time_from_start.get::<second>() {
            *out_positions = pts[last].positions;
            *out_velocities = pts[last].velocities;
            hold_accelerations(out_positions, out_accelerations.as_deref_mut());
            return Ok(());
        }
        let i = segment_index(pts, t_s);
        let a = &pts[i];
        let b = &pts[i + 1];
        let t0 = a.time_from_start.get::<second>();
        let dt = b.time_from_start.get::<second>() - t0;
        let fraction = (t_s - t0) / dt;
        let inv_dt = if out_accelerations.is_some() {
            1.0 / dt
        } else {
            0.0
        };
        let use_inv_dt = inv_dt.is_finite();
        for j in 0..N {
            out_positions[j] = a.positions[j].interpolate(b.positions[j], fraction)?;
            out_velocities[j] = lerp_velocity(a.velocities[j], b.velocities[j], fraction)?;
            if let Some(acc) = out_accelerations.as_deref_mut() {
                // Derivative of the linearly interpolated velocity.
                let dv = b.velocities[j].si_value() - a.velocities[j].si_value();
                let acc_val = if use_inv_dt { dv * inv_dt } else { dv / dt };
                acc[j] = CuJointAcceleration::from_coordinate(a.positions[j], acc_val);
            }
        }
        Ok(())
    }
}

/// Returns the starting knot index `i` in `0..pts.len() - 1` of the segment
/// bracketing `ts`, with left-sided interior-knot selection (`ts == pts[k].t`
/// for `1 <= k <= last` selects segment `k - 1`).
///
/// Requires `pts.len() >= 2`; returns `0` defensively for shorter slices.
#[inline]
pub(crate) fn segment_index<const N: usize>(pts: &[CuTrajectoryPoint<N>], ts: f64) -> usize {
    let Some(last) = pts.len().checked_sub(1) else {
        return 0;
    };
    if last == 0 {
        return 0;
    }
    // Searching `pts[1..last]` (length `last - 1`) yields an index in `0..last`,
    // guaranteeing `i + 1 <= last` and matching left-sided interior-knot selection.
    pts[1..last].partition_point(|p| p.time_from_start.get::<second>() < ts)
}

/// Writes zero acceleration (of each joint's unit kind) for a held setpoint.
pub(crate) fn hold_accelerations<const N: usize>(
    positions: &[CuJointPosition; N],
    accelerations: Option<&mut [CuJointAcceleration; N]>,
) {
    if let Some(acc) = accelerations {
        for j in 0..N {
            acc[j] = CuJointAcceleration::from_coordinate(positions[j], 0.0);
        }
    }
}

/// Linearly interpolates joint velocities of the same joint type.
fn lerp_velocity(
    a: CuJointVelocity,
    b: CuJointVelocity,
    fraction: f64,
) -> CuResult<CuJointVelocity> {
    if !fraction.is_finite() {
        return Err(CuError::from("Non-finite interpolation fraction"));
    }
    match (a, b) {
        (CuJointVelocity::Revolute(x), CuJointVelocity::Revolute(y)) => {
            let xv = x.get::<radian_per_second>();
            let yv = y.get::<radian_per_second>();
            Ok(CuJointVelocity::Revolute(AngularVelocity::new::<
                radian_per_second,
            >(
                xv + fraction * (yv - xv)
            )))
        }
        (CuJointVelocity::Prismatic(x), CuJointVelocity::Prismatic(y)) => {
            let xv = x.get::<meter_per_second>();
            let yv = y.get::<meter_per_second>();
            Ok(CuJointVelocity::Prismatic(
                Velocity::new::<meter_per_second>(xv + fraction * (yv - xv)),
            ))
        }
        (CuJointVelocity::Fixed, CuJointVelocity::Fixed) => Ok(CuJointVelocity::Fixed),
        _ => Err(CuError::from("Mismatched joint velocity types")),
    }
}
