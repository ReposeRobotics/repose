//! Minimum-jerk quintic polynomial profile timing and evaluation cache.

use super::CuJointTrajectoryLimits;
use super::CuTimingOverrides;
use repose_kinematics::CuJointPosition;

/// Evaluates a quintic minimum-jerk segment at normalized time `u`.
///
/// Boundary conditions are `q(0) = q0`, `q(1) = q1`, `dq(0) = v0`,
/// `dq(1) = v1` (SI units per second), with zero endpoint accelerations.
/// Positions and velocities are absolute SI values, not offsets.
///
/// Shared with the Cartesian path timing.
pub(crate) fn quintic_eval(
    u: f64,
    q0: f64,
    q1: f64,
    v0: f64,
    v1: f64,
    duration: f64,
) -> (f64, f64) {
    if duration <= 0.0 {
        return (q0, v0);
    }
    let distance = q1 - q0;
    let start_term = distance - v0 * duration;
    let end_term = (v1 - v0) * duration;
    let a3 = 10.0 * start_term - 4.0 * end_term;
    let a4 = -15.0 * start_term + 7.0 * end_term;
    let a5 = 6.0 * start_term - 3.0 * end_term;
    let u2 = u * u;
    let u3 = u2 * u;
    let u4 = u3 * u;
    let position = q0 + v0 * duration * u + a3 * u3 + a4 * u4 + a5 * u4 * u;
    let velocity = v0 + (3.0 * a3 * u2 + 4.0 * a4 * u3 + 5.0 * a5 * u4) / duration;
    (position, velocity)
}

/// Quintic rest-to-rest segment duration synchronized across joints.
///
/// A rest-to-rest quintic peaks at `|v| = 1.875 * distance / duration` and
/// `|a| = (10 / sqrt(3)) * distance / duration^2`, so the smallest duration
/// honoring the velocity and acceleration limits is their maximum.
pub(super) fn minjerk_segment_duration<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
) -> f64 {
    let acc_factor = 10.0 / libm::sqrt(3.0);
    let mut duration = 0.0;
    let mut j = 0;
    while j < N {
        let distance = (to[j].si_value() - from[j].si_value()).abs();
        if distance > 0.0 {
            let vel = limits.max_velocities[j].si_value();
            let acc = limits.acc(j);
            let vel_time = 1.875 * distance / vel;
            let acc_time = libm::sqrt(acc_factor * distance / acc);
            if vel_time > duration {
                duration = vel_time;
            }
            if acc_time > duration {
                duration = acc_time;
            }
        }
        j += 1;
    }
    duration
}

/// Precomputed per-joint polynomial coefficients for a minimum-jerk segment.
#[derive(Clone, Copy)]
pub(super) struct QuinticJointCache {
    q0: f64,
    v0: f64,
    v0_dur: f64,
    a3: f64,
    a4: f64,
    a5: f64,
    d3: f64,
    d4: f64,
    d5: f64,
}

impl QuinticJointCache {
    pub(super) const ZERO: Self = Self {
        q0: 0.0,
        v0: 0.0,
        v0_dur: 0.0,
        a3: 0.0,
        a4: 0.0,
        a5: 0.0,
        d3: 0.0,
        d4: 0.0,
        d5: 0.0,
    };

    fn from_joint(q0: f64, q1: f64, v0: f64, v1: f64, duration: f64, inv_duration: f64) -> Self {
        if duration <= 0.0 {
            return Self {
                q0,
                v0,
                ..Self::ZERO
            };
        }
        let distance = q1 - q0;
        let v0_dur = v0 * duration;
        let start_term = distance - v0_dur;
        let end_term = (v1 - v0) * duration;
        let a3 = 10.0 * start_term - 4.0 * end_term;
        let a4 = -15.0 * start_term + 7.0 * end_term;
        let a5 = 6.0 * start_term - 3.0 * end_term;
        Self {
            q0,
            v0,
            v0_dur,
            a3,
            a4,
            a5,
            d3: 3.0 * a3 * inv_duration,
            d4: 4.0 * a4 * inv_duration,
            d5: 5.0 * a5 * inv_duration,
        }
    }

    #[inline]
    pub(super) fn eval(&self, u: f64, u2: f64, u3: f64, u4: f64, u5: f64) -> (f64, f64) {
        let position = self.q0 + self.v0_dur * u + self.a3 * u3 + self.a4 * u4 + self.a5 * u5;
        let velocity = self.v0 + (self.d3 * u2 + self.d4 * u3 + self.d5 * u4);
        (position, velocity)
    }
}

/// Builds the minimum-jerk quintic polynomial cache for segment `seg`.
pub(super) fn build_quintic_cache<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    seg: usize,
    duration: f64,
    inv_duration: f64,
    timing: &CuTimingOverrides<'_, N>,
) -> [QuinticJointCache; N] {
    let mut cache = [QuinticJointCache::ZERO; N];
    let mut j = 0;
    while j < N {
        let q0 = from[j].si_value();
        let q1 = to[j].si_value();
        let (v0, v1) = match timing.waypoint_velocities {
            Some(vias) => (vias[seg][j].si_value(), vias[seg + 1][j].si_value()),
            None => (0.0, 0.0),
        };
        cache[j] = QuinticJointCache::from_joint(q0, q1, v0, v1, duration, inv_duration);
        j += 1;
    }
    cache
}
