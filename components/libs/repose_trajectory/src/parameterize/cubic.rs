//! Cubic Hermite polynomial profile timing and evaluation cache.

use super::CuJointTrajectoryLimits;
use super::CuTimingOverrides;
use repose_kinematics::CuJointPosition;

/// Rest-to-rest cubic traversal time for one joint displacement: the
/// trapezoidal time, stretched to `1.5 * distance / max_vel` when the cubic
/// peak would otherwise exceed the velocity limit (`distance > 2 v^2 / a`).
fn cubic_joint_duration(distance: f64, max_vel: f64, max_acc: f64) -> f64 {
    if distance <= 0.0 {
        return 0.0;
    }
    let accel_time = max_vel / max_acc;
    if distance >= max_vel * accel_time {
        let cruise = distance / max_vel;
        (cruise + accel_time).max(1.5 * cruise)
    } else {
        // Triangular: 2 * sqrt(d / a) <= d / v + v / a, and the cubic peak
        // 1.5 * d / T stays below v whenever d < 2 v^2 / a.
        2.0 * libm::sqrt(distance / max_acc)
    }
}

/// Evaluates a cubic Hermite segment at normalized time `u`.
///
/// Interpolates `q(0) = q0`, `q(1) = q1` with endpoint velocities `v0`, `v1`
/// (SI units per second). Positions and velocities are absolute SI values.
///
/// Shared with the Cartesian path timing.
pub(crate) fn cubic_eval(u: f64, q0: f64, q1: f64, v0: f64, v1: f64, duration: f64) -> (f64, f64) {
    if duration <= 0.0 {
        return (q0, v0);
    }
    let u2 = u * u;
    let u3 = u2 * u;
    let h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    let h10 = u3 - 2.0 * u2 + u;
    let h01 = -2.0 * u3 + 3.0 * u2;
    let h11 = u3 - u2;
    let position = h00 * q0 + h10 * duration * v0 + h01 * q1 + h11 * duration * v1;
    let dh00 = 6.0 * u2 - 6.0 * u;
    let dh10 = 3.0 * u2 - 4.0 * u + 1.0;
    let dh01 = -6.0 * u2 + 6.0 * u;
    let dh11 = 3.0 * u2 - 2.0 * u;
    let velocity = (dh00 * q0 + dh10 * duration * v0 + dh01 * q1 + dh11 * duration * v1) / duration;
    (position, velocity)
}

/// Rest-to-rest cubic Hermite segment duration synchronized across joints.
///
/// A rest-to-rest cubic peaks at `1.5 * distance / duration` mid-segment, so
/// the trapezoidal minimum alone exceeds the velocity limit once a joint
/// travels more than `2 * v^2 / a`. The duration is the trapezoidal minimum,
/// stretched just enough to keep that peak at the velocity limit.
pub(super) fn cubic_segment_duration<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
) -> f64 {
    let mut duration = 0.0;
    let mut j = 0;
    while j < N {
        let distance = (to[j].si_value() - from[j].si_value()).abs();
        let leg =
            cubic_joint_duration(distance, limits.max_velocities[j].si_value(), limits.acc(j));
        if leg > duration {
            duration = leg;
        }
        j += 1;
    }
    duration
}

/// Precomputed per-joint polynomial coefficients for a cubic Hermite segment.
#[derive(Clone, Copy)]
pub(super) struct CubicJointCache {
    q0: f64,
    v0: f64,
    v0_dur: f64,
    a2: f64,
    a3: f64,
    d2: f64,
    d3: f64,
}

impl CubicJointCache {
    pub(super) const ZERO: Self = Self {
        q0: 0.0,
        v0: 0.0,
        v0_dur: 0.0,
        a2: 0.0,
        a3: 0.0,
        d2: 0.0,
        d3: 0.0,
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
        let v1_dur = v1 * duration;
        let a2 = 3.0 * distance - 2.0 * v0_dur - v1_dur;
        let a3 = -2.0 * distance + v0_dur + v1_dur;
        Self {
            q0,
            v0,
            v0_dur,
            a2,
            a3,
            d2: 2.0 * a2 * inv_duration,
            d3: 3.0 * a3 * inv_duration,
        }
    }

    #[inline]
    pub(super) fn eval(&self, u: f64, u2: f64, u3: f64) -> (f64, f64) {
        let position = self.q0 + self.v0_dur * u + self.a2 * u2 + self.a3 * u3;
        let velocity = self.v0 + (self.d2 * u + self.d3 * u2);
        (position, velocity)
    }
}

/// Builds the cubic Hermite polynomial cache for segment `seg`.
pub(super) fn build_cubic_cache<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    seg: usize,
    duration: f64,
    inv_duration: f64,
    timing: &CuTimingOverrides<'_, N>,
) -> [CubicJointCache; N] {
    let mut cache = [CubicJointCache::ZERO; N];
    let mut j = 0;
    while j < N {
        let q0 = from[j].si_value();
        let q1 = to[j].si_value();
        let (v0, v1) = match timing.waypoint_velocities {
            Some(vias) => (vias[seg][j].si_value(), vias[seg + 1][j].si_value()),
            None => (0.0, 0.0),
        };
        cache[j] = CubicJointCache::from_joint(q0, q1, v0, v1, duration, inv_duration);
        j += 1;
    }
    cache
}
