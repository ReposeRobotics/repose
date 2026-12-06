//! Jerk-limited 7-segment S-curve timing and evaluation cache.

use super::CuJointTrajectoryLimits;
use super::trapezoid::TrapezoidJointCache;
use super::trapezoid::joint_profile_duration;
use repose_kinematics::CuJointPosition;

/// Jerk-limited S-curve traversal time for one joint displacement.
///
/// With infinite jerk this is exactly the trapezoidal time; with finite jerk
/// it is the symmetric 7-segment duration from [`scurve_shape`].
pub(super) fn scurve_joint_duration(
    distance: f64,
    max_vel: f64,
    max_acc: f64,
    max_jerk: f64,
) -> f64 {
    if distance <= 0.0 {
        return 0.0;
    }
    if !max_jerk.is_finite() {
        return joint_profile_duration(distance, max_vel, max_acc);
    }
    let (jerk_time, accel_time, cruise_time) = scurve_shape(distance, max_vel, max_acc, max_jerk);
    4.0 * jerk_time + 2.0 * accel_time + cruise_time
}

/// Solves the symmetric rest-to-rest 7-segment S-curve phase durations.
///
/// Returns `(jerk_time, accel_time, cruise_time)` for the phase sequence
/// `+J, 0, -J, cruise, -J, 0, +J`. Assumes `distance > 0` with finite
/// positive limits. Peak velocity, acceleration, and jerk never exceed the
/// given bounds: full limits are reached only when the displacement admits
/// them, otherwise the cruise, the constant-acceleration phase, and finally
/// the jerk time shrink in that order.
pub(super) fn scurve_shape(
    distance: f64,
    max_vel: f64,
    max_acc: f64,
    max_jerk: f64,
) -> (f64, f64, f64) {
    let jerk_full = max_acc / max_jerk;
    let accel_full = max_vel / max_acc - jerk_full;
    if accel_full >= 0.0 {
        let reach = max_vel * (accel_full + 2.0 * jerk_full);
        if distance >= reach {
            return (jerk_full, accel_full, (distance - reach) / max_vel);
        }
        let discriminant = jerk_full * jerk_full + 4.0 * distance / max_acc;
        let accel = 0.5 * (libm::sqrt(discriminant) - 3.0 * jerk_full);
        if accel >= 0.0 {
            return (jerk_full, accel, 0.0);
        }
        return (libm::cbrt(distance / (2.0 * max_jerk)), 0.0, 0.0);
    }
    let jerk = libm::sqrt(max_vel / max_jerk);
    if distance >= 2.0 * max_vel * jerk {
        return (jerk, 0.0, distance / max_vel - 2.0 * jerk);
    }
    (libm::cbrt(distance / (2.0 * max_jerk)), 0.0, 0.0)
}

/// S-curve segment duration synchronized across joints.
pub(super) fn scurve_segment_duration<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
) -> f64 {
    let mut duration = 0.0;
    let mut j = 0;
    while j < N {
        let distance = (to[j].si_value() - from[j].si_value()).abs();
        let leg = scurve_joint_duration(
            distance,
            limits.max_velocities[j].si_value(),
            limits.acc(j),
            limits.jerk(j),
        );
        if leg > duration {
            duration = leg;
        }
        j += 1;
    }
    duration
}

/// Precomputed per-joint parameters for a finite-jerk S-curve segment.
///
/// Exploits exact symmetry around `total / 2`: the decelerating phases mirror
/// the accelerating half (`p(T - r) = D - p(r)`, `v(T - r) = v(r)`), allowing
/// O(1) division-free evaluation at every sample.
#[derive(Clone, Copy)]
pub(super) struct FiniteSCurveCache {
    start: f64,
    sign: f64,
    distance: f64,
    scale: f64,
    max_jerk: f64,
    jerk_sixth: f64,
    a_peak: f64,
    t1: f64,
    t2: f64,
    t3: f64,
    t4: f64,
    total: f64,
    p1: f64,
    v1: f64,
    p2: f64,
    v2: f64,
    p3: f64,
    v_peak: f64,
}

impl FiniteSCurveCache {
    fn unscaled(start: f64, displacement: f64, max_vel: f64, max_acc: f64, max_jerk: f64) -> Self {
        let distance = displacement.abs();
        let sign = if displacement >= 0.0 { 1.0 } else { -1.0 };
        let (jerk_time, accel_time, cruise_time) =
            scurve_shape(distance, max_vel, max_acc, max_jerk);
        let jerk_sixth = max_jerk / 6.0;
        let t1 = jerk_time;
        let t2 = jerk_time + accel_time;
        let t3 = 2.0 * jerk_time + accel_time;
        let t4 = t3 + cruise_time;
        let total = 4.0 * jerk_time + 2.0 * accel_time + cruise_time;
        let a_peak = max_jerk * jerk_time;
        let tj2 = jerk_time * jerk_time;
        let v1 = 0.5 * max_jerk * tj2;
        let p1 = jerk_sixth * tj2 * jerk_time;
        let v2 = v1 + a_peak * accel_time;
        let p2 = p1 + v1 * accel_time + 0.5 * a_peak * accel_time * accel_time;
        let v_peak = v2 + a_peak * jerk_time - 0.5 * max_jerk * tj2;
        let p3 = p2 + v2 * jerk_time + 0.5 * a_peak * tj2 - jerk_sixth * tj2 * jerk_time;
        Self {
            start,
            sign,
            distance,
            scale: 0.0,
            max_jerk,
            jerk_sixth,
            a_peak,
            t1,
            t2,
            t3,
            t4,
            total,
            p1,
            v1,
            p2,
            v2,
            p3,
            v_peak,
        }
    }

    /// Evaluates the accelerating half (`0 <= r <= t3`) from precomputed phase
    /// boundaries.
    #[inline]
    fn eval_half(&self, r: f64) -> (f64, f64) {
        if r < self.t1 {
            let r2 = r * r;
            (self.jerk_sixth * r2 * r, 0.5 * self.max_jerk * r2)
        } else if r < self.t2 {
            let s = r - self.t1;
            (
                self.p1 + self.v1 * s + 0.5 * self.a_peak * s * s,
                self.v1 + self.a_peak * s,
            )
        } else {
            let s = r - self.t2;
            let s2 = s * s;
            (
                self.p2 + self.v2 * s + 0.5 * self.a_peak * s2 - self.jerk_sixth * s2 * s,
                self.v2 + self.a_peak * s - 0.5 * self.max_jerk * s2,
            )
        }
    }

    #[inline]
    fn eval(&self, tau: f64) -> (f64, f64) {
        if self.distance <= 0.0 || self.scale <= 0.0 {
            return (self.start, 0.0);
        }
        let offset = tau * self.scale;
        if offset <= 0.0 {
            return (self.start, 0.0);
        }
        if offset >= self.total {
            return (self.start + self.sign * self.distance, 0.0);
        }
        let (pos_off, vel) = if offset < self.t3 {
            self.eval_half(offset)
        } else if offset < self.t4 {
            (self.p3 + self.v_peak * (offset - self.t3), self.v_peak)
        } else {
            let (pos_r, vel_r) = self.eval_half(self.total - offset);
            (self.distance - pos_r, vel_r)
        };
        (
            self.start + self.sign * pos_off,
            self.sign * (vel * self.scale),
        )
    }
}

/// Precomputed per-joint parameters for an S-curve segment.
///
/// Joints with an infinite jerk limit reuse [`TrapezoidJointCache`] directly.
#[derive(Clone, Copy)]
pub(super) enum SCurveJointCache {
    Idle { start: f64 },
    Finite(FiniteSCurveCache),
    Trapezoid(TrapezoidJointCache),
}

impl SCurveJointCache {
    pub(super) const IDLE: Self = Self::Idle { start: 0.0 };

    #[inline]
    pub(super) fn eval(&self, tau: f64) -> (f64, f64) {
        match *self {
            Self::Idle { start } => (start, 0.0),
            Self::Trapezoid(ref trap) => trap.eval(tau),
            Self::Finite(ref finite) => finite.eval(tau),
        }
    }
}

/// Builds the S-curve per-joint cache and returns `(effective_duration, cache)`.
///
/// When `fixed_duration` is `None`, the synchronized segment duration is
/// derived from the same pass without recomputing `scurve_shape`.
pub(super) fn build_scurve_cache<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
    fixed_duration: Option<f64>,
) -> (f64, [SCurveJointCache; N]) {
    let mut cache = [SCurveJointCache::IDLE; N];
    let mut derived = 0.0;
    let mut j = 0;
    while j < N {
        let start = from[j].si_value();
        let displacement = to[j].si_value() - start;
        let own = if displacement.abs() <= 0.0 {
            cache[j] = SCurveJointCache::Idle { start };
            0.0
        } else {
            let max_vel = limits.max_velocities[j].si_value();
            let max_acc = limits.acc(j);
            let max_jerk = limits.jerk(j);
            if !max_jerk.is_finite() {
                let trap = TrapezoidJointCache::unscaled(start, displacement, max_vel, max_acc);
                let total = trap.total;
                cache[j] = SCurveJointCache::Trapezoid(trap);
                total
            } else {
                let finite =
                    FiniteSCurveCache::unscaled(start, displacement, max_vel, max_acc, max_jerk);
                let total = finite.total;
                cache[j] = SCurveJointCache::Finite(finite);
                total
            }
        };
        if own > derived {
            derived = own;
        }
        j += 1;
    }
    let effective = fixed_duration.unwrap_or(derived);
    if effective > 0.0 {
        let mut j = 0;
        while j < N {
            match &mut cache[j] {
                SCurveJointCache::Idle { .. } => {}
                SCurveJointCache::Finite(finite) => {
                    finite.scale = finite.total / effective;
                }
                SCurveJointCache::Trapezoid(trap) => {
                    trap.scale = trap.total / effective;
                }
            }
            j += 1;
        }
    }
    (effective, cache)
}
