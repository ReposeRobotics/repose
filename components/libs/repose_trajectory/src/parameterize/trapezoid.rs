//! Trapezoidal (and triangular) velocity profile timing and evaluation cache.

use super::CuJointTrajectoryLimits;
use repose_kinematics::CuJointPosition;

/// Trapezoidal (or triangular) traversal time for one joint displacement.
pub(super) fn joint_profile_duration(distance: f64, max_vel: f64, max_acc: f64) -> f64 {
    if distance <= 0.0 {
        return 0.0;
    }
    let accel_time = max_vel / max_acc;
    if distance >= max_vel * accel_time {
        distance / max_vel + accel_time
    } else {
        2.0 * libm::sqrt(distance / max_acc)
    }
}

/// Segment duration synchronized across joints (slowest joint dominates).
pub(super) fn segment_duration<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
) -> f64 {
    let mut duration = 0.0;
    let mut j = 0;
    while j < N {
        let distance = (to[j].si_value() - from[j].si_value()).abs();
        let leg =
            joint_profile_duration(distance, limits.max_velocities[j].si_value(), limits.acc(j));
        if leg > duration {
            duration = leg;
        }
        j += 1;
    }
    duration
}

/// Precomputed per-joint parameters for a trapezoidal (or triangular) segment.
///
/// Triangular profiles set `accel_time = cruise_end = half` so the cruise
/// branch is never entered while keeping the evaluation branchless between
/// trapezoidal and triangular shapes.
#[derive(Clone, Copy)]
pub(super) struct TrapezoidJointCache {
    start: f64,
    sign: f64,
    distance: f64,
    pub(super) scale: f64,
    max_vel: f64,
    max_acc: f64,
    half_acc: f64,
    accel_time: f64,
    cruise_end: f64,
    pub(super) total: f64,
    accel_distance: f64,
}

impl TrapezoidJointCache {
    pub(super) const IDLE: Self = Self {
        start: 0.0,
        sign: 1.0,
        distance: 0.0,
        scale: 0.0,
        max_vel: 0.0,
        max_acc: 0.0,
        half_acc: 0.0,
        accel_time: 0.0,
        cruise_end: 0.0,
        total: 0.0,
        accel_distance: 0.0,
    };

    /// Computes unscaled trapezoidal/triangular parameters (`scale` is set
    /// once the synchronized or fixed segment duration is known).
    pub(super) fn unscaled(start: f64, displacement: f64, max_vel: f64, max_acc: f64) -> Self {
        let distance = displacement.abs();
        let sign = if displacement >= 0.0 { 1.0 } else { -1.0 };
        if distance <= 0.0 {
            return Self {
                start,
                sign,
                ..Self::IDLE
            };
        }
        let accel_time = max_vel / max_acc;
        let half_acc = 0.5 * max_acc;
        if distance >= max_vel * accel_time {
            let cruise = distance / max_vel - accel_time;
            let total = distance / max_vel + accel_time;
            let accel_distance = 0.5 * max_vel * accel_time;
            Self {
                start,
                sign,
                distance,
                scale: 0.0,
                max_vel,
                max_acc,
                half_acc,
                accel_time,
                cruise_end: accel_time + cruise,
                total,
                accel_distance,
            }
        } else {
            let half = libm::sqrt(distance / max_acc);
            let total = 2.0 * half;
            Self {
                start,
                sign,
                distance,
                scale: 0.0,
                max_vel: 0.0,
                max_acc,
                half_acc,
                accel_time: half,
                cruise_end: half,
                total,
                accel_distance: 0.0,
            }
        }
    }

    #[inline]
    pub(super) fn eval(&self, tau: f64) -> (f64, f64) {
        if self.distance <= 0.0 || self.scale <= 0.0 {
            return (self.start, 0.0);
        }
        let offset = tau * self.scale;
        let (pos_off, vel) = if offset <= 0.0 {
            (0.0, 0.0)
        } else if offset < self.accel_time {
            (self.half_acc * offset * offset, self.max_acc * offset)
        } else if offset < self.cruise_end {
            (
                self.accel_distance + self.max_vel * (offset - self.accel_time),
                self.max_vel,
            )
        } else if offset < self.total {
            let remaining = self.total - offset;
            (
                self.distance - self.half_acc * remaining * remaining,
                self.max_acc * remaining,
            )
        } else {
            (self.distance, 0.0)
        };
        (
            self.start + self.sign * pos_off,
            self.sign * (vel * self.scale),
        )
    }
}

/// Builds the trapezoidal per-joint cache and returns `(effective_duration, cache)`.
///
/// When `fixed_duration` is `None`, the synchronized segment duration is
/// derived from the same pass without recomputing per-joint shapes.
pub(super) fn build_trapezoidal_cache<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
    fixed_duration: Option<f64>,
) -> (f64, [TrapezoidJointCache; N]) {
    let mut cache = [TrapezoidJointCache::IDLE; N];
    let mut derived = 0.0;
    let mut j = 0;
    while j < N {
        let start = from[j].si_value();
        let displacement = to[j].si_value() - start;
        let entry = TrapezoidJointCache::unscaled(
            start,
            displacement,
            limits.max_velocities[j].si_value(),
            limits.acc(j),
        );
        if entry.total > derived {
            derived = entry.total;
        }
        cache[j] = entry;
        j += 1;
    }
    let effective = fixed_duration.unwrap_or(derived);
    if effective > 0.0 {
        let mut j = 0;
        while j < N {
            cache[j].scale = cache[j].total / effective;
            j += 1;
        }
    }
    (effective, cache)
}
