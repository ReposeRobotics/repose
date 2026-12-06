//! Monotonic segment cursor and stack-allocated per-segment evaluation cache.

use super::CuJointTrajectoryLimits;
use super::CuTimingOverrides;
use super::CuTrajectoryProfile;
use super::cubic::CubicJointCache;
use super::cubic::build_cubic_cache;
use super::quintic::QuinticJointCache;
use super::quintic::build_quintic_cache;
use super::scurve::SCurveJointCache;
use super::scurve::build_scurve_cache;
use super::segment_minimum;
use super::trapezoid::TrapezoidJointCache;
use super::trapezoid::build_trapezoidal_cache;
use cu29::units::si::time::second;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

/// Stack-allocated per-segment parameter cache for all `N` joints.
enum SegmentCache<const N: usize> {
    Trapezoidal([TrapezoidJointCache; N]),
    SCurve([SCurveJointCache; N]),
    MinimumJerk([QuinticJointCache; N]),
    Cubic([CubicJointCache; N]),
}

impl<const N: usize> SegmentCache<N> {
    fn empty(profile: CuTrajectoryProfile) -> Self {
        match profile {
            CuTrajectoryProfile::Trapezoidal => Self::Trapezoidal([TrapezoidJointCache::IDLE; N]),
            CuTrajectoryProfile::SCurve => Self::SCurve([SCurveJointCache::IDLE; N]),
            CuTrajectoryProfile::MinimumJerk => Self::MinimumJerk([QuinticJointCache::ZERO; N]),
            CuTrajectoryProfile::Cubic => Self::Cubic([CubicJointCache::ZERO; N]),
        }
    }
}

/// Monotonic segment cursor with a stack-allocated per-segment evaluation cache.
///
/// Advances forward as resampling time `t` increases, matching the exact
/// boundary and zero-duration semantics of scanning from segment `0` while
/// computing each segment's parameters only once on entry.
pub(super) struct SegmentCursor<'a, const N: usize> {
    waypoints: &'a [[CuJointPosition; N]],
    limits: &'a CuJointTrajectoryLimits<N>,
    profile: CuTrajectoryProfile,
    timing: &'a CuTimingOverrides<'a, N>,
    all_zero_via: bool,
    last: usize,
    seg: usize,
    start: f64,
    duration: f64,
    end: f64,
    inv_duration: f64,
    cached_seg: Option<usize>,
    cache: SegmentCache<N>,
}

impl<'a, const N: usize> SegmentCursor<'a, N> {
    pub(super) fn new(
        waypoints: &'a [[CuJointPosition; N]],
        limits: &'a CuJointTrajectoryLimits<N>,
        profile: CuTrajectoryProfile,
        timing: &'a CuTimingOverrides<'a, N>,
        all_zero_via: bool,
        first_duration: f64,
    ) -> Self {
        let inv_duration = if first_duration > 0.0 {
            1.0 / first_duration
        } else {
            0.0
        };
        Self {
            waypoints,
            limits,
            profile,
            timing,
            all_zero_via,
            last: waypoints.len() - 1,
            seg: 0,
            start: 0.0,
            duration: first_duration,
            end: first_duration,
            inv_duration,
            cached_seg: None,
            cache: SegmentCache::empty(profile),
        }
    }

    fn step_to(&mut self, seg: usize) {
        self.seg = seg;
        match self.timing.segment_durations {
            Some(fixed) => {
                self.duration = fixed[seg].get::<second>();
            }
            None => match self.profile {
                CuTrajectoryProfile::Trapezoidal => {
                    let (duration, cache) = build_trapezoidal_cache(
                        &self.waypoints[seg],
                        &self.waypoints[seg + 1],
                        self.limits,
                        None,
                    );
                    self.duration = duration;
                    self.cache = SegmentCache::Trapezoidal(cache);
                    self.cached_seg = Some(seg);
                }
                CuTrajectoryProfile::SCurve => {
                    let (duration, cache) = build_scurve_cache(
                        &self.waypoints[seg],
                        &self.waypoints[seg + 1],
                        self.limits,
                        None,
                    );
                    self.duration = duration;
                    self.cache = SegmentCache::SCurve(cache);
                    self.cached_seg = Some(seg);
                }
                CuTrajectoryProfile::MinimumJerk | CuTrajectoryProfile::Cubic => {
                    self.duration = segment_minimum(
                        &self.waypoints[seg],
                        &self.waypoints[seg + 1],
                        self.limits,
                        self.profile,
                        self.all_zero_via,
                    );
                }
            },
        }
        self.end = self.start + self.duration;
        self.inv_duration = if self.duration > 0.0 {
            1.0 / self.duration
        } else {
            0.0
        };
    }

    fn populate_cache(&mut self) {
        let seg = self.seg;
        let from = &self.waypoints[seg];
        let to = &self.waypoints[seg + 1];
        self.cache = match self.profile {
            CuTrajectoryProfile::Trapezoidal => {
                let (_, cache) =
                    build_trapezoidal_cache(from, to, self.limits, Some(self.duration));
                SegmentCache::Trapezoidal(cache)
            }
            CuTrajectoryProfile::SCurve => {
                let (_, cache) = build_scurve_cache(from, to, self.limits, Some(self.duration));
                SegmentCache::SCurve(cache)
            }
            CuTrajectoryProfile::MinimumJerk => SegmentCache::MinimumJerk(build_quintic_cache(
                from,
                to,
                seg,
                self.duration,
                self.inv_duration,
                self.timing,
            )),
            CuTrajectoryProfile::Cubic => SegmentCache::Cubic(build_cubic_cache(
                from,
                to,
                seg,
                self.duration,
                self.inv_duration,
                self.timing,
            )),
        };
        self.cached_seg = Some(seg);
    }

    /// Advances the cursor to the segment containing monotonic time `t` and
    /// evaluates every joint from the per-segment cache.
    pub(super) fn eval_at(&mut self, t: f64) -> ([CuJointPosition; N], [CuJointVelocity; N]) {
        while self.seg + 1 < self.last && t >= self.end {
            self.start += self.duration;
            self.step_to(self.seg + 1);
        }
        if self.cached_seg != Some(self.seg) {
            self.populate_cache();
        }
        let reference = &self.waypoints[0];
        let tau = (t - self.start).clamp(0.0, self.duration);
        let mut positions = [CuJointPosition::Fixed; N];
        let mut velocities = [CuJointVelocity::Fixed; N];
        match &self.cache {
            SegmentCache::Trapezoidal(joints) => {
                let mut j = 0;
                while j < N {
                    let (pos, vel) = joints[j].eval(tau);
                    positions[j] = reference[j].with_si_value(pos);
                    velocities[j] = CuJointVelocity::from_coordinate(reference[j], vel);
                    j += 1;
                }
            }
            SegmentCache::SCurve(joints) => {
                let mut j = 0;
                while j < N {
                    let (pos, vel) = joints[j].eval(tau);
                    positions[j] = reference[j].with_si_value(pos);
                    velocities[j] = CuJointVelocity::from_coordinate(reference[j], vel);
                    j += 1;
                }
            }
            SegmentCache::MinimumJerk(joints) => {
                let u = if self.duration > 0.0 {
                    (tau * self.inv_duration).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let u2 = u * u;
                let u3 = u2 * u;
                let u4 = u3 * u;
                let u5 = u4 * u;
                let mut j = 0;
                while j < N {
                    let (pos, vel) = joints[j].eval(u, u2, u3, u4, u5);
                    positions[j] = reference[j].with_si_value(pos);
                    velocities[j] = CuJointVelocity::from_coordinate(reference[j], vel);
                    j += 1;
                }
            }
            SegmentCache::Cubic(joints) => {
                let u = if self.duration > 0.0 {
                    (tau * self.inv_duration).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let u2 = u * u;
                let u3 = u2 * u;
                let mut j = 0;
                while j < N {
                    let (pos, vel) = joints[j].eval(u, u2, u3);
                    positions[j] = reference[j].with_si_value(pos);
                    velocities[j] = CuJointVelocity::from_coordinate(reference[j], vel);
                    j += 1;
                }
            }
        }
        (positions, velocities)
    }
}
