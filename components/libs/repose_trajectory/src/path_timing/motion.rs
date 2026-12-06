//! Path-speed motion evaluation and per-span profile planning.

use super::CuPathTimingParams;
use super::Motion;
use super::Phase;
use super::Span;
use super::SpeedLimits;
use super::curve::Curve;
use super::curve::interior;
use crate::parameterize::CuTrajectoryProfile;
use crate::parameterize::cubic_eval;
use crate::parameterize::quintic_eval;
use crate::quintic::polynomial_extrema;

impl Motion {
    /// Path offset, speed and acceleration at `t` seconds into the span.
    pub(super) fn eval(&self, length: f64, duration: f64, t: f64) -> (f64, f64, f64) {
        let (offset, speed, acc, _) = self.eval_jerk(length, duration, t);
        (offset, speed, acc)
    }

    /// Path offset, speed, acceleration and jerk at `t` seconds into the span.
    pub(super) fn eval_jerk(&self, length: f64, duration: f64, t: f64) -> (f64, f64, f64, f64) {
        let tt = duration * duration;
        match *self {
            Motion::Constant { speed } => (speed * t, speed, 0.0, 0.0),
            Motion::Cubic { v0, v1 } => {
                let u = t / duration;
                let (offset, speed) = cubic_eval(u, 0.0, length, v0, v1, duration);
                let a = v0 * duration;
                let b = 3.0 * length - 2.0 * a - v1 * duration;
                let c = -2.0 * length + a + v1 * duration;
                (
                    offset,
                    speed,
                    (2.0 * b + 6.0 * c * u) / tt,
                    6.0 * c / (tt * duration),
                )
            }
            Motion::Quintic { v0, v1 } => {
                let u = t / duration;
                let (offset, speed) = quintic_eval(u, 0.0, length, v0, v1, duration);
                let start = length - v0 * duration;
                let end = (v1 - v0) * duration;
                let a3 = 10.0 * start - 4.0 * end;
                let a4 = -15.0 * start + 7.0 * end;
                let a5 = 6.0 * start - 3.0 * end;
                (
                    offset,
                    speed,
                    u * (6.0 * a3 + u * (12.0 * a4 + 20.0 * a5 * u)) / tt,
                    (6.0 * a3 + u * (24.0 * a4 + 60.0 * a5 * u)) / (tt * duration),
                )
            }
            Motion::Phased { v0, phases } => {
                let mut remaining = t;
                let mut offset = 0.0;
                let mut speed = v0;
                let mut acc = 0.0;
                let mut jerk = 0.0;
                for phase in phases {
                    let tau = remaining.min(phase.duration);
                    offset += speed * tau
                        + 0.5 * phase.acc * tau * tau
                        + phase.jerk * tau * tau * tau / 6.0;
                    speed += phase.acc * tau + 0.5 * phase.jerk * tau * tau;
                    acc = phase.acc + phase.jerk * tau;
                    jerk = phase.jerk;
                    remaining -= tau;
                    if remaining <= 0.0 {
                        break;
                    }
                }
                (offset, speed, acc, jerk)
            }
        }
    }
}

/// Plans move `p` from boundary speeds `(v0, v1)` with its interior limits,
/// then checks the exact joint limits on its transition pieces; `None` when
/// either fails, which lowers the adjacent corner speed.
pub(super) fn plan_span<const N: usize, const CAP: usize>(
    curve: &Curve<'_, N, CAP>,
    s: &[f64; CAP],
    spans: &[Span],
    p: usize,
    (v0, v1): (f64, f64),
    config: &CuPathTimingParams<N>,
) -> Option<(Motion, f64)> {
    let span = spans[p];
    let length = s[span.end] - s[span.start];
    let (motion, duration) = plan(config.timing.profile, length, v0, v1, &span.limits)?;
    let (lo, hi) = interior(spans, p);
    if (lo, hi) == (span.start, span.end) {
        return Some((motion, duration));
    }
    let limits = &config.timing.limits;
    let jerk_limited = config.timing.profile == CuTrajectoryProfile::SCurve;
    let mut piece = span.start;
    // Dense samples of the planned motion; pieces inside the interior are
    // already covered by the span limits.
    const SAMPLES: usize = 512;
    for k in 0..=SAMPLES {
        let t = duration * k as f64 / SAMPLES as f64;
        let (offset, speed, acc, jerk) = motion.eval_jerk(length, duration, t);
        let at = s[span.start] + offset.clamp(0.0, length);
        while piece + 1 < span.end && at > s[piece + 1] {
            piece += 1;
        }
        if piece >= lo && piece < hi {
            continue;
        }
        let (_, slope, curvature) = curve.eval(piece, at - s[piece]);
        for j in 0..N {
            let (_, _, _, _, third) = curve.coefficients(piece, j);
            let velocity = libm::fabs(slope[j] * speed);
            let acceleration = libm::fabs(curvature[j] * speed * speed + slope[j] * acc);
            let joint_jerk = libm::fabs(
                third * speed * speed * speed + 3.0 * curvature[j] * speed * acc + slope[j] * jerk,
            );
            let tolerance = 1.0 + 1e-9;
            if velocity > limits.max_velocities[j].si_value() * tolerance
                || acceleration > limits.acc(j) * tolerance
                || (jerk_limited && joint_jerk > limits.jerk(j) * tolerance)
            {
                return None;
            }
        }
    }
    Some((motion, duration))
}

/// Plans one move of `length` from speed `v0` to `v1`; `None` if the
/// boundary speeds cannot be joined within `limits`.
fn plan(
    profile: CuTrajectoryProfile,
    length: f64,
    v0: f64,
    v1: f64,
    limits: &SpeedLimits,
) -> Option<(Motion, f64)> {
    match profile {
        CuTrajectoryProfile::Trapezoidal => plan_phased(length, v0, v1, limits, f64::INFINITY),
        CuTrajectoryProfile::SCurve => plan_phased(length, v0, v1, limits, limits.jerk),
        CuTrajectoryProfile::Cubic => {
            plan_polynomial(false, length, v0, v1, limits).map(|t| (Motion::Cubic { v0, v1 }, t))
        }
        CuTrajectoryProfile::MinimumJerk => {
            plan_polynomial(true, length, v0, v1, limits).map(|t| (Motion::Quintic { v0, v1 }, t))
        }
    }
}

/// Symmetric velocity change by `dv >= 0`: `(jerk_time, accel_time, peak_acc)`.
/// Infinite jerk gives a constant-acceleration (trapezoidal) ramp.
fn ramp(dv: f64, acc: f64, jerk: f64) -> (f64, f64, f64) {
    if dv <= 0.0 {
        (0.0, 0.0, 0.0)
    } else if !jerk.is_finite() {
        (0.0, dv / acc, acc)
    } else if dv >= acc * acc / jerk {
        (acc / jerk, dv / acc - acc / jerk, acc)
    } else {
        let tj = libm::sqrt(dv / jerk);
        (tj, 0.0, jerk * tj)
    }
}

/// Distance covered by a ramp between two speeds.
fn ramp_distance(from: f64, to: f64, acc: f64, jerk: f64) -> f64 {
    let (tj, ta, _) = ramp(libm::fabs(to - from), acc, jerk);
    0.5 * (from + to) * (2.0 * tj + ta)
}

/// Trapezoidal (`jerk = inf`) or S-curve move: ramp to a peak speed, cruise,
/// ramp to the end speed.
fn plan_phased(
    length: f64,
    v0: f64,
    v1: f64,
    limits: &SpeedLimits,
    jerk: f64,
) -> Option<(Motion, f64)> {
    let acc = limits.acc;
    let distance =
        |peak: f64| ramp_distance(v0, peak, acc, jerk) + ramp_distance(peak, v1, acc, jerk);
    let low = v0.max(v1);
    if low > limits.vel * (1.0 + 1e-9) || distance(low) > length * (1.0 + 1e-12) {
        return None;
    }
    let peak = if distance(limits.vel) <= length {
        limits.vel
    } else {
        let (mut lo, mut hi) = (low, limits.vel);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if distance(mid) <= length {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    };
    if peak <= 0.0 {
        return None;
    }
    let cruise = (length - distance(peak)).max(0.0) / peak;
    let (uj, ua, up) = ramp(peak - v0, acc, jerk);
    let (dj, da, dp) = ramp(peak - v1, acc, jerk);
    let jerk = if jerk.is_finite() { jerk } else { 0.0 };
    let phases = [
        Phase {
            duration: uj,
            jerk,
            acc: 0.0,
        },
        Phase {
            duration: ua,
            jerk: 0.0,
            acc: up,
        },
        Phase {
            duration: uj,
            jerk: -jerk,
            acc: up,
        },
        Phase {
            duration: cruise,
            jerk: 0.0,
            acc: 0.0,
        },
        Phase {
            duration: dj,
            jerk: -jerk,
            acc: 0.0,
        },
        Phase {
            duration: da,
            jerk: 0.0,
            acc: -dp,
        },
        Phase {
            duration: dj,
            jerk,
            acc: -dp,
        },
    ];
    let duration = 2.0 * uj + ua + cruise + 2.0 * dj + da;
    Some((Motion::Phased { v0, phases }, duration))
}

/// Shortest duration for a cubic or quintic Hermite move whose speed stays
/// within `[0, vel]` and acceleration within `acc`.
fn plan_polynomial(
    quintic: bool,
    length: f64,
    v0: f64,
    v1: f64,
    limits: &SpeedLimits,
) -> Option<f64> {
    let fits = |t: f64| {
        let (high, low, acc) = polynomial_extrema(quintic, length, v0, v1, t);
        high <= limits.vel * (1.0 + 1e-9) && acc <= limits.acc * (1.0 + 1e-9) && low >= 0.0
    };
    let mut t = length / limits.vel;
    let mut found = None;
    for _ in 0..400 {
        if fits(t) {
            found = Some(t);
            break;
        }
        t *= 1.05;
    }
    let mut hi = found?;
    let mut lo = hi / 1.05;
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        if fits(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Some(hi)
}
