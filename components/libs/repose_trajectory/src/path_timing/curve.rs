//! Natural cubic spline `q(s)` and span geometry/speed-cap helpers.

use super::Motion;
use super::Span;
use crate::cartesian_blend::CuCartesianPathPoint;
use crate::parameterize::CuJointTrajectoryLimits;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

/// Time at which `motion` reaches path offset `target`; the motion's offset
/// never decreases, so bisection converges to the first crossing.
pub(super) fn crossing_time(motion: &Motion, length: f64, duration: f64, target: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, duration);
    for _ in 0..64 {
        let mid = 0.5 * (lo + hi);
        if motion.eval(length, duration, mid).0 < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hi
}

/// Zone corner owning piece `i`: the zone of either end knot, extended by
/// one piece before the zone entry, where the spline already bends.
pub(super) fn corner_of<const N: usize>(
    points: &[CuCartesianPathPoint<N>],
    i: usize,
) -> Option<usize> {
    let zone = |k: usize| points.get(k).and_then(|p| p.zone).map(|z| z.waypoint);
    zone(i + 1)
        .or_else(|| zone(i).filter(|_| !points[i + 1].stop))
        .or_else(|| zone(i + 2).filter(|_| !points[i].stop))
}

/// Path-speed caps `(move, corner)` of one piece from its derivative bounds.
///
/// A move keeps half the acceleration and a third of the jerk budget for the
/// curvature terms; a corner at constant speed spends them all there.
pub(super) fn speed_caps<const N: usize>(
    (slope, curvature, third): &([f64; N], [f64; N], [f64; N]),
    limits: &CuJointTrajectoryLimits<N>,
    first: &[CuJointPosition; N],
    scurve: bool,
) -> (f64, f64) {
    let mut move_cap = f64::INFINITY;
    let mut corner_cap = f64::INFINITY;
    for j in 0..N {
        if matches!(first[j], CuJointPosition::Fixed) {
            continue;
        }
        let v = limits.max_velocities[j].si_value();
        let a = limits.acc(j);
        let jmax = limits.jerk(j);
        if slope[j] > 1e-300 {
            move_cap = move_cap.min(v / slope[j]);
            corner_cap = corner_cap.min(v / slope[j]);
        }
        if curvature[j] > 1e-300 {
            move_cap = move_cap.min(libm::sqrt(a / (2.0 * curvature[j])));
            corner_cap = corner_cap.min(libm::sqrt(a / curvature[j]));
        }
        if scurve && jmax.is_finite() && third[j] > 1e-300 {
            move_cap = move_cap.min(libm::cbrt(jmax / (3.0 * third[j])));
            corner_cap = corner_cap.min(libm::cbrt(jmax / third[j]));
        }
    }
    (move_cap, corner_cap)
}

/// Pieces of a move next to a corner that are excluded from the move's
/// constant speed limits and checked against the exact joint limits instead.
///
/// The C2 spline smooths the curvature jump between a straight line and a
/// zone arc; its third derivative decays by roughly a factor of four per
/// knot into the line. Taking those pieces into the move's worst-case bounds
/// would cap the speed of the whole straight move, although the profile is
/// still near the corner speed while crossing them.
const TRANSITION_PIECES: usize = 4;

/// Piece range of span `p` that sets its speed limits: the move without its
/// transition pieces next to a corner (the whole span when that leaves
/// nothing).
pub(super) fn interior(spans: &[Span], p: usize) -> (usize, usize) {
    let span = spans[p];
    if span.corner.is_some() {
        return (span.start, span.end);
    }
    let mut lo = span.start;
    let mut hi = span.end;
    if p > 0 && spans[p - 1].corner.is_some() {
        lo += TRANSITION_PIECES;
    }
    if p + 1 < spans.len() && spans[p + 1].corner.is_some() {
        hi = hi.saturating_sub(TRANSITION_PIECES);
    }
    if lo < hi {
        (lo, hi)
    } else {
        (span.start, span.end)
    }
}

/// Sets the speed of the corner run containing span `p`.
pub(super) fn set_run_speed(spans: &mut [Span], p: usize, speed: f64) {
    let mut first = p;
    while first > 0 && spans[first - 1].corner.is_some() {
        first -= 1;
    }
    let mut last = p;
    while last + 1 < spans.len() && spans[last + 1].corner.is_some() {
        last += 1;
    }
    for span in &mut spans[first..=last] {
        span.speed = speed;
    }
}

/// Boundary path speeds of span `p`: corner speed next to a corner, zero at stops.
pub(super) fn boundary_speeds(spans: &[Span], p: usize) -> (f64, f64) {
    if spans[p].corner.is_some() {
        return (spans[p].speed, spans[p].speed);
    }
    let v0 = if p > 0 && spans[p - 1].corner.is_some() {
        spans[p - 1].speed
    } else {
        0.0
    };
    let v1 = if p + 1 < spans.len() && spans[p + 1].corner.is_some() {
        spans[p + 1].speed
    } else {
        0.0
    };
    (v0, v1)
}

/// Path-parameter step between two knots: joint-space arc length weighted
/// by the speed limits, so constant path speed means constant joint speed
/// and curvature contributes no tangential acceleration.
pub(super) fn step<const N: usize>(
    a: &[CuJointPosition; N],
    b: &[CuJointPosition; N],
    limits: &CuJointTrajectoryLimits<N>,
) -> f64 {
    let mut sum = 0.0_f64;
    for j in 0..N {
        if !matches!(a[j], CuJointPosition::Fixed) {
            let d = (b[j].si_value() - a[j].si_value()) / limits.max_velocities[j].si_value();
            sum += d * d;
        }
    }
    libm::sqrt(sum)
}

/// Joint state of one sample: positions, velocities and accelerations.
pub(super) type JointState<const N: usize> = (
    [CuJointPosition; N],
    [CuJointVelocity; N],
    [CuJointAcceleration; N],
);

/// Joint state from path derivatives: `v = q'·ds/dt`, `a = q''·(ds/dt)² + q'·d2s/dt2`.
pub(super) fn joint_state<const N: usize>(
    q: [CuJointPosition; N],
    slope: [f64; N],
    curvature: [f64; N],
    speed: f64,
    acc: f64,
) -> JointState<N> {
    (
        q,
        core::array::from_fn(|j| CuJointVelocity::from_coordinate(q[j], slope[j] * speed)),
        core::array::from_fn(|j| {
            CuJointAcceleration::from_coordinate(
                q[j],
                curvature[j] * speed * speed + slope[j] * acc,
            )
        }),
    )
}

/// Second derivatives `d2q/ds2` at the knots of the natural cubic spline
/// through the path, solved with the Thomas algorithm on const-sized scratch.
///
/// Exact stops pin the curvature to zero, which decouples the path into
/// rest-to-rest runs; path speed and acceleration vanish at a stop, so the
/// curvature jump there never reaches the joint motion.
pub(super) fn spline_curvatures<const N: usize, const CAP: usize>(
    points: &[CuCartesianPathPoint<N>],
    s: &[f64; CAP],
) -> [[f64; N]; CAP] {
    let count = points.len();
    let mut curvatures = [[0.0_f64; N]; CAP];
    let mut upper = [0.0_f64; CAP];
    let mut rhs = [0.0_f64; CAP];
    for (j, _) in points[0].positions.iter().enumerate() {
        let y = |i: usize| points[i].positions[j].si_value();
        for i in 0..count {
            if i == 0 || i + 1 == count || points[i].stop {
                upper[i] = 0.0;
                rhs[i] = 0.0;
                continue;
            }
            let (h0, h1) = (s[i] - s[i - 1], s[i + 1] - s[i]);
            let diagonal = 2.0 * (h0 + h1) - h0 * upper[i - 1];
            let slopes = (y(i + 1) - y(i)) / h1 - (y(i) - y(i - 1)) / h0;
            upper[i] = h1 / diagonal;
            rhs[i] = (6.0 * slopes - h0 * rhs[i - 1]) / diagonal;
        }
        let mut next = 0.0;
        for i in (0..count).rev() {
            next = rhs[i] - upper[i] * next;
            curvatures[i][j] = next;
        }
    }
    curvatures
}

/// The C2 natural cubic spline `q(s)` through the path knots.
pub(super) struct Curve<'a, const N: usize, const CAP: usize> {
    pub(super) points: &'a [CuCartesianPathPoint<N>],
    pub(super) s: &'a [f64; CAP],
    pub(super) curvatures: &'a [[f64; N]; CAP],
}

impl<const N: usize, const CAP: usize> Curve<'_, N, CAP> {
    /// Cubic of piece `i`, joint `j`, in the offset `t` from its start:
    /// `(h, y0, b, m0, d)` with `q = y0 + b·t + m0·t²/2 + d·t³/6`.
    pub(super) fn coefficients(&self, i: usize, j: usize) -> (f64, f64, f64, f64, f64) {
        let h = self.s[i + 1] - self.s[i];
        let y0 = self.points[i].positions[j].si_value();
        let y1 = self.points[i + 1].positions[j].si_value();
        let (m0, m1) = (self.curvatures[i][j], self.curvatures[i + 1][j]);
        (
            h,
            y0,
            (y1 - y0) / h - h * (2.0 * m0 + m1) / 6.0,
            m0,
            (m1 - m0) / h,
        )
    }

    /// Joint positions, `dq/ds` and `d2q/ds2` at `offset` along piece `i`.
    pub(super) fn eval(&self, i: usize, offset: f64) -> ([CuJointPosition; N], [f64; N], [f64; N]) {
        let mut q = self.points[i].positions;
        let mut slope = [0.0; N];
        let mut curvature = [0.0; N];
        for j in 0..N {
            let (h, y0, b, m0, d) = self.coefficients(i, j);
            let t = offset.clamp(0.0, h);
            q[j] = q[j].with_si_value(y0 + t * (b + t * (0.5 * m0 + t * d / 6.0)));
            slope[j] = b + t * (m0 + 0.5 * t * d);
            curvature[j] = m0 + t * d;
        }
        (q, slope, curvature)
    }

    /// Per-joint peaks of `|dq/ds|`, `|d2q/ds2|` and `|d3q/ds3|` over piece `i`.
    ///
    /// The slope is quadratic in `s` (peak at an end or the vertex), the
    /// curvature linear (peak at an end) and the third derivative constant,
    /// so all three are exact.
    pub(super) fn bounds(&self, i: usize) -> ([f64; N], [f64; N], [f64; N]) {
        let mut slope = [0.0; N];
        let mut curvature = [0.0; N];
        let mut jerk = [0.0; N];
        for j in 0..N {
            let (h, _, b, m0, d) = self.coefficients(i, j);
            let at = |t: f64| b + t * (m0 + 0.5 * t * d);
            let mut peak = libm::fabs(b).max(libm::fabs(at(h)));
            if libm::fabs(d) > 1e-300 {
                let t = -m0 / d;
                if t > 0.0 && t < h {
                    peak = peak.max(libm::fabs(at(t)));
                }
            }
            slope[j] = peak;
            curvature[j] = libm::fabs(m0).max(libm::fabs(m0 + h * d));
            jerk[j] = libm::fabs(d);
        }
        (slope, curvature, jerk)
    }
}
