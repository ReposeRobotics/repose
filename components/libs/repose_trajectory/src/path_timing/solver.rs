//! Cartesian path span-speed solver, trajectory resampling, and Hermite certification.

use super::CuPathTimingParams;
use super::Motion;
use super::Span;
use super::SpeedLimits;
use super::curve::Curve;
use super::curve::boundary_speeds;
use super::curve::corner_of;
use super::curve::crossing_time;
use super::curve::interior;
use super::curve::joint_state;
use super::curve::set_run_speed;
use super::curve::speed_caps;
use super::curve::spline_curvatures;
use super::geometry::check_spline_geometry;
use super::geometry::validate_and_parameterize_arc;
use super::motion::plan_span;
use crate::CuTrajectoryPayload;
use crate::CuTrajectoryPoint;
use crate::cartesian_blend::CuCartesianBlendPath;
use crate::parameterize::CuTimingStatus;
use crate::parameterize::CuTrajectoryProfile;
use crate::quintic::cubic_limit_ratio;
use cu29::prelude::*;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use repose_collision::CuCollisionEnv;
use repose_collision::CuRobotCollisionModel;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuKinematicChain;

pub(super) fn time_path<const N: usize, const M: usize, const CAP: usize, const OUT: usize>(
    chain: &CuKinematicChain<N>,
    model: &CuRobotCollisionModel<N, M>,
    env: &CuCollisionEnv<'_>,
    path: &CuCartesianBlendPath<N, CAP>,
    config: &CuPathTimingParams<N>,
    out: &mut CuTrajectoryPayload<N, OUT>,
) -> CuResult<CuTimingStatus> {
    let s = match validate_and_parameterize_arc(chain, path, config) {
        Ok(s) => s,
        Err(status) => return Ok(status),
    };
    let limits = &config.timing.limits;
    let profile = config.timing.profile;
    let count = path.len;
    let dt = config.timing.sample_period.get::<second>();
    let points = path.points();
    let first = points[0].positions;

    // C2 natural cubic spline q(s) through the knots, one rest-to-rest run at
    // a time. A non-stop knot where every joint stops moving cannot be
    // crossed at speed.
    let curvatures = spline_curvatures(points, &s);
    let curve = Curve {
        points,
        s: &s,
        curvatures: &curvatures,
    };
    if let Some(status) = check_spline_geometry(chain, model, env, &curve, config)? {
        return Ok(status);
    }

    // Spans: runs of pieces sharing one corner, split at exact stops.
    let mut spans = [Span::default(); CAP];
    let mut nspans = 0;
    let mut start = 0;
    for i in 0..count - 1 {
        let corner = corner_of(points, i);
        let last = i + 1 == count - 1 || points[i + 1].stop || corner_of(points, i + 1) != corner;
        if last {
            spans[nspans] = Span {
                start,
                end: i + 1,
                corner,
                ..Span::default()
            };
            nspans += 1;
            start = i + 1;
        }
    }
    let spans = &mut spans[..nspans];
    let scurve = profile == CuTrajectoryProfile::SCurve;
    // Moves keep half the acceleration budget for curvature; corners spend
    // all of it there because their path speed is constant. Joint jerk is
    // `q3·v³ + 3·q2·v·a + q1·j` in the path derivatives `q1..q3` and the
    // path speed `v`, acceleration `a` and jerk `j`: the S-curve gives each term a third of the joint jerk limit,
    // and the path jerk takes what the other two leave unused. Speed bounds
    // come from the move interior; the acceleration and jerk budgets hold on
    // every piece at the speed that piece allows.
    for p in 0..spans.len() {
        let (lo, hi) = interior(spans, p);
        let span = &mut spans[p];
        let mut vel = f64::INFINITY;
        let mut corner_vel = f64::INFINITY;
        for i in lo..hi {
            let (move_cap, corner_cap) = speed_caps(&curve.bounds(i), limits, &first, scurve);
            vel = vel.min(move_cap);
            corner_vel = corner_vel.min(corner_cap);
        }
        if !vel.is_finite() || vel <= 0.0 {
            return Ok(CuTimingStatus::InvalidInput);
        }
        let mut acc = f64::INFINITY;
        for i in span.start..span.end {
            let bounds = curve.bounds(i);
            let (slope, curvature, _) = bounds;
            let v = vel.min(speed_caps(&bounds, limits, &first, scurve).0);
            for j in 0..N {
                if matches!(first[j], CuJointPosition::Fixed) {
                    continue;
                }
                let jmax = limits.jerk(j);
                if slope[j] > 1e-300 {
                    acc = acc.min((limits.acc(j) - curvature[j] * v * v) / slope[j]);
                }
                if scurve && jmax.is_finite() && curvature[j] > 1e-300 {
                    acc = acc.min(jmax / (9.0 * curvature[j] * v));
                }
            }
        }
        if !acc.is_finite() || acc <= 0.0 {
            return Ok(CuTimingStatus::InvalidInput);
        }
        let mut jerk = f64::INFINITY;
        if scurve {
            for i in span.start..span.end {
                let bounds = curve.bounds(i);
                let (slope, curvature, third) = bounds;
                let v = vel.min(speed_caps(&bounds, limits, &first, scurve).0);
                for j in 0..N {
                    let jmax = limits.jerk(j);
                    if matches!(first[j], CuJointPosition::Fixed)
                        || slope[j] <= 1e-300
                        || !jmax.is_finite()
                    {
                        continue;
                    }
                    let left = jmax - third[j] * v * v * v - 3.0 * curvature[j] * v * acc;
                    jerk = jerk.min(left / slope[j]);
                }
            }
            if jerk.is_nan() || jerk <= 0.0 {
                return Ok(CuTimingStatus::InvalidInput);
            }
        }
        span.limits = SpeedLimits { vel, acc, jerk };
        if span.corner.is_some() {
            span.speed = corner_vel;
        }
    }
    // Adjacent corners form a run crossed at one speed, between two moves;
    // a run never touches a stop.
    let mut p = 0;
    while p < spans.len() {
        if spans[p].corner.is_none() {
            p += 1;
            continue;
        }
        let first_corner = p;
        while p + 1 < spans.len() && spans[p + 1].corner.is_some() {
            p += 1;
        }
        if first_corner == 0
            || p + 1 == spans.len()
            || points[spans[first_corner].start].stop
            || points[spans[p].end].stop
        {
            return Ok(CuTimingStatus::InvalidInput);
        }
        let speed = spans[first_corner..=p]
            .iter()
            .fold(f64::INFINITY, |v, span| v.min(span.speed))
            .min(spans[first_corner - 1].limits.vel)
            .min(spans[p + 1].limits.vel);
        set_run_speed(spans, first_corner, speed);
        p += 1;
    }

    // Lower corner speeds until every move can join its boundary speeds.
    let mut settled = false;
    let mut blocked = None;
    for _ in 0..400 {
        settled = true;
        for p in 0..spans.len() {
            if spans[p].corner.is_some() {
                continue;
            }
            let (v0, v1) = boundary_speeds(spans, p);
            if plan_span(&curve, &s, spans, p, (v0, v1), config).is_some() {
                continue;
            }
            settled = false;
            let previous = (p > 0 && spans[p - 1].corner.is_some()).then(|| p - 1);
            let next = (p + 1 < spans.len() && spans[p + 1].corner.is_some()).then_some(p + 1);
            // Lower the faster boundary corner.
            let lower = match (previous, next) {
                (Some(before), Some(after)) => {
                    if v0 >= v1 {
                        before
                    } else {
                        after
                    }
                }
                (Some(corner), None) | (None, Some(corner)) => corner,
                (None, None) => return Ok(CuTimingStatus::InvalidInput),
            };
            set_run_speed(spans, lower, spans[lower].speed * 0.9);
            blocked = spans[lower].corner;
        }
        if settled {
            break;
        }
    }
    if !settled {
        return Ok(match blocked {
            Some(waypoint) => CuTimingStatus::NoContinuousMotion { waypoint },
            None => CuTimingStatus::InvalidInput,
        });
    }

    if OUT == 0 {
        return Ok(CuTimingStatus::CapacityExceeded);
    }
    out.push(CuTrajectoryPoint {
        time_from_start: Time::default(),
        positions: first,
        velocities: first.map(|q| CuJointVelocity::from_coordinate(q, 0.0)),
        accelerations: first.map(|q| CuJointAcceleration::from_coordinate(q, 0.0)),
    })?;
    let mut elapsed = 0.0;
    for p in 0..spans.len() {
        let span = spans[p];
        let length = s[span.end] - s[span.start];
        let (v0, v1) = boundary_speeds(spans, p);
        let (motion, duration) = if span.corner.is_some() {
            (Motion::Constant { speed: span.speed }, length / span.speed)
        } else {
            match plan_span(&curve, &s, spans, p, (v0, v1), config) {
                Some(planned) => planned,
                None => return Ok(CuTimingStatus::InvalidInput),
            }
        };
        let steps = libm::ceil(duration / dt).max(1.0);
        let step_dt = duration / steps;
        // The quintic reconstruction of the S-curve is exact only where the
        // motion is smooth, so knots are added where the path jerk changes
        // (phase boundaries) and where the path crosses a spline knot (the
        // third path derivative changes).
        let mut phase_times = [0.0_f64; 6];
        let mut phase_count = 0;
        let mut knot_times = [0.0_f64; CAP];
        let mut knot_count = 0;
        if scurve {
            if let Motion::Phased { phases, .. } = motion {
                let mut at = 0.0;
                for phase in &phases[..6] {
                    at += phase.duration;
                    phase_times[phase_count] = at;
                    phase_count += 1;
                }
            }
            for knot in span.start + 1..span.end {
                knot_times[knot_count] =
                    crossing_time(&motion, length, duration, s[knot] - s[span.start]);
                knot_count += 1;
            }
        }
        if !steps.is_finite()
            || steps + (phase_count + knot_count) as f64 > OUT.saturating_sub(out.len()) as f64
        {
            return Ok(CuTimingStatus::CapacityExceeded);
        }
        let steps = steps as usize;
        let (mut k, mut next_phase, mut next_knot) = (1, 0, 0);
        let mut emitted = 0.0_f64;
        let mut piece = span.start;
        while k <= steps {
            let grid = duration * k as f64 / steps as f64;
            // Next extra time, skipping any that would crowd an emitted knot
            // or the span end, so knot times strictly increase.
            let mut extra = f64::INFINITY;
            let mut from_phase = false;
            loop {
                let phase = phase_times
                    .get(next_phase)
                    .filter(|_| next_phase < phase_count);
                let knot = knot_times.get(next_knot).filter(|_| next_knot < knot_count);
                let (candidate, is_phase) = match (phase, knot) {
                    (Some(&p), Some(&q)) if p <= q => (p, true),
                    (_, Some(&q)) => (q, false),
                    (Some(&p), None) => (p, true),
                    (None, None) => break,
                };
                if candidate <= emitted + 0.1 * step_dt || candidate >= duration - 0.1 * step_dt {
                    if is_phase {
                        next_phase += 1;
                    } else {
                        next_knot += 1;
                    }
                    continue;
                }
                extra = candidate;
                from_phase = is_phase;
                break;
            }
            let mut take_extra = || {
                if from_phase {
                    next_phase += 1;
                } else {
                    next_knot += 1;
                }
                extra
            };
            let mut t = grid;
            let mut last = false;
            if extra < grid - 0.1 * step_dt {
                t = take_extra();
            } else {
                if extra <= grid + 0.1 * step_dt {
                    t = take_extra();
                }
                last = k == steps;
                k += 1;
            }
            emitted = t;
            let (positions, velocities, accelerations) = if last {
                let end = span.end - 1;
                let (_, slope, curvature) = curve.eval(end, s[span.end] - s[end]);
                let (_, _, acc) = motion.eval(length, duration, duration);
                joint_state(points[span.end].positions, slope, curvature, v1, acc)
            } else {
                let (offset, speed, acc) = motion.eval(length, duration, t);
                let at = s[span.start] + offset.clamp(0.0, length);
                while piece + 1 < span.end && at > s[piece + 1] {
                    piece += 1;
                }
                let (q, slope, curvature) = curve.eval(piece, at - s[piece]);
                joint_state(q, slope, curvature, speed.max(0.0), acc)
            };
            out.push(CuTrajectoryPoint {
                time_from_start: Time::new::<second>(elapsed + t),
                positions,
                velocities,
                accelerations,
            })?;
        }
        elapsed += duration;
    }

    // The follower executes a Hermite motion through these knots — quintic
    // for the S-curve, cubic for the others — so the limits are checked on
    // exactly that reconstruction. Stretching time by the worst ratio of peak
    // to limit makes every peak fit: velocity, acceleration and jerk scale by
    // 1/k, 1/k^2 and 1/k^3, keeping the shape.
    let ratio = if scurve {
        out.quintic_limit_ratio(limits)
    } else {
        cubic_limit_ratio(out, limits)
    };
    match ratio {
        Some(ratio) if ratio.is_finite() => {
            if ratio > 1.0 {
                out.stretch_time(ratio * (1.0 + 1e-9))?;
            }
        }
        _ => return Ok(CuTimingStatus::InvalidInput),
    }
    Ok(CuTimingStatus::Success)
}
