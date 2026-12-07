//! Profile timing of sampled Cartesian paths.
//!
//! Geometry and timing are independent steps.
//! [`blend_cartesian_path`](crate::blend_cartesian_path)
//! turns waypoints and their per-point TCP zones into a joint-space path;
//! [`parameterize_cartesian_path`] times that path with any
//! [`CuTrajectoryProfile`]. A zone belongs to its waypoint, not to the
//! profile: every profile flies through every positive zone and stops
//! exactly at every zero-radius waypoint.
//!
//! The knots are joined by a C2 natural cubic spline `q(s)` over a
//! path parameter `s`. Exact stops split the path into rest-to-rest pieces.
//! Inside a piece each TCP zone is traversed at a constant corner speed
//! bounded by the zone's joint-space curvature, and every move between a stop
//! or corner and the next follows the selected profile from one boundary speed
//! to the other. Joint velocity and acceleration bounds follow from analytic
//! derivative bounds of `q(s)` and of the path-speed profile; S-curve joint jerk is bounded on the executed quintic reconstruction.
//! Every profile is finally certified on the reconstruction its follower executes — quintic
//! Hermite for the S-curve, cubic Hermite for the others — and stretched uniformly when a peak
//! exceeds a limit.

mod curve;
mod geometry;
mod motion;
mod solver;
#[cfg(test)]
mod tests;

use crate::CuTrajectoryInterpolation;
use crate::CuTrajectoryPayload;
use crate::cartesian_blend::CuCartesianBlendPath;
use crate::parameterize::CuTimingParams;
use crate::parameterize::CuTimingStatus;
use crate::parameterize::CuTrajectoryProfile;
use cu29::prelude::*;
use repose_collision::CuCollisionEnv;
use repose_collision::CuRobotCollisionModel;
use repose_kinematics::CuJointResolution;
use repose_kinematics::CuKinematicChain;
use serde::Deserialize;
use serde::Serialize;
use solver::time_path;

/// Parameters of [`parameterize_cartesian_path`]: the shared joint timing
/// plus the collision recheck resolution.
///
/// ```ron
/// {
///     "timing": {
///         "limits": {
///             "max_velocities": [{"revolute": 1.0}],
///             "max_accelerations": [{"revolute": 2.0}],
///             "max_jerks": [{"revolute": 10.0}],
///         },
///         "profile": "s_curve",
///         "sample_period": 0.02,
///     },
///     "collision_step": {"angular": 0.08, "linear": 0.01},
/// }
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
// Field-level defaults: serde does not support container `default` on const-generic structs.
#[serde(deny_unknown_fields)]
pub struct CuPathTimingParams<const N: usize> {
    /// Limits, path-speed profile of every move, and sample period.
    pub timing: CuTimingParams<N>,
    /// Joint resolution for the collision recheck of the interpolated path.
    #[serde(default)]
    pub collision_step: CuJointResolution,
}

impl<const N: usize> Default for CuPathTimingParams<N> {
    fn default() -> Self {
        Self {
            timing: CuTimingParams::default(),
            collision_step: CuJointResolution::default(),
        }
    }
}

impl<const N: usize> CuPathTimingParams<N> {
    /// Checks the timing parameters and the collision resolution.
    pub fn validate(&self) -> CuResult<()> {
        self.timing.validate()?;
        self.collision_step.metric().validate()
    }
}

/// Times a sampled Cartesian path with one profile along the whole path.
///
/// Every move between an exact stop or zone corner and the next follows
/// `params.timing.profile` in the path parameter; zones are crossed at a
/// constant corner speed. Joint velocity and acceleration stay within
/// `params.timing.limits`; S-curve additionally bounds joint jerk on the
/// quintic reconstruction, including curvature contributions. The geometric
/// spline is rechecked for collisions against `env` (pass
/// [`CuCollisionEnv::EMPTY`] for self-collision only) and for zone
/// containment with discrete samples, not swept-volume continuous collision
/// detection. This check does not certify the reconstructed execution curve
/// against geometry. `out.interpolation` is set to the reconstruction the
/// limits were validated on: [`CuTrajectoryInterpolation::Quintic`] for the
/// S-curve, [`CuTrajectoryInterpolation::Cubic`] for the other profiles, so
/// [`CuTrajectoryPayload::sample`] (and the default follower) execute the
/// validated position, velocity and acceleration. All scratch storage is
/// const-sized; `out` is empty unless the status is `Success`.
pub fn parameterize_cartesian_path<
    const N: usize,
    const M: usize,
    const CAP: usize,
    const OUT: usize,
>(
    chain: &CuKinematicChain<N>,
    model: &CuRobotCollisionModel<N, M>,
    env: &CuCollisionEnv<'_>,
    path: &CuCartesianBlendPath<N, CAP>,
    params: &CuPathTimingParams<N>,
    out: &mut CuTrajectoryPayload<N, OUT>,
) -> CuResult<CuTimingStatus> {
    out.clear();
    out.interpolation = if params.timing.profile == CuTrajectoryProfile::SCurve {
        CuTrajectoryInterpolation::Quintic
    } else {
        CuTrajectoryInterpolation::Cubic
    };
    let result = time_path(chain, model, env, path, params, out);
    if !matches!(result, Ok(CuTimingStatus::Success)) {
        out.clear();
    }
    result
}

/// Path-speed bounds for one span: `ds/dt <= vel`, `|d2s/dt2| <= acc`,
/// `|d3s/dt3| <= jerk`.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct SpeedLimits {
    pub(super) vel: f64,
    pub(super) acc: f64,
    pub(super) jerk: f64,
}

/// A run of pieces timed as one unit: a move, or a zone corner.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Span {
    pub(super) start: usize,
    pub(super) end: usize,
    pub(super) corner: Option<usize>,
    pub(super) limits: SpeedLimits,
    /// Corner speed; unused for moves.
    pub(super) speed: f64,
}

/// Constant-jerk phase starting with acceleration `acc`.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Phase {
    pub(super) duration: f64,
    pub(super) jerk: f64,
    pub(super) acc: f64,
}

/// Path-speed motion of one span from boundary speed `v0` to `v1`.
#[derive(Debug, Clone, Copy)]
pub(super) enum Motion {
    Constant { speed: f64 },
    Cubic { v0: f64, v1: f64 },
    Quintic { v0: f64, v1: f64 },
    Phased { v0: f64, phases: [Phase; 7] },
}
