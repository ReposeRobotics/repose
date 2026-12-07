//! Parameter configuration and limits for the joint-space RRT* planner.

use bincode::Decode;
use bincode::Encode;
use cu29::cutask_anytime::Quality;
use cu29::prelude::*;
use repose_kinematics::CuJointMetric;
use repose_kinematics::CuJointResolution;
use serde::Deserialize;
use serde::Serialize;

/// Fixed capacity of tree nodes in [`CuJointRrtStar`](crate::CuJointRrtStar).
pub const RRT_STAR_MAX_NODES: usize = 256;
const CONVERGED_QUALITY: f32 = 0.999;

pub(crate) fn is_converged_quality(q: Quality) -> bool {
    q.raw() >= CONVERGED_QUALITY
}

/// Parameters of [`CuJointRrtStar`](crate::CuJointRrtStar).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Encode, Decode, Reflect)]
#[serde(default, deny_unknown_fields)]
pub struct CuJointRrtStarParams {
    /// Maximum joint-space step per extension (dimensionless, metric-scaled).
    pub step_size: f64,
    /// Probability in `[0.0, 1.0]` of sampling the exact goal configuration
    /// (dimensionless).
    pub goal_bias: f64,
    /// Joint-space distance within which a node can connect directly to the
    /// goal (dimensionless, metric-scaled).
    pub goal_threshold: f64,
    /// Neighbourhood rewiring radius (dimensionless, metric-scaled).
    pub rewire_radius: f64,
    /// Angular/linear resolution for discrete edge collision sampling.
    pub collision_check_step: CuJointResolution,
    /// Maximum active tree nodes (`>= 2`; capped at [`RRT_STAR_MAX_NODES`]).
    pub max_nodes: u32,
    /// Scaling of dimensionless joint-space distances and costs.
    pub metric: CuJointMetric,
}

impl Default for CuJointRrtStarParams {
    fn default() -> Self {
        Self {
            step_size: 0.35,
            goal_bias: 0.15,
            goal_threshold: 0.40,
            rewire_radius: 0.75,
            collision_check_step: CuJointResolution::default(),
            max_nodes: RRT_STAR_MAX_NODES as u32,
            metric: CuJointMetric::default(),
        }
    }
}

impl CuJointRrtStarParams {
    /// Checks every parameter, the metric, and the collision-check resolution.
    pub fn validate(&self) -> CuResult<()> {
        self.metric.validate()?;
        self.collision_check_step.metric().validate()?;
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !positive(self.step_size)
            || !positive(self.rewire_radius)
            || !positive(self.goal_threshold)
        {
            return Err(CuError::from(
                "repose-joint-rrt-star: 'step_size', 'rewire_radius', and 'goal_threshold' must be positive and finite",
            ));
        }
        if !(self.goal_bias.is_finite() && (0.0..=1.0).contains(&self.goal_bias)) {
            return Err(CuError::from(
                "repose-joint-rrt-star: 'goal_bias' must be in [0, 1]",
            ));
        }
        if self.max_nodes < 2 {
            return Err(CuError::from(
                "repose-joint-rrt-star: 'max_nodes' must be >= 2",
            ));
        }
        Ok(())
    }
}
