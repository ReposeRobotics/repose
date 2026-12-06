//! Deterministic, allocation-free $N$-DOF joint-space RRT* for `copper-rs`.
//!
//! [`CuJointRrtStar`] is the sampling-based implementation of
//! [`repose_motion_planning::CuJointPlanner`]: `begin` validates the request and
//! seeds the tree (connecting start and goal directly when the line is free),
//! and each `step` runs a bounded number of RRT* iterations with informed
//! pruning, neighbourhood rewiring, and line-of-sight shortcutting on output.
//! All randomness comes from the job seed, so replay reproduces every plan.
//! [`CuJointRrtStarTask`] is the generic planner task running RRT*; its node
//! config is [`repose_motion_planning::CuJointPlannerParams`] with a
//! [`CuJointRrtStarParams`] `params` block:
//!
//! ```ron
//! (
//!     id: "planner",
//!     type: "repose_joint_rrt_star::CuJointRrtStarTask<6>",
//!     config: {
//!         "chain": "igus_rebel",
//!         "collision_model": "igus_rebel",
//!         "params": {"step_size": 0.3, "goal_bias": 0.2, "max_nodes": 200},
//!         "base_budget": 64,
//!         "refine_budget": 32,
//!     },
//! )
//! ```
//!
//! Request and path payloads ([`repose_motion_planning::CuJointPlanRequest`],
//! [`repose_motion_planning::CuJointPlanPath`]) come from `repose-motion-planning`.

#![cfg_attr(not(feature = "std"), no_std)]

#[cfg(not(feature = "std"))]
extern crate alloc;

mod params;
mod planner;
mod tree;

#[cfg(test)]
mod tests;

use repose_motion_planning::CuJointPlannerTask;

pub use params::CuJointRrtStarParams;
pub use params::RRT_STAR_MAX_NODES;
pub use tree::CuJointRrtStar;

/// [`CuJointPlannerTask`] running [`CuJointRrtStar`].
pub type CuJointRrtStarTask<const N: usize, const M: usize = N> =
    CuJointPlannerTask<CuJointRrtStar<N, M>, N, M>;
