//! Fixed-capacity joint-space trajectory payload and allocation-free sampling.
//!
//! [`CuTrajectoryPayload`] stores up to `MAX_POINTS` timestamped joint waypoints
//! and the [`CuTrajectoryInterpolation`] that reconstructs the motion between
//! them. [`CuTrajectoryPayload::sample`] interpolates joint positions and
//! velocities in place into caller-provided buffers without allocating.
//!
//! Joint-space waypoints are timed with [`parameterize`]; Cartesian paths are
//! built with [`blend_cartesian_path`] and timed with
//! [`parameterize_cartesian_path`]. Both timing functions share
//! [`CuTimingParams`] and report a [`CuTimingStatus`], and both set the
//! payload's interpolation so [`CuFollowTrajectoryTask`] executes the motion
//! that was validated.

#![cfg_attr(not(feature = "std"), no_std)]

mod cartesian_blend;
mod mux;
mod parameterize;
mod path_timing;
mod payload;
mod quintic;
mod sample;
mod sample_hermite;
mod serde_arrays;
mod task;
#[cfg(test)]
mod test_support;
#[cfg(test)]
mod tests;

pub use cartesian_blend::CuCartesianBlendParams;
pub use cartesian_blend::CuCartesianBlendPath;
pub use cartesian_blend::CuCartesianBlendStatus;
pub use cartesian_blend::CuCartesianPathPoint;
pub use cartesian_blend::CuCartesianWaypoint;
pub use cartesian_blend::CuTcpZone;
pub use cartesian_blend::blend_cartesian_path;
pub use mux::CuAuditedSetpointMuxTask;
pub use mux::CuSetpointMuxParams;
pub use mux::CuSetpointMuxReport;
pub use mux::CuSetpointMuxTask;
pub use mux::CuSetpointSource;
pub use mux::CuSetpointSwitchReason;
pub use mux::DEFAULT_MUX_BLEND_TIME_S;
pub use parameterize::CuJointTrajectoryLimits;
pub use parameterize::CuTimingOverrides;
pub use parameterize::CuTimingParams;
pub use parameterize::CuTimingStatus;
pub use parameterize::CuTrajectoryProfile;
pub use parameterize::parameterize;
pub use path_timing::CuPathTimingParams;
pub use path_timing::parameterize_cartesian_path;
pub use payload::CuTrajectoryInterpolation;
pub use payload::CuTrajectoryPayload;
pub use payload::CuTrajectoryPoint;
pub use payload::MAX_TRAJECTORY_POINTS;
pub use task::CuFollowStatus;
pub use task::CuFollowTrajectoryParams;
pub use task::CuFollowTrajectoryTask;
pub use task::CuTrajectoryFollowOutput;
