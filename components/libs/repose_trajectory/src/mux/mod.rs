//! [`CuSetpointMuxTask`]: bumpless arbitration between a classical
//! trajectory follower and a learned policy, both emitting
//! [`CuTrajectoryFollowOutput`](crate::CuTrajectoryFollowOutput).
//!
//! The mux owns three sources ([`CuSetpointSource`]): the classical setpoint
//! (for example [`CuFollowTrajectoryTask`](crate::CuFollowTrajectoryTask)
//! running a collision-free transit plan), the policy setpoint (for example
//! `repose_policy_rl::CuJointActionTask` doing contact-rich manipulation),
//! and an internal hold used as a safe fallback. Every switch between them
//! is bumpless: the difference between the last emitted setpoint and the new
//! source (position, velocity, and acceleration) decays to zero along a
//! quintic over `blend_time`, so the emitted position, velocity, and
//! acceleration stay continuous across the switch.

mod audited;
mod params;
mod task;
#[cfg(test)]
mod tests;

pub use audited::CuAuditedSetpointMuxTask;
pub use params::CuSetpointMuxParams;
pub use params::CuSetpointMuxReport;
pub use params::CuSetpointSource;
pub use params::CuSetpointSwitchReason;
pub use params::DEFAULT_MUX_BLEND_TIME_S;
pub use task::CuSetpointMuxTask;
