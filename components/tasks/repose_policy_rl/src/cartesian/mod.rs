//! [`CuCartesianActionTask`]: an end-effector pose delta in, a limited joint
//! setpoint out, through singularity- and limit-aware differential IK.

mod math;
mod params;
mod task;
#[cfg(test)]
mod tests;

pub use params::CARTESIAN_ACTION_WIDTH;
pub use params::CuCartesianActionParams;
pub use params::CuRotationEncoding;
pub use task::CuCartesianActionReport;
pub use task::CuCartesianActionTask;
