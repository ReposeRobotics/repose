//! [`CuJointActionTask`]: raw policy action in, limited joint setpoint out.

mod params;
mod task;
#[cfg(test)]
mod tests;

pub use params::CuJointActionKind;
pub use params::CuJointActionParams;
pub use task::CuJointActionReport;
pub use task::CuJointActionTask;
