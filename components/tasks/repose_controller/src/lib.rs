//! Robot-agnostic unified joint controller for `copper-rs`.
//!
//! [`CuControllerTask`] sits between a trajectory follower
//! (`CuTrajectoryFollowOutput`) and a robot bridge. It consumes the follower
//! setpoint plus the measured joint state and emits one unified
//! [`CuJointCommandPayload`] — the only command type a bridge has to carry.
//! Simulators and hardware bridges implement the same
//! `joint_command`/`joint_state` channels, so swapping sim for a real robot
//! is a RON graph change, not an application change.
//!
//! Behaviour per cycle:
//! - No setpoint yet, or a follower reporting `Idle` (no trajectory yet, or
//!   cancelled; its positions are not a target): `Idle`, holding the last
//!   measured state (zeros before the first state arrives) when the state is
//!   usable and finite.
//! - Setpoint + fresh finite state: command mirrors the setpoint; status maps
//!   the follower status (`Running` → `Running`, `Finished` → `Holding`,
//!   `ErrorEmptyTrajectory` → `Fault`).
//! - Tracking error above `tracking_error_limit`: `Fault`, command
//!   holds the measured state instead of chasing the setpoint.
//! - Setpoint without any measured state: `Fault`, holding the last command.
//! - **Finiteness invariant:** no field of an emitted [`CuJointCommandPayload`]
//!   (`positions`, `velocities`, `efforts`, `max_tracking_error`) is ever
//!   non-finite (`NaN` or `±∞`), in any mode, for any input, and nothing
//!   non-finite is stored in state that survives a cycle (`last_command`,
//!   rate-limiter state, or frozen state):
//!   - A measured joint state with any non-finite position or velocity is
//!     treated as unusable: `Fault`, holding the last finite command (zeros
//!     before the first command) with zero velocities, efforts, and tracking
//!     error; the bad state is never echoed.
//!   - An active (non-`Idle`) setpoint with any non-finite position, velocity,
//!     or acceleration is a `Fault`, holding the measured state if it is usable
//!     and finite (with the effort brake below) or otherwise the last finite
//!     command with zero effort.
//!   - Faults latch until [`CuControllerTask::reset_fault`] is called.
//!     The optional `max_effort` bound applies to tracking and braking.
//!
//! # Effort mode
//!
//! In [`CuControllerMode::Effort`] the controller computes the joint efforts
//! itself, with per-joint PD gains ([`CuEffortGains`]):
//!
//! ```text
//! tau[j] = kp[j] * (q_des[j] - q[j]) + kv[j] * (qd_des[j] - qd[j]) + ff[j]
//! ```
//!
//! Without a robot model `ff` is zero (pure PD). With an optional
//! [`CuEffortModel`] (`"effort_model"` in RON), `ff` is the inverse dynamics
//! of the chain evaluated at the **measured** positions and the **desired**
//! velocities and accelerations from the follower setpoint:
//!
//! ```text
//! ff = inverse_dynamics(q_measured, qd_des, qdd_des)
//! ```
//!
//! That is the gravity load, the Coriolis/centrifugal load of the planned
//! motion and the inertial term `M(q) * qdd_des`. Non-finite desired
//! positions, velocities, or accelerations fault in every mode (with the
//! damping/gravity brake in effort mode when the measured state is usable);
//! with a model, wrongly typed desired accelerations are also rejected by the
//! dynamics and fault with the brake. Without a model, finite setpoint
//! accelerations are not used by the pure-PD effort formula.
//!
//! Hold and fault paths with a usable finite measured state command a damping
//! brake (`-kv[j] * qd[j]`), plus the gravity load at the measured positions
//! when a model is configured, so the arm neither goes limp nor sags. If the
//! model cannot be evaluated (for example a wrongly typed joint value) the
//! controller reports `Fault` and falls back to the damping brake alone. With
//! no usable measured state (none yet, stale, non-finite position or velocity,
//! or the robot not `Ready`) the effort is zero.
//!
//! State that affects later cycles (last command, last status) round-trips
//! through `Freezable`, so deterministic replay resumes correctly.

#![cfg_attr(not(feature = "std"), no_std)]

mod params;
mod rate_limit;
mod serde_arrays;
mod task;
#[cfg(test)]
mod tests;

pub use params::CuControllerMode;
pub use params::CuControllerParams;
pub use params::CuControllerStatus;
pub use params::CuEffortGains;
pub use params::CuEffortModel;
pub use params::CuJointCommandPayload;
pub use rate_limit::CuRateLimit;
pub use repose_kinematics::CuJointEffort;
pub use task::CuControllerTask;
