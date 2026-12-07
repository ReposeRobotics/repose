//! Rigid-body dynamics for serial chains: inertial parameters, inverse and
//! forward dynamics, the mass and Coriolis matrices, and the inertial regressor.
//!
//! [`CuChainInertia`] holds the per-link mass, centre of mass, and rotational
//! inertia of an `N`-DOF chain. Over those parameters
//! [`CuKinematicChain`](crate::CuKinematicChain) provides:
//!
//! - `inverse_dynamics` (recursive Newton-Euler) and `gravity_compensation`;
//! - `mass_matrix` (composite rigid body algorithm, `M(q)`);
//! - `coriolis_vector` (`C(q, q̇)·q̇`) and `coriolis_matrix` (`C(q, q̇)` with
//!   `Ṁ − 2C` skew-symmetric);
//! - `forward_dynamics` (articulated body algorithm, `O(N)`);
//! - `inertial_regressor` (`Y(q, q̇, q̈)` with `τ = Y·θ`), for identifying
//!   [`CuChainInertia`] from logged motion.
//!
//! All of them write into caller-provided storage and allocate nothing.
//!
//! Link frame `i` is the frame after joint `i`'s motion transform: the same
//! frame [`CuKinematicChain::forward_frames`](crate::CuKinematicChain::forward_frames)
//! reports. Each [`CuLinkInertia`] is expressed in its link frame, matching the
//! URDF `<inertial>` convention where the centre of mass and inertia tensor live
//! in the child link frame. Fixed joints carry no effort output
//! ([`CuJointEffort::Fixed`](crate::CuJointEffort::Fixed)); prismatic joints
//! produce forces, revolute joints torques.

mod aba;
mod crba;
mod inertia;
mod regressor;
mod rnea;
mod spatial;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_rigid_body;

pub use aba::CuForwardDynamicsInput;
pub use inertia::CuChainInertia;
pub use inertia::CuLinkInertia;

use crate::joint::CuJointAcceleration;
use crate::joint::CuJointPosition;
use crate::joint::CuJointVelocity;
use cu29::units::si::acceleration::meter_per_second_squared;
use cu29::units::si::f64::Acceleration;

/// Borrowed inputs of [`CuKinematicChain::inverse_dynamics`](crate::CuKinematicChain::inverse_dynamics).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CuInverseDynamicsInput<'a, const N: usize> {
    /// Joint positions.
    pub positions: &'a [CuJointPosition; N],
    /// Joint velocities.
    pub velocities: &'a [CuJointVelocity; N],
    /// Joint accelerations.
    pub accelerations: &'a [CuJointAcceleration; N],
    /// Gravity acceleration vector in the base frame.
    pub gravity: [Acceleration; 3],
}

impl<'a, const N: usize> CuInverseDynamicsInput<'a, N> {
    /// Borrows the joint state and gravity for one inverse dynamics call.
    pub fn new(
        positions: &'a [CuJointPosition; N],
        velocities: &'a [CuJointVelocity; N],
        accelerations: &'a [CuJointAcceleration; N],
        gravity: [Acceleration; 3],
    ) -> Self {
        Self {
            positions,
            velocities,
            accelerations,
            gravity,
        }
    }
}

/// Standard Earth gravity in the base frame: `[0, 0, -9.80665]` m/s².
pub fn standard_gravity() -> [Acceleration; 3] {
    [
        Acceleration::new::<meter_per_second_squared>(0.0),
        Acceleration::new::<meter_per_second_squared>(0.0),
        Acceleration::new::<meter_per_second_squared>(-9.80665),
    ]
}
