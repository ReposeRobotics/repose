//! Rigid-body dynamics for serial chains: inertial parameters, inverse dynamics, and gravity compensation.
//!
//! [`CuChainInertia`] holds the per-link mass, centre of mass, and rotational
//! inertia of an `N`-DOF chain.
//! [`CuKinematicChain::inverse_dynamics`](crate::CuKinematicChain::inverse_dynamics)
//! runs the recursive Newton-Euler algorithm over those parameters, and
//! [`CuKinematicChain::gravity_compensation`](crate::CuKinematicChain::gravity_compensation)
//! is the same recursion with zero velocity and acceleration. Both write into
//! caller-provided storage and allocate nothing.
//!
//! Link frame `i` is the frame after joint `i`'s motion transform: the same
//! frame [`CuKinematicChain::forward_frames`](crate::CuKinematicChain::forward_frames)
//! reports. Each [`CuLinkInertia`] is expressed in its link frame, matching the
//! URDF `<inertial>` convention where the centre of mass and inertia tensor live
//! in the child link frame. Fixed joints carry no effort output
//! ([`CuJointEffort::Fixed`](crate::CuJointEffort::Fixed)); prismatic joints
//! produce forces, revolute joints torques.

mod inertia;
mod rnea;
#[cfg(test)]
mod tests;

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
