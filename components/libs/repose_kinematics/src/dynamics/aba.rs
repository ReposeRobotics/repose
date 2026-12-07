//! Articulated body forward dynamics for serial chains.

use super::CuChainInertia;
use super::spatial::Mat6;
use super::spatial::Vec6;
use super::spatial::ZERO6;
use super::spatial::ZERO66;
use super::spatial::add_assign66;
use super::spatial::add6;
use super::spatial::dot6;
use super::spatial::gravity_acceleration;
use super::spatial::joint_efforts;
use super::spatial::mat6_vec;
use super::spatial::scale6;
use crate::chain::CuKinematicChain;
use crate::joint::CuJointAcceleration;
use crate::joint::CuJointEffort;
use crate::joint::CuJointPosition;
use crate::joint::CuJointVelocity;
use cu29::prelude::*;
use cu29::units::si::f64::Acceleration;

/// Borrowed inputs of [`CuKinematicChain::forward_dynamics`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CuForwardDynamicsInput<'a, const N: usize> {
    /// Joint positions.
    pub positions: &'a [CuJointPosition; N],
    /// Joint velocities.
    pub velocities: &'a [CuJointVelocity; N],
    /// Applied joint efforts (torques for revolute, forces for prismatic joints).
    pub efforts: &'a [CuJointEffort; N],
    /// Gravity acceleration vector in the base frame.
    pub gravity: [Acceleration; 3],
}

impl<'a, const N: usize> CuForwardDynamicsInput<'a, N> {
    /// Borrows the joint state, applied efforts, and gravity for one forward dynamics call.
    pub fn new(
        positions: &'a [CuJointPosition; N],
        velocities: &'a [CuJointVelocity; N],
        efforts: &'a [CuJointEffort; N],
        gravity: [Acceleration; 3],
    ) -> Self {
        Self {
            positions,
            velocities,
            efforts,
            gravity,
        }
    }
}

impl<const N: usize> CuKinematicChain<N> {
    /// Computes the joint accelerations produced by the applied efforts, by
    /// the articulated body algorithm, in place.
    ///
    /// Solves `M(q)·q̈ = τ − C(q, q̇)·q̇ − g(q)` in `O(N)` without forming or
    /// inverting `M(q)`, which makes it the integrator step of an in-process
    /// simulation. Fixed joints yield [`CuJointAcceleration::Fixed`]. No tip
    /// load is modeled.
    ///
    /// `inertia` and the joint state are validated as in
    /// [`Self::inverse_dynamics`]; the efforts must match each joint's kind.
    /// A joint whose subtree has no inertia about its axis (for example a
    /// massless tip link) has an undefined acceleration and returns an error.
    /// On error `out_accelerations` is untouched.
    pub fn forward_dynamics(
        &self,
        inertia: &CuChainInertia<N>,
        input: &CuForwardDynamicsInput<N>,
        out_accelerations: &mut [CuJointAcceleration; N],
    ) -> CuResult<()> {
        inertia.validate()?;
        let gravity = gravity_acceleration(&input.gravity)?;
        let tau = joint_efforts(input.positions, input.efforts)?;
        let state = self.chain_state(input.positions, Some(input.velocities))?;
        let bodies = inertia.in_base(&state);

        // Articulated inertias and bias forces start as the isolated links.
        let mut art_inertia = [ZERO66; N];
        let mut art_bias = [ZERO6; N];
        let mut i = 0;
        while i < N {
            art_inertia[i] = bodies[i].to_mat6();
            art_bias[i] = bodies[i].net_force(&state.vel[i], &ZERO6);
            i += 1;
        }

        // Inward pass: fold each subtree into its parent through the joint.
        let mut u_vec = [ZERO6; N];
        let mut d_inv = [0.0; N];
        let mut u_eff = [0.0; N];
        let mut i = N;
        while i > 0 {
            i -= 1;
            let s = state.axis[i];
            let mut passed = art_inertia[i];
            let mut bias = add6(art_bias[i], mat6_vec(&art_inertia[i], &state.bias[i]));
            if s != ZERO6 {
                let u = mat6_vec(&art_inertia[i], &s);
                let d = dot6(&s, &u);
                if d <= 0.0 || !d.is_finite() {
                    return Err(CuError::from(
                        "repose_kinematics: joint has no articulated inertia about its axis",
                    ));
                }
                let inv = 1.0 / d;
                let effort = tau[i] - dot6(&s, &art_bias[i]);
                subtract_outer(&mut passed, &u, inv);
                bias = add6(
                    add6(art_bias[i], mat6_vec(&passed, &state.bias[i])),
                    scale6(u, effort * inv),
                );
                u_vec[i] = u;
                d_inv[i] = inv;
                u_eff[i] = effort;
            }
            if i > 0 {
                add_assign66(&mut art_inertia[i - 1], &passed);
                art_bias[i - 1] = add6(art_bias[i - 1], bias);
            }
        }

        // Outward pass: accelerations from the base, which accelerates against gravity.
        let mut qdd = [0.0; N];
        let mut acc: Vec6 = gravity;
        let mut i = 0;
        while i < N {
            let a = add6(acc, state.bias[i]);
            if state.axis[i] != ZERO6 {
                qdd[i] = (u_eff[i] - dot6(&u_vec[i], &a)) * d_inv[i];
            }
            acc = add6(a, scale6(state.axis[i], qdd[i]));
            i += 1;
        }
        let mut i = 0;
        while i < N {
            if !qdd[i].is_finite() {
                return Err(CuError::from(
                    "repose_kinematics: forward dynamics produced a non-finite acceleration",
                ));
            }
            i += 1;
        }
        let mut i = 0;
        while i < N {
            out_accelerations[i] = CuJointAcceleration::from_coordinate(input.positions[i], qdd[i]);
            i += 1;
        }
        Ok(())
    }
}

/// `m -= u·uᵀ · scale`.
fn subtract_outer(m: &mut Mat6, u: &Vec6, scale: f64) {
    let mut r = 0;
    while r < 6 {
        let mut c = 0;
        while c < 6 {
            m[r][c] -= u[r] * u[c] * scale;
            c += 1;
        }
        r += 1;
    }
}
