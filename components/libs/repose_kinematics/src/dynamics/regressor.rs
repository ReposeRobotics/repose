//! Linear-in-parameters dynamic regressor for inertial parameter identification.

use super::CuInverseDynamicsInput;
use super::spatial::RigidInertia;
use super::spatial::add6;
use super::spatial::dot6;
use super::spatial::gravity_acceleration;
use super::spatial::joint_accelerations;
use super::spatial::scale6;
use crate::chain::CuKinematicChain;
use cu29::prelude::*;

impl<const N: usize> CuKinematicChain<N> {
    /// Computes the dynamic regressor `Y(q, q̇, q̈)`, in place.
    ///
    /// Joint efforts are linear in the standard inertial parameters
    /// ([`CuLinkInertia::parameters`](crate::CuLinkInertia::parameters)):
    /// with `θ` from [`CuChainInertia::write_parameters`](crate::CuChainInertia::write_parameters),
    ///
    /// ```text
    /// τ_j = Σ_i Σ_k Y[j][i][k] · θ[i][k]
    /// ```
    ///
    /// equals the effort of joint `j` from [`Self::inverse_dynamics`] with the
    /// same input. Index `j` is the joint, `i` the link, `k` the parameter.
    /// Links distal to a joint are the only ones that load it, so
    /// `Y[j][i] = 0` for `i < j`; rows of fixed joints are zero. No inertial
    /// parameters are needed, which is what makes `Y` the input of a
    /// least-squares fit: stack `Y` and measured efforts over many logged
    /// samples and solve for `θ`, then rebuild the model with
    /// [`CuChainInertia::from_parameters`](crate::CuChainInertia::from_parameters).
    ///
    /// The stacked regressor is rank-deficient: some parameters never affect
    /// the efforts (for example most of the first link's tensor), and others
    /// only in fixed combinations. A fit therefore needs regularization toward
    /// a prior model or a reduction to base parameters.
    ///
    /// This is the identification regressor `Y(q, q̇, q̈)`. The Slotine-Li
    /// adaptive law's `Y(q, q̇, q̇_r, q̈_r)` splits the velocity product as
    /// `C(q, q̇)·q̇_r` and is not provided; [`Self::coriolis_matrix`] supplies
    /// that split for a known model.
    ///
    /// The joint state and gravity are validated as in
    /// [`Self::inverse_dynamics`]; on error `out_regressor` is untouched.
    pub fn inertial_regressor(
        &self,
        input: &CuInverseDynamicsInput<N>,
        out_regressor: &mut [[[f64; 10]; N]; N],
    ) -> CuResult<()> {
        let gravity = gravity_acceleration(&input.gravity)?;
        let qdd = joint_accelerations(input.positions, input.accelerations)?;
        let state = self.chain_state(input.positions, Some(input.velocities))?;

        let mut acc = gravity;
        let mut i = 0;
        while i < N {
            acc = add6(add6(acc, state.bias[i]), scale6(state.axis[i], qdd[i]));
            let vel = state.vel[i];
            let mut k = 0;
            while k < 10 {
                let mut unit = [0.0; 10];
                unit[k] = 1.0;
                let force = RigidInertia::from_parameters(&unit)
                    .in_base(&state.rot[i], &state.org[i])
                    .net_force(&vel, &acc);
                let mut j = 0;
                while j <= i {
                    out_regressor[j][i][k] = dot6(&state.axis[j], &force);
                    j += 1;
                }
                while j < N {
                    out_regressor[j][i][k] = 0.0;
                    j += 1;
                }
                k += 1;
            }
            i += 1;
        }
        Ok(())
    }
}
