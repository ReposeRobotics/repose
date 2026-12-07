//! Composite rigid body mass matrix and Coriolis / centrifugal terms for serial chains.

use super::CuChainInertia;
use super::spatial::Mat6;
use super::spatial::RigidInertia;
use super::spatial::Vec6;
use super::spatial::ZERO6;
use super::spatial::ZERO66;
use super::spatial::add_assign66;
use super::spatial::add6;
use super::spatial::cross_force;
use super::spatial::cross_motion;
use super::spatial::dot6;
use super::spatial::mat6_t_vec;
use super::spatial::mat6_vec;
use super::spatial::scale6;
use super::spatial::sub6;
use crate::chain::CuKinematicChain;
use crate::joint::CuJointEffort;
use crate::joint::CuJointPosition;
use crate::joint::CuJointVelocity;
use cu29::prelude::*;

impl<const N: usize> CuKinematicChain<N> {
    /// Computes the joint-space inertia matrix `M(q)` by the composite rigid
    /// body algorithm, in place.
    ///
    /// `out_mass_matrix` is symmetric and positive semi-definite, in SI units
    /// that depend on the joint pair: kg·m² between two revolute joints, kg
    /// between two prismatic joints, kg·m across kinds. It satisfies
    /// `τ = M(q)·q̈ + C(q, q̇)·q̇ + g(q)` with the efforts of
    /// [`Self::inverse_dynamics`]. Rows and columns of fixed joints are zero.
    ///
    /// `inertia` and the joint coordinates are validated as in
    /// [`Self::inverse_dynamics`]; on error `out_mass_matrix` is untouched.
    pub fn mass_matrix(
        &self,
        inertia: &CuChainInertia<N>,
        positions: &[CuJointPosition; N],
        out_mass_matrix: &mut [[f64; N]; N],
    ) -> CuResult<()> {
        inertia.validate()?;
        let state = self.chain_state(positions, None)?;
        let bodies = inertia.in_base(&state);
        let mut composite = RigidInertia::default();
        let mut j = N;
        while j > 0 {
            j -= 1;
            composite.add(&bodies[j]);
            let force = composite.apply(&state.axis[j]);
            let mut i = 0;
            while i <= j {
                let value = dot6(&state.axis[i], &force);
                out_mass_matrix[i][j] = value;
                out_mass_matrix[j][i] = value;
                i += 1;
            }
        }
        Ok(())
    }

    /// Computes the Coriolis and centrifugal efforts `C(q, q̇)·q̇`, in place.
    ///
    /// These are the efforts of [`Self::inverse_dynamics`] with zero
    /// acceleration and zero gravity, computed without forming `C`. Fixed
    /// joints yield [`CuJointEffort::Fixed`]. Inputs are validated as in
    /// [`Self::inverse_dynamics`]; on error `out_efforts` is untouched.
    pub fn coriolis_vector(
        &self,
        inertia: &CuChainInertia<N>,
        positions: &[CuJointPosition; N],
        velocities: &[CuJointVelocity; N],
        out_efforts: &mut [CuJointEffort; N],
    ) -> CuResult<()> {
        inertia.validate()?;
        let state = self.chain_state(positions, Some(velocities))?;
        let bodies = inertia.in_base(&state);
        let mut forces = [ZERO6; N];
        let mut acc = ZERO6;
        let mut i = 0;
        while i < N {
            acc = add6(acc, state.bias[i]);
            forces[i] = bodies[i].net_force(&state.vel[i], &acc);
            i += 1;
        }
        let mut composite = ZERO6;
        let mut i = N;
        while i > 0 {
            i -= 1;
            composite = add6(composite, forces[i]);
            out_efforts[i] =
                CuJointEffort::from_position(positions[i], dot6(&state.axis[i], &composite));
        }
        Ok(())
    }

    /// Computes the Coriolis matrix `C(q, q̇)`, in place.
    ///
    /// Uses the factorization for which `Ṁ(q) − 2·C(q, q̇)` is skew-symmetric
    /// (passivity), the property adaptive and passivity-based controllers
    /// (Slotine-Li) rely on. `C(q, q̇)·q̇` equals [`Self::coriolis_vector`].
    /// Row `i`, column `j` maps velocity of joint `j` to effort at joint `i`, in
    /// SI units; rows and columns of fixed joints are zero. Inputs are
    /// validated as in [`Self::inverse_dynamics`]; on error `out_coriolis` is
    /// untouched.
    pub fn coriolis_matrix(
        &self,
        inertia: &CuChainInertia<N>,
        positions: &[CuJointPosition; N],
        velocities: &[CuJointVelocity; N],
        out_coriolis: &mut [[f64; N]; N],
    ) -> CuResult<()> {
        inertia.validate()?;
        let state = self.chain_state(positions, Some(velocities))?;
        let bodies = inertia.in_base(&state);
        // With base-frame axes S_k and Ṡ_k = v_k × S_k, the matrix is
        // C[a][b] = S_aᵀ (Iᶜ_m Ṡ_b + Bᶜ_m S_b), m = max(a, b), where Iᶜ and Bᶜ
        // sum the link inertias I_k and B_k = ½((v_k×*)I_k − I_k(v_k×) + (I_k v_k)×̄)
        // over the subtree. B_k v_k = v_k ×* I_k v_k, its symmetric part is
        // ½ İ_k, and its skew part makes Ṁ − 2C skew-symmetric.
        let mut axis_rate = [ZERO6; N];
        let mut i = 0;
        while i < N {
            axis_rate[i] = cross_motion(&state.vel[i], &state.axis[i]);
            i += 1;
        }
        let mut inertia_sum = ZERO66;
        let mut b_sum = ZERO66;
        let mut m = N;
        while m > 0 {
            m -= 1;
            let im = bodies[m].to_mat6();
            add_assign66(&mut inertia_sum, &im);
            let bm = coriolis_body_matrix(&im, &state.vel[m]);
            add_assign66(&mut b_sum, &bm);
            let s_m = state.axis[m];
            // Column m above the diagonal and the diagonal entry.
            let column = add6(
                mat6_vec(&inertia_sum, &axis_rate[m]),
                mat6_vec(&b_sum, &s_m),
            );
            let mut a = 0;
            while a <= m {
                out_coriolis[a][m] = dot6(&state.axis[a], &column);
                a += 1;
            }
            // Row m left of the diagonal: S_mᵀ Iᶜ Ṡ_b + S_mᵀ Bᶜ S_b.
            let row_i = mat6_vec(&inertia_sum, &s_m);
            let row_b = mat6_t_vec(&b_sum, &s_m);
            let mut b = 0;
            while b < m {
                out_coriolis[m][b] = dot6(&row_i, &axis_rate[b]) + dot6(&row_b, &state.axis[b]);
                b += 1;
            }
        }
        Ok(())
    }
}

/// `B = ½((v×*) I − I (v×) + (I v)×̄)` for one body with 6×6 inertia `I` and velocity `v`.
fn coriolis_body_matrix(inertia: &Mat6, v: &Vec6) -> Mat6 {
    let h = mat6_vec(inertia, v);
    let mut out = ZERO66;
    let mut col = 0;
    while col < 6 {
        let mut e = ZERO6;
        e[col] = 1.0;
        // Column `col` of each term applied to the unit vector e.
        let ie = mat6_vec(inertia, &e);
        let term1 = cross_force(v, &ie);
        let term2 = mat6_vec(inertia, &cross_motion(v, &e));
        let term3 = cross_force(&e, &h);
        let column = scale6(add6(sub6(term1, term2), term3), 0.5);
        let mut row = 0;
        while row < 6 {
            out[row][col] = column[row];
            row += 1;
        }
        col += 1;
    }
    out
}
