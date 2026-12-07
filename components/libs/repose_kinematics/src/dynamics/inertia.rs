//! Link and serial-chain rigid-body inertial parameters and physical plausibility validation.

use cu29::prelude::*;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Mass;
use cu29::units::si::f64::MomentOfInertia;
use cu29::units::si::length::meter;
use cu29::units::si::mass::kilogram;
use cu29::units::si::moment_of_inertia::kilogram_square_meter;
use serde::Deserialize;
use serde::Serialize;

/// Relative slack for the inertia tensor inequalities, absorbing float rounding of tabulated values.
const INERTIA_TOL: f64 = 1e-9;

/// Inertial parameters of one link: mass, centre of mass, and rotational inertia.
///
/// The centre of mass and the inertia tensor are expressed in the link frame
/// (the frame after the joint's motion transform). `inertia` holds the six
/// independent components of the symmetric tensor about the centre of mass in
/// kilogram square meters, ordered `[xx, yy, zz, xy, xz, yz]`. A point mass is
/// a positive `mass` with zero `inertia`; a massless link must be all zero.
///
/// The fields are public, so a value built or edited directly has not been
/// checked; [`Self::new`] and [`Self::validate`] do the checking.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuLinkInertia {
    /// Link mass.
    pub mass: Mass,
    /// Centre of mass in the link frame.
    pub center_of_mass: [Length; 3],
    /// Rotational inertia about the centre of mass in the link frame (`[xx, yy, zz, xy, xz, yz]`).
    pub inertia: [MomentOfInertia; 6],
}

impl CuLinkInertia {
    /// Creates link inertial parameters, rejecting non-finite values, negative
    /// mass, and inertia tensors no rigid body could have.
    pub fn new(
        mass: Mass,
        center_of_mass: [Length; 3],
        inertia: [MomentOfInertia; 6],
    ) -> CuResult<Self> {
        let out = Self {
            mass,
            center_of_mass,
            inertia,
        };
        out.validate()?;
        Ok(out)
    }

    /// Checks finiteness, a non-negative mass, and physical plausibility of the
    /// inertia tensor. A massless link must have zero inertia.
    ///
    /// A rigid body's principal moments are non-negative and each is at most
    /// the sum of the other two. Both hold exactly when `(trace(I) / 2)·1 − I`
    /// is positive semi-definite, which is tested through its principal minors
    /// without an eigen-decomposition. A relative tolerance absorbs the
    /// rounding of tabulated values, so tensors on the boundary (point masses,
    /// thin rods, flat plates) pass.
    pub fn validate(&self) -> CuResult<()> {
        let mass = self.mass.get::<kilogram>();
        if !mass.is_finite() || mass < 0.0 {
            return Err(CuError::from("Link mass must be finite and non-negative"));
        }
        if self
            .center_of_mass
            .iter()
            .any(|c| !c.get::<meter>().is_finite())
        {
            return Err(CuError::from("Link centre of mass must be finite"));
        }
        let tensor = self.inertia.map(|v| v.get::<kilogram_square_meter>());
        if tensor.iter().any(|v| !v.is_finite()) {
            return Err(CuError::from("Link inertia components must be finite"));
        }
        let [xx, yy, zz, xy, xz, yz] = tensor;
        if mass == 0.0 {
            if tensor.iter().any(|v| *v != 0.0) {
                return Err(CuError::from("A massless link must have zero inertia"));
            }
            return Ok(());
        }
        if xx < 0.0 || yy < 0.0 || zz < 0.0 {
            return Err(CuError::from("Link inertia diagonal must be non-negative"));
        }
        // B = (trace / 2)·1 − I has the eigenvalues (λj + λk − λi) / 2 of the
        // principal moments λ, so B ⪰ 0 is the triangle inequality on the
        // principal moments, and it implies I ⪰ 0. B is positive semi-definite
        // when all seven of its principal minors are non-negative.
        let trace = xx + yy + zz;
        let half = trace / 2.0;
        let (bx, by, bz) = (half - xx, half - yy, half - zz);
        if bx < -INERTIA_TOL * trace || by < -INERTIA_TOL * trace || bz < -INERTIA_TOL * trace {
            return Err(CuError::from(
                "Link inertia violates the triangle inequalities",
            ));
        }
        let scale = trace / 3.0;
        let minor_tol = INERTIA_TOL * scale * scale;
        let det = bx * (by * bz - yz * yz) - xy * (xy * bz + yz * xz) - xz * (xy * yz + by * xz);
        if bx * by - xy * xy < -minor_tol
            || bx * bz - xz * xz < -minor_tol
            || by * bz - yz * yz < -minor_tol
            || det < -minor_tol * scale
        {
            return Err(CuError::from(
                "Link inertia principal moments violate the triangle inequalities",
            ));
        }
        Ok(())
    }

    /// The ten standard inertial parameters, linear in the dynamics.
    ///
    /// Ordered `[m, m·c_x, m·c_y, m·c_z, I_xx, I_yy, I_zz, I_xy, I_xz, I_yz]`
    /// in SI units (kg, kg·m, kg·m²): the mass, the first moment of mass, and
    /// the inertia tensor about the **link frame origin** (not the centre of
    /// mass), all in the link frame. The tensor entries are matrix entries, in
    /// the same sign convention as [`Self::inertia`]. Joint efforts are linear
    /// in these values, which is what
    /// [`CuKinematicChain::inertial_regressor`](crate::CuKinematicChain::inertial_regressor)
    /// exploits; [`Self::from_parameters`] converts back.
    pub fn parameters(&self) -> [f64; 10] {
        let m = self.mass.get::<kilogram>();
        let [cx, cy, cz] = self.center_of_mass.map(|c| c.get::<meter>());
        let [xx, yy, zz, xy, xz, yz] = self.inertia.map(|v| v.get::<kilogram_square_meter>());
        // Parallel-axis shift from the centre of mass to the link origin.
        [
            m,
            m * cx,
            m * cy,
            m * cz,
            xx + m * (cy * cy + cz * cz),
            yy + m * (cx * cx + cz * cz),
            zz + m * (cx * cx + cy * cy),
            xy - m * cx * cy,
            xz - m * cx * cz,
            yz - m * cy * cz,
        ]
    }

    /// Recovers link inertial parameters from the ten standard parameters of
    /// [`Self::parameters`], validating the result.
    ///
    /// Identified parameter sets are often not physically consistent; those
    /// are rejected here (negative mass, first moment without mass, inertia
    /// violating the triangle inequalities about the centre of mass).
    pub fn from_parameters(parameters: [f64; 10]) -> CuResult<Self> {
        if parameters.iter().any(|v| !v.is_finite()) {
            return Err(CuError::from("Inertial parameters must be finite"));
        }
        let [m, hx, hy, hz, ixx, iyy, izz, ixy, ixz, iyz] = parameters;
        let com = if m == 0.0 {
            if hx != 0.0 || hy != 0.0 || hz != 0.0 {
                return Err(CuError::from(
                    "A massless link must have a zero first moment of mass",
                ));
            }
            [0.0; 3]
        } else {
            [hx / m, hy / m, hz / m]
        };
        let [cx, cy, cz] = com;
        Self::new(
            Mass::new::<kilogram>(m),
            com.map(Length::new::<meter>),
            [
                ixx - m * (cy * cy + cz * cz),
                iyy - m * (cx * cx + cz * cz),
                izz - m * (cx * cx + cy * cy),
                ixy + m * cx * cy,
                ixz + m * cx * cz,
                iyz + m * cy * cz,
            ]
            .map(MomentOfInertia::new::<kilogram_square_meter>),
        )
    }
}

/// Compile-time sized inertial parameters of an $N$-DOF serial chain.
///
/// Entry `i` is the rigid body moved by joint `i` (the joint's child link,
/// including any links folded into it across fixed joints), expressed in link
/// frame `i`. Pairs with [`CuKinematicChain`](crate::CuKinematicChain) in
/// [`CuKinematicChain::inverse_dynamics`](crate::CuKinematicChain::inverse_dynamics) and
/// [`CuKinematicChain::gravity_compensation`](crate::CuKinematicChain::gravity_compensation).
///
/// [`Self::new`] and deserialization both validate every link, so bad
/// parameters fail where they are loaded. Reflection can still write the links
/// in place, which is why
/// [`CuKinematicChain::inverse_dynamics`](crate::CuKinematicChain::inverse_dynamics)
/// validates again on every call instead of relying on this type.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
#[serde(try_from = "CuChainInertiaUnchecked<N>")]
pub struct CuChainInertia<const N: usize> {
    #[serde(with = "crate::serde_arrays::link_inertia_array")]
    pub(super) links: [CuLinkInertia; N],
}

/// Wire form of [`CuChainInertia`], validated on its way in.
#[derive(Deserialize)]
#[serde(rename = "CuChainInertia", deny_unknown_fields)]
struct CuChainInertiaUnchecked<const N: usize> {
    #[serde(with = "crate::serde_arrays::link_inertia_array")]
    links: [CuLinkInertia; N],
}

impl<const N: usize> TryFrom<CuChainInertiaUnchecked<N>> for CuChainInertia<N> {
    type Error = CuError;

    fn try_from(unchecked: CuChainInertiaUnchecked<N>) -> CuResult<Self> {
        Self::new(unchecked.links)
    }
}

impl<const N: usize> CuChainInertia<N> {
    /// Creates chain inertial parameters, validating every link.
    pub fn new(links: [CuLinkInertia; N]) -> CuResult<Self> {
        let out = Self { links };
        out.validate()?;
        Ok(out)
    }

    /// Checks every link's mass, centre of mass, and inertia tensor.
    pub fn validate(&self) -> CuResult<()> {
        let mut i = 0;
        while i < N {
            self.links[i].validate()?;
            i += 1;
        }
        Ok(())
    }

    /// Borrows the per-link inertial parameters.
    pub const fn links(&self) -> &[CuLinkInertia; N] {
        &self.links
    }

    /// Writes every link's standard parameters ([`CuLinkInertia::parameters`]) in place.
    ///
    /// Row `i` is link `i`. Together with
    /// [`CuKinematicChain::inertial_regressor`](crate::CuKinematicChain::inertial_regressor)
    /// this gives `τ_j = Σ_i Σ_k Y[j][i][k] · θ[i][k]`.
    pub fn write_parameters(&self, out_parameters: &mut [[f64; 10]; N]) {
        let mut i = 0;
        while i < N {
            out_parameters[i] = self.links[i].parameters();
            i += 1;
        }
    }

    /// Builds chain inertial parameters from per-link standard parameters,
    /// for example a least-squares fit against
    /// [`CuKinematicChain::inertial_regressor`](crate::CuKinematicChain::inertial_regressor).
    ///
    /// Every link goes through [`CuLinkInertia::from_parameters`], so
    /// physically inconsistent fits are rejected.
    pub fn from_parameters(parameters: &[[f64; 10]; N]) -> CuResult<Self> {
        let mut links = [CuLinkInertia::default(); N];
        let mut i = 0;
        while i < N {
            links[i] = CuLinkInertia::from_parameters(parameters[i])?;
            i += 1;
        }
        Ok(Self { links })
    }
}
