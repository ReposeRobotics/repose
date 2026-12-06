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
}
