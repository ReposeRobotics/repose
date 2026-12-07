//! Spatial (6D) vector algebra and the shared kinematic pass behind the rigid-body algorithms.
//!
//! Spatial vectors are ordered angular first: a motion vector is `[ω; v]` and a
//! force vector is `[n; f]`, both expressed in the chain base frame and taken
//! about the base origin (Plücker coordinates). Working in one frame removes the
//! per-link spatial transforms from the recursions: composite and articulated
//! inertias accumulate by plain addition.

use super::CuChainInertia;
use crate::chain::CuJointType;
use crate::chain::CuKinematicChain;
use crate::joint::CuJointAcceleration;
use crate::joint::CuJointEffort;
use crate::joint::CuJointPosition;
use crate::joint::CuJointVelocity;
use cu29::prelude::*;
use cu29::units::si::acceleration::meter_per_second_squared;
use cu29::units::si::f64::Acceleration;

pub(super) type Vec3 = [f64; 3];
pub(super) type Mat3 = [[f64; 3]; 3];
pub(super) type Vec6 = [f64; 6];
pub(super) type Mat6 = [[f64; 6]; 6];

pub(super) const ZERO6: Vec6 = [0.0; 6];
pub(super) const ZERO66: Mat6 = [[0.0; 6]; 6];

/// Rigid-body inertia about the base origin: mass, first moment `h = m·c`, and
/// the rotational inertia `I_o` about the origin.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct RigidInertia {
    pub(super) mass: f64,
    pub(super) h: Vec3,
    pub(super) io: Mat3,
}

impl RigidInertia {
    /// Builds the inertia from the ten standard parameters
    /// `[m, h_x, h_y, h_z, I_xx, I_yy, I_zz, I_xy, I_xz, I_yz]` (origin-referred).
    pub(super) fn from_parameters(p: &[f64; 10]) -> Self {
        Self {
            mass: p[0],
            h: [p[1], p[2], p[3]],
            io: [[p[4], p[7], p[8]], [p[7], p[5], p[9]], [p[8], p[9], p[6]]],
        }
    }

    /// Re-expresses a link-frame inertia in the base frame given the link pose `(r, p)`.
    pub(super) fn in_base(&self, r: &Mat3, p: &Vec3) -> Self {
        // Rotate, then move the reference point from the link origin to the base
        // origin with the parallel-axis rule written in terms of the first
        // moment h, which needs no division by the mass.
        let h_rot = mat_vec(r, &self.h);
        let io_rot = mat_mul(&mat_mul(r, &self.io), &transpose(r));
        // I_o' = I_o + m([p]×ᵀ[p]×) + [p]×ᵀ[h]× + [h]×ᵀ[p]×, with h the rotated first moment.
        let px = skew(p);
        let hx = skew(&h_rot);
        let mut io = io_rot;
        let pp = mat_mul(&transpose(&px), &px);
        let ph = mat_mul(&transpose(&px), &hx);
        let hp = mat_mul(&transpose(&hx), &px);
        let mut a = 0;
        while a < 3 {
            let mut b = 0;
            while b < 3 {
                io[a][b] += self.mass * pp[a][b] + ph[a][b] + hp[a][b];
                b += 1;
            }
            a += 1;
        }
        Self {
            mass: self.mass,
            h: add3(h_rot, scale3(*p, self.mass)),
            io,
        }
    }

    pub(super) fn add(&mut self, other: &Self) {
        self.mass += other.mass;
        self.h = add3(self.h, other.h);
        let mut a = 0;
        while a < 3 {
            let mut b = 0;
            while b < 3 {
                self.io[a][b] += other.io[a][b];
                b += 1;
            }
            a += 1;
        }
    }

    /// Spatial momentum `I·v` of motion `v = [ω; u]`.
    pub(super) fn apply(&self, v: &Vec6) -> Vec6 {
        let w = [v[0], v[1], v[2]];
        let u = [v[3], v[4], v[5]];
        let n = add3(mat_vec(&self.io, &w), cross3(self.h, u));
        let f = sub3(scale3(u, self.mass), cross3(self.h, w));
        [n[0], n[1], n[2], f[0], f[1], f[2]]
    }

    /// Net spatial force `I·a + v ×* (I·v)` needed for motion `v` with acceleration `a`.
    pub(super) fn net_force(&self, v: &Vec6, a: &Vec6) -> Vec6 {
        add6(self.apply(a), cross_force(v, &self.apply(v)))
    }

    /// Dense 6×6 form of the inertia.
    pub(super) fn to_mat6(self) -> Mat6 {
        let hx = skew(&self.h);
        let mut out = ZERO66;
        let mut a = 0;
        while a < 3 {
            let mut b = 0;
            while b < 3 {
                out[a][b] = self.io[a][b];
                out[a][b + 3] = hx[a][b];
                out[a + 3][b] = -hx[a][b];
                b += 1;
            }
            out[a + 3][a + 3] = self.mass;
            a += 1;
        }
        out
    }
}

/// Per-link quantities of the kinematic pass, all in the base frame.
pub(super) struct ChainState<const N: usize> {
    /// Link frame orientations.
    pub(super) rot: [Mat3; N],
    /// Link frame origins.
    pub(super) org: [Vec3; N],
    /// Joint motion axes `S_i` (zero for fixed joints).
    pub(super) axis: [Vec6; N],
    /// Link spatial velocities `v_i`.
    pub(super) vel: [Vec6; N],
    /// Velocity-product accelerations `c_i = v_i × S_i q̇_i`.
    pub(super) bias: [Vec6; N],
}

impl<const N: usize> CuKinematicChain<N> {
    /// Places every link in the base frame and propagates the joint velocities.
    ///
    /// `velocities` of `None` means the chain is at rest. Validates every joint
    /// coordinate (through the motion transform) and the velocity units.
    pub(super) fn chain_state(
        &self,
        positions: &[CuJointPosition; N],
        velocities: Option<&[CuJointVelocity; N]>,
    ) -> CuResult<ChainState<N>> {
        let qd = match velocities {
            Some(v) => joint_rates(positions, v)?,
            None => [0.0; N],
        };
        let mut state = ChainState {
            rot: [[[0.0; 3]; 3]; N],
            org: [[0.0; 3]; N],
            axis: [ZERO6; N],
            vel: [ZERO6; N],
            bias: [ZERO6; N],
        };
        let mut r_prev: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let mut p_prev: Vec3 = [0.0; 3];
        let mut v_prev = ZERO6;
        let joints = self.joints();
        let mut i = 0;
        while i < N {
            let spec = joints[i];
            let step = spec
                .origin_transform()
                .compose(spec.motion_transform(positions[i])?);
            let m = step.to_matrix();
            let r_local = [
                [m[0][0], m[0][1], m[0][2]],
                [m[1][0], m[1][1], m[1][2]],
                [m[2][0], m[2][1], m[2][2]],
            ];
            let p_local = [m[0][3], m[1][3], m[2][3]];
            let r = mat_mul(&r_prev, &r_local);
            let p = add3(p_prev, mat_vec(&r_prev, &p_local));
            let z = mat_vec(&r, &spec.axis.unit_vector());
            let s = match spec.joint_type {
                CuJointType::Revolute => {
                    let lin = cross3(p, z);
                    [z[0], z[1], z[2], lin[0], lin[1], lin[2]]
                }
                CuJointType::Prismatic => [0.0, 0.0, 0.0, z[0], z[1], z[2]],
                CuJointType::Fixed => ZERO6,
            };
            let v = add6(v_prev, scale6(s, qd[i]));
            state.rot[i] = r;
            state.org[i] = p;
            state.axis[i] = s;
            state.vel[i] = v;
            state.bias[i] = scale6(cross_motion(&v, &s), qd[i]);
            r_prev = r;
            p_prev = p;
            v_prev = v;
            i += 1;
        }
        Ok(state)
    }
}

impl<const N: usize> CuChainInertia<N> {
    /// Every link's inertia re-expressed in the base frame at the given chain state.
    pub(super) fn in_base(&self, state: &ChainState<N>) -> [RigidInertia; N] {
        let mut out = [RigidInertia::default(); N];
        let mut i = 0;
        while i < N {
            out[i] = RigidInertia::from_parameters(&self.links[i].parameters())
                .in_base(&state.rot[i], &state.org[i]);
            i += 1;
        }
        out
    }
}

/// Spatial acceleration of the base that models a uniform gravity field.
pub(super) fn gravity_acceleration(gravity: &[Acceleration; 3]) -> CuResult<Vec6> {
    let mut out = ZERO6;
    let mut k = 0;
    while k < 3 {
        let g = gravity[k].get::<meter_per_second_squared>();
        if !g.is_finite() {
            return Err(CuError::from("repose_kinematics: non-finite gravity"));
        }
        out[k + 3] = -g;
        k += 1;
    }
    Ok(out)
}

/// SI joint rates after checking unit agreement with the positions and finiteness.
pub(super) fn joint_rates<const N: usize>(
    positions: &[CuJointPosition; N],
    velocities: &[CuJointVelocity; N],
) -> CuResult<[f64; N]> {
    let mut out = [0.0; N];
    let mut i = 0;
    while i < N {
        if !velocity_matches(positions[i], velocities[i]) {
            return Err(CuError::from(
                "Joint state units disagree across position and velocity",
            ));
        }
        out[i] = velocities[i].si_value();
        if !out[i].is_finite() {
            return Err(CuError::from(
                "repose_kinematics: non-finite joint velocity",
            ));
        }
        i += 1;
    }
    Ok(out)
}

/// SI joint accelerations after checking unit agreement with the positions and finiteness.
pub(super) fn joint_accelerations<const N: usize>(
    positions: &[CuJointPosition; N],
    accelerations: &[CuJointAcceleration; N],
) -> CuResult<[f64; N]> {
    let mut out = [0.0; N];
    let mut i = 0;
    while i < N {
        if !acceleration_matches(positions[i], accelerations[i]) {
            return Err(CuError::from(
                "Joint state units disagree across position and acceleration",
            ));
        }
        out[i] = accelerations[i].si_value();
        if !out[i].is_finite() {
            return Err(CuError::from(
                "repose_kinematics: non-finite joint acceleration",
            ));
        }
        i += 1;
    }
    Ok(out)
}

/// SI joint efforts after checking unit agreement with the positions and finiteness.
pub(super) fn joint_efforts<const N: usize>(
    positions: &[CuJointPosition; N],
    efforts: &[CuJointEffort; N],
) -> CuResult<[f64; N]> {
    let mut out = [0.0; N];
    let mut i = 0;
    while i < N {
        if !matches!(
            (positions[i], efforts[i]),
            (CuJointPosition::Revolute(_), CuJointEffort::Revolute(_))
                | (CuJointPosition::Prismatic(_), CuJointEffort::Prismatic(_))
                | (CuJointPosition::Fixed, CuJointEffort::Fixed)
        ) {
            return Err(CuError::from(
                "Joint state units disagree across position and effort",
            ));
        }
        out[i] = efforts[i].si_value();
        if !out[i].is_finite() {
            return Err(CuError::from("repose_kinematics: non-finite joint effort"));
        }
        i += 1;
    }
    Ok(out)
}

pub(super) fn velocity_matches(position: CuJointPosition, velocity: CuJointVelocity) -> bool {
    matches!(
        (position, velocity),
        (CuJointPosition::Revolute(_), CuJointVelocity::Revolute(_))
            | (CuJointPosition::Prismatic(_), CuJointVelocity::Prismatic(_))
            | (CuJointPosition::Fixed, CuJointVelocity::Fixed)
    )
}

pub(super) fn acceleration_matches(
    position: CuJointPosition,
    acceleration: CuJointAcceleration,
) -> bool {
    matches!(
        (position, acceleration),
        (
            CuJointPosition::Revolute(_),
            CuJointAcceleration::Revolute(_)
        ) | (
            CuJointPosition::Prismatic(_),
            CuJointAcceleration::Prismatic(_)
        ) | (CuJointPosition::Fixed, CuJointAcceleration::Fixed)
    )
}

pub(super) fn add3(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub(super) fn sub3(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(super) fn scale3(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub(super) fn dot3(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(super) fn cross3(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(super) fn mat_vec(m: &Mat3, v: &Vec3) -> Vec3 {
    [dot3(m[0], *v), dot3(m[1], *v), dot3(m[2], *v)]
}

fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    let mut i = 0;
    while i < 3 {
        let mut j = 0;
        while j < 3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            j += 1;
        }
        i += 1;
    }
    out
}

fn transpose(m: &Mat3) -> Mat3 {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

fn skew(v: &Vec3) -> Mat3 {
    [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]
}

pub(super) fn add6(a: Vec6, b: Vec6) -> Vec6 {
    let mut out = a;
    let mut k = 0;
    while k < 6 {
        out[k] += b[k];
        k += 1;
    }
    out
}

pub(super) fn sub6(a: Vec6, b: Vec6) -> Vec6 {
    let mut out = a;
    let mut k = 0;
    while k < 6 {
        out[k] -= b[k];
        k += 1;
    }
    out
}

pub(super) fn scale6(a: Vec6, s: f64) -> Vec6 {
    a.map(|x| x * s)
}

pub(super) fn dot6(a: &Vec6, b: &Vec6) -> f64 {
    let mut out = 0.0;
    let mut k = 0;
    while k < 6 {
        out += a[k] * b[k];
        k += 1;
    }
    out
}

pub(super) fn mat6_vec(m: &Mat6, v: &Vec6) -> Vec6 {
    let mut out = ZERO6;
    let mut i = 0;
    while i < 6 {
        out[i] = dot6(&m[i], v);
        i += 1;
    }
    out
}

pub(super) fn add_assign66(a: &mut Mat6, b: &Mat6) {
    let mut i = 0;
    while i < 6 {
        let mut j = 0;
        while j < 6 {
            a[i][j] += b[i][j];
            j += 1;
        }
        i += 1;
    }
}

/// `mᵀ·v`.
pub(super) fn mat6_t_vec(m: &Mat6, v: &Vec6) -> Vec6 {
    let mut out = ZERO6;
    let mut i = 0;
    while i < 6 {
        let mut k = 0;
        while k < 6 {
            out[k] += m[i][k] * v[i];
            k += 1;
        }
        i += 1;
    }
    out
}

/// Motion cross product `v × m`.
pub(super) fn cross_motion(v: &Vec6, m: &Vec6) -> Vec6 {
    let w = [v[0], v[1], v[2]];
    let u = [v[3], v[4], v[5]];
    let mw = [m[0], m[1], m[2]];
    let mu = [m[3], m[4], m[5]];
    let ang = cross3(w, mw);
    let lin = add3(cross3(w, mu), cross3(u, mw));
    [ang[0], ang[1], ang[2], lin[0], lin[1], lin[2]]
}

/// Force cross product `v ×* f`.
pub(super) fn cross_force(v: &Vec6, f: &Vec6) -> Vec6 {
    let w = [v[0], v[1], v[2]];
    let u = [v[3], v[4], v[5]];
    let n = [f[0], f[1], f[2]];
    let ff = [f[3], f[4], f[5]];
    let ang = add3(cross3(w, n), cross3(u, ff));
    let lin = cross3(w, ff);
    [ang[0], ang[1], ang[2], lin[0], lin[1], lin[2]]
}
