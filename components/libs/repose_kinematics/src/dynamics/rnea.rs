//! Recursive Newton-Euler inverse dynamics and gravity compensation for serial chains.

use super::CuChainInertia;
use super::CuInverseDynamicsInput;
use crate::chain::CuJointType;
use crate::chain::CuKinematicChain;
use crate::joint::CuJointAcceleration;
use crate::joint::CuJointEffort;
use crate::joint::CuJointPosition;
use crate::joint::CuJointVelocity;
use cu29::prelude::*;
use cu29::units::si::acceleration::meter_per_second_squared;
use cu29::units::si::f64::Acceleration;
use cu29::units::si::f64::Force;
use cu29::units::si::f64::Torque;
use cu29::units::si::force::newton;
use cu29::units::si::length::meter;
use cu29::units::si::mass::kilogram;
use cu29::units::si::moment_of_inertia::kilogram_square_meter;
use cu29::units::si::torque::newton_meter;

impl<const N: usize> CuKinematicChain<N> {
    /// Computes the joint efforts for the given motion by recursive Newton-Euler, in place.
    ///
    /// Given positions, velocities, accelerations, and gravity, writes the
    /// torque (revolute joints) or force (prismatic joints) each joint must
    /// exert into `out_efforts`. Fixed joints yield [`CuJointEffort::Fixed`].
    /// No tip load is modeled.
    ///
    /// Every input is checked on each call: `inertia` through
    /// [`CuChainInertia::validate`], because reflection can alter one after
    /// its validating constructor ran, and the joint state for finiteness and
    /// unit-kind agreement with the chain. Invalid input returns an error
    /// before `out_efforts` is written.
    pub fn inverse_dynamics(
        &self,
        inertia: &CuChainInertia<N>,
        input: &CuInverseDynamicsInput<N>,
        out_efforts: &mut [CuJointEffort; N],
    ) -> CuResult<()> {
        inertia.validate()?;
        let mut gravity = [0.0; 3];
        let mut k = 0;
        while k < 3 {
            gravity[k] = input.gravity[k].get::<meter_per_second_squared>();
            if !gravity[k].is_finite() {
                return Err(CuError::from("repose_kinematics: non-finite gravity"));
            }
            k += 1;
        }
        let joints = self.joints();
        let links = inertia.links();
        let mut qd = [0.0; N];
        let mut qdd = [0.0; N];
        let mut i = 0;
        while i < N {
            if !velocity_matches(input.positions[i], input.velocities[i])
                || !acceleration_matches(input.positions[i], input.accelerations[i])
            {
                return Err(CuError::from(
                    "Joint state units disagree across position, velocity, and acceleration",
                ));
            }
            qd[i] = input.velocities[i].si_value();
            qdd[i] = input.accelerations[i].si_value();
            if !qd[i].is_finite() || !qdd[i].is_finite() {
                return Err(CuError::from(
                    "repose_kinematics: non-finite joint velocity or acceleration",
                ));
            }
            i += 1;
        }

        let mut rot = [[[0.0; 3]; 3]; N];
        let mut org = [[0.0; 3]; N];
        let mut omega = [[0.0; 3]; N];
        let mut alpha = [[0.0; 3]; N];
        let mut acc = [[0.0; 3]; N];
        let mut acc_com = [[0.0; 3]; N];

        // Base frame: at rest, accelerating against gravity so weight appears
        // as an inertial load on every link.
        let mut w_prev = [0.0; 3];
        let mut a_prev = [0.0; 3];
        let mut v_prev = [-gravity[0], -gravity[1], -gravity[2]];

        let mut i = 0;
        while i < N {
            let spec = joints[i];
            // Also validates the coordinate against the joint type and limits.
            let step = spec
                .origin_transform()
                .compose(spec.motion_transform(input.positions[i])?);
            let m = step.to_matrix();
            let r = [
                [m[0][0], m[0][1], m[0][2]],
                [m[1][0], m[1][1], m[1][2]],
                [m[2][0], m[2][1], m[2][2]],
            ];
            let p = [m[0][3], m[1][3], m[2][3]];
            rot[i] = r;
            org[i] = p;
            let axis = spec.axis.unit_vector();
            let rtw = mat_t_vec(&r, &w_prev);
            let rta = mat_t_vec(&r, &a_prev);
            let transported = mat_t_vec(
                &r,
                &add3(
                    v_prev,
                    add3(cross3(a_prev, p), cross3(w_prev, cross3(w_prev, p))),
                ),
            );
            match spec.joint_type {
                CuJointType::Revolute => {
                    omega[i] = add3(rtw, scale3(axis, qd[i]));
                    alpha[i] = add3(
                        add3(rta, scale3(cross3(rtw, axis), qd[i])),
                        scale3(axis, qdd[i]),
                    );
                    acc[i] = transported;
                }
                CuJointType::Prismatic => {
                    omega[i] = rtw;
                    alpha[i] = rta;
                    acc[i] = add3(
                        add3(transported, scale3(cross3(rtw, axis), 2.0 * qd[i])),
                        scale3(axis, qdd[i]),
                    );
                }
                CuJointType::Fixed => {
                    omega[i] = rtw;
                    alpha[i] = rta;
                    acc[i] = transported;
                }
            }
            let com = links[i].center_of_mass.map(|c| c.get::<meter>());
            acc_com[i] = add3(
                add3(acc[i], cross3(alpha[i], com)),
                cross3(omega[i], cross3(omega[i], com)),
            );
            w_prev = omega[i];
            a_prev = alpha[i];
            v_prev = acc[i];
            i += 1;
        }

        let mut f_next = [0.0; 3];
        let mut mu_next = [0.0; 3];
        let mut i = N;
        while i > 0 {
            i -= 1;
            let spec = joints[i];
            let link = links[i];
            let mass = link.mass.get::<kilogram>();
            let com = link.center_of_mass.map(|c| c.get::<meter>());
            let tensor = link.inertia.map(|v| v.get::<kilogram_square_meter>());
            let (rf, rmu, pp) = if i + 1 < N {
                (
                    mat_vec(&rot[i + 1], &f_next),
                    mat_vec(&rot[i + 1], &mu_next),
                    org[i + 1],
                )
            } else {
                (f_next, mu_next, [0.0; 3])
            };
            let f = add3(rf, scale3(acc_com[i], mass));
            let gyro = add3(
                inertia_mat_vec(&tensor, &alpha[i]),
                cross3(omega[i], inertia_mat_vec(&tensor, &omega[i])),
            );
            let mu = add3(
                add3(
                    add3(rmu, cross3(pp, rf)),
                    cross3(com, scale3(acc_com[i], mass)),
                ),
                gyro,
            );
            let axis = spec.axis.unit_vector();
            out_efforts[i] = match spec.joint_type {
                CuJointType::Revolute => {
                    CuJointEffort::Revolute(Torque::new::<newton_meter>(dot3(axis, mu)))
                }
                CuJointType::Prismatic => {
                    CuJointEffort::Prismatic(Force::new::<newton>(dot3(axis, f)))
                }
                CuJointType::Fixed => CuJointEffort::Fixed,
            };
            f_next = f;
            mu_next = mu;
        }
        Ok(())
    }

    /// Computes the joint efforts that hold the chain still at `positions`, in place.
    ///
    /// This is [`Self::inverse_dynamics`] with zero velocity and acceleration,
    /// so the result is the gravity load alone.
    ///
    /// # Example
    /// ```rust
    /// use cu29::units::si::acceleration::meter_per_second_squared;
    /// use cu29::units::si::angle::radian;
    /// use cu29::units::si::angular_velocity::radian_per_second;
    /// use cu29::units::si::f64::Acceleration;
    /// use cu29::units::si::f64::Angle;
    /// use cu29::units::si::f64::AngularVelocity;
    /// use cu29::units::si::f64::Length;
    /// use cu29::units::si::f64::Mass;
    /// use cu29::units::si::f64::MomentOfInertia;
    /// use cu29::units::si::length::meter;
    /// use cu29::units::si::mass::kilogram;
    /// use cu29::units::si::moment_of_inertia::kilogram_square_meter;
    /// use repose_kinematics::CuChainInertia;
    /// use repose_kinematics::CuJointAxis;
    /// use repose_kinematics::CuJointEffort;
    /// use repose_kinematics::CuJointLimits;
    /// use repose_kinematics::CuJointSpec;
    /// use repose_kinematics::CuKinematicChain;
    /// use repose_kinematics::CuLinkInertia;
    ///
    /// let chain = CuKinematicChain::new([CuJointSpec::revolute(
    ///     [Length::new::<meter>(0.0); 3],
    ///     [Angle::new::<radian>(0.0); 3],
    ///     CuJointAxis::PosY,
    ///     CuJointLimits::revolute(
    ///         Angle::new::<radian>(-core::f64::consts::PI),
    ///         Angle::new::<radian>(core::f64::consts::PI),
    ///         AngularVelocity::new::<radian_per_second>(2.0),
    ///     ),
    /// )]);
    /// let inertia = CuChainInertia::new([CuLinkInertia::new(
    ///     Mass::new::<kilogram>(2.0),
    ///     [
    ///         Length::new::<meter>(0.25),
    ///         Length::new::<meter>(0.0),
    ///         Length::new::<meter>(0.0),
    ///     ],
    ///     [MomentOfInertia::new::<kilogram_square_meter>(0.0); 6],
    /// )
    /// .unwrap()])
    /// .unwrap();
    /// let q = [Angle::new::<radian>(0.0).into()];
    /// let gravity = [
    ///     Acceleration::new::<meter_per_second_squared>(0.0),
    ///     Acceleration::new::<meter_per_second_squared>(0.0),
    ///     Acceleration::new::<meter_per_second_squared>(-9.81),
    /// ];
    /// let mut efforts = [CuJointEffort::default(); 1];
    /// chain
    ///     .gravity_compensation(&inertia, &q, gravity, &mut efforts)
    ///     .unwrap();
    /// // Holding torque: -m g l = -2 * 9.81 * 0.25 N·m.
    /// assert!((efforts[0].si_value() + 4.905).abs() < 1e-9);
    /// ```
    pub fn gravity_compensation(
        &self,
        inertia: &CuChainInertia<N>,
        positions: &[CuJointPosition; N],
        gravity: [Acceleration; 3],
        out_efforts: &mut [CuJointEffort; N],
    ) -> CuResult<()> {
        let mut velocities = [CuJointVelocity::default(); N];
        let mut accelerations = [CuJointAcceleration::default(); N];
        let mut i = 0;
        while i < N {
            velocities[i] = CuJointVelocity::from_coordinate(positions[i], 0.0);
            accelerations[i] = CuJointAcceleration::from_coordinate(positions[i], 0.0);
            i += 1;
        }
        let input = CuInverseDynamicsInput::new(positions, &velocities, &accelerations, gravity);
        self.inverse_dynamics(inertia, &input, out_efforts)
    }
}

fn velocity_matches(position: CuJointPosition, velocity: CuJointVelocity) -> bool {
    matches!(
        (position, velocity),
        (CuJointPosition::Revolute(_), CuJointVelocity::Revolute(_))
            | (CuJointPosition::Prismatic(_), CuJointVelocity::Prismatic(_))
            | (CuJointPosition::Fixed, CuJointVelocity::Fixed)
    )
}

fn acceleration_matches(position: CuJointPosition, acceleration: CuJointAcceleration) -> bool {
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

fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn mat_vec(m: &[[f64; 3]; 3], v: &[f64; 3]) -> [f64; 3] {
    [dot3(m[0], *v), dot3(m[1], *v), dot3(m[2], *v)]
}

fn mat_t_vec(m: &[[f64; 3]; 3], v: &[f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

/// Multiplies the symmetric tensor `[xx, yy, zz, xy, xz, yz]` by a vector.
fn inertia_mat_vec(tensor: &[f64; 6], v: &[f64; 3]) -> [f64; 3] {
    [
        tensor[0] * v[0] + tensor[3] * v[1] + tensor[4] * v[2],
        tensor[3] * v[0] + tensor[1] * v[1] + tensor[5] * v[2],
        tensor[4] * v[0] + tensor[5] * v[1] + tensor[2] * v[2],
    ]
}
