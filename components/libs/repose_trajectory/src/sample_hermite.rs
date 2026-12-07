//! Cubic and quintic Hermite trajectory sampling.

use crate::CuTrajectoryPayload;
use crate::quintic;
use crate::sample::hold_accelerations;
use crate::sample::segment_index;
use cu29::prelude::*;
use cu29::units::si::acceleration::meter_per_second_squared;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_acceleration::radian_per_second_squared;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::Acceleration;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::AngularAcceleration;
use cu29::units::si::f64::AngularVelocity;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Time;
use cu29::units::si::f64::Velocity;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use cu29::units::si::velocity::meter_per_second;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;

impl<const N: usize, const MAX_POINTS: usize> CuTrajectoryPayload<N, MAX_POINTS> {
    /// Samples cubic Hermite interpolation using the stored positions and velocities.
    ///
    /// [`crate::parameterize`] and the non-S-curve profiles of
    /// [`crate::parameterize_cartesian_path`] validate their limits on this
    /// reconstruction; it preserves the continuous position and velocity at
    /// each stored knot.
    pub fn sample_cubic(
        &self,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
    ) -> CuResult<()> {
        self.sample_cubic_impl(t, out_positions, out_velocities, None)
    }

    #[inline]
    pub(crate) fn sample_cubic_impl(
        &self,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
        mut out_accelerations: Option<&mut [CuJointAcceleration; N]>,
    ) -> CuResult<()> {
        if self.is_empty() || self.len() > MAX_POINTS || !t.get::<second>().is_finite() {
            return Err(CuError::from("Invalid cubic trajectory or sample time"));
        }
        let pts = self.points();
        let ts = t.get::<second>();
        let last = pts.len() - 1;
        if last == 0 || ts <= pts[0].time_from_start.get::<second>() {
            *out_positions = pts[0].positions;
            *out_velocities = pts[0].velocities;
            hold_accelerations(out_positions, out_accelerations.as_deref_mut());
            return Ok(());
        }
        if ts >= pts[last].time_from_start.get::<second>() {
            *out_positions = pts[last].positions;
            *out_velocities = pts[last].velocities;
            hold_accelerations(out_positions, out_accelerations.as_deref_mut());
            return Ok(());
        }
        let i = segment_index(pts, ts);
        let a = &pts[i];
        let b = &pts[i + 1];
        let t0 = a.time_from_start.get::<second>();
        let duration = b.time_from_start.get::<second>() - t0;
        if !duration.is_finite() || duration <= 0.0 {
            return Err(CuError::from("Invalid trajectory segment duration"));
        }
        let u = (ts - t0) / duration;
        let inv_duration = 1.0 / duration;
        let inv_duration2 = if out_accelerations.is_some() {
            inv_duration * inv_duration
        } else {
            0.0
        };
        let w = 1.0 - u;
        let u2 = u * u;
        let h_dq = u2 * (3.0 - 2.0 * u);
        let h_v0 = duration * u * w * w;
        let h_v1 = -duration * u2 * w;
        let hv_dq = 6.0 * u * w * inv_duration;
        let hv_v0 = w * (1.0 - 3.0 * u);
        let hv_v1 = u * (3.0 * u - 2.0);
        let (ha_dq, ha_v0, ha_v1) = if out_accelerations.is_some() {
            (
                (6.0 - 12.0 * u) * inv_duration2,
                (6.0 * u - 4.0) * inv_duration,
                (6.0 * u - 2.0) * inv_duration,
            )
        } else {
            (0.0, 0.0, 0.0)
        };
        let basis_finite = inv_duration.is_finite()
            & inv_duration2.is_finite()
            & hv_dq.is_finite()
            & ha_dq.is_finite()
            & ha_v0.is_finite()
            & ha_v1.is_finite();
        for j in 0..N {
            let (q0, q1, v0, v1, is_revolute) = match (
                a.positions[j],
                b.positions[j],
                a.velocities[j],
                b.velocities[j],
            ) {
                (
                    CuJointPosition::Revolute(q0),
                    CuJointPosition::Revolute(q1),
                    CuJointVelocity::Revolute(v0),
                    CuJointVelocity::Revolute(v1),
                ) => (
                    q0.get::<radian>(),
                    q1.get::<radian>(),
                    v0.get::<radian_per_second>(),
                    v1.get::<radian_per_second>(),
                    true,
                ),
                (
                    CuJointPosition::Prismatic(q0),
                    CuJointPosition::Prismatic(q1),
                    CuJointVelocity::Prismatic(v0),
                    CuJointVelocity::Prismatic(v1),
                ) => (
                    q0.get::<meter>(),
                    q1.get::<meter>(),
                    v0.get::<meter_per_second>(),
                    v1.get::<meter_per_second>(),
                    false,
                ),
                (
                    CuJointPosition::Fixed,
                    CuJointPosition::Fixed,
                    CuJointVelocity::Fixed,
                    CuJointVelocity::Fixed,
                ) => {
                    out_positions[j] = CuJointPosition::Fixed;
                    out_velocities[j] = CuJointVelocity::Fixed;
                    if let Some(acc) = out_accelerations.as_deref_mut() {
                        acc[j] = CuJointAcceleration::Fixed;
                    }
                    continue;
                }
                _ => return Err(CuError::from("Trajectory joint kinds disagree")),
            };
            if !(q0.is_finite() & q1.is_finite() & v0.is_finite() & v1.is_finite()) {
                return Err(CuError::from("Non-finite trajectory knot"));
            }
            let dq = q1 - q0;
            let (pos, vel, a_val) = if basis_finite {
                let pos = q0 + dq * h_dq + v0 * h_v0 + v1 * h_v1;
                let vel = dq * hv_dq + v0 * hv_v0 + v1 * hv_v1;
                let a_val = if out_accelerations.is_some() {
                    dq * ha_dq + v0 * ha_v0 + v1 * ha_v1
                } else {
                    0.0
                };
                (pos, vel, a_val)
            } else {
                let aa = v0 * duration;
                let bb = 3.0 * dq - 2.0 * aa - v1 * duration;
                let cc = -2.0 * dq + aa + v1 * duration;
                let pos = q0 + u * (aa + u * (bb + u * cc));
                let vel = (aa + u * (2.0 * bb + 3.0 * cc * u)) / duration;
                let a_val = if out_accelerations.is_some() {
                    (2.0 * bb + 6.0 * cc * u) / (duration * duration)
                } else {
                    0.0
                };
                (pos, vel, a_val)
            };
            if is_revolute {
                out_positions[j] = CuJointPosition::Revolute(Angle::new::<radian>(pos));
                out_velocities[j] =
                    CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(vel));
            } else {
                out_positions[j] = CuJointPosition::Prismatic(Length::new::<meter>(pos));
                out_velocities[j] =
                    CuJointVelocity::Prismatic(Velocity::new::<meter_per_second>(vel));
            }
            if let Some(acc) = out_accelerations.as_deref_mut() {
                acc[j] = if is_revolute {
                    CuJointAcceleration::Revolute(AngularAcceleration::new::<
                        radian_per_second_squared,
                    >(a_val))
                } else {
                    CuJointAcceleration::Prismatic(Acceleration::new::<meter_per_second_squared>(
                        a_val,
                    ))
                };
            }
        }
        Ok(())
    }

    /// Samples the quintic Hermite motion through the stored knots.
    ///
    /// Each segment is the quintic matching position, velocity and
    /// acceleration at both knots, so all three are continuous across the
    /// trajectory and jerk is finite. [`crate::parameterize_cartesian_path`] with the
    /// S-curve profile verifies its limits on exactly this reconstruction. Sampling before the first
    /// or after the last knot holds that endpoint.
    pub fn sample_quintic(
        &self,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
    ) -> CuResult<()> {
        self.sample_quintic_impl(t, out_positions, out_velocities, None)
    }

    #[inline]
    pub(crate) fn sample_quintic_impl(
        &self,
        t: Time,
        out_positions: &mut [CuJointPosition; N],
        out_velocities: &mut [CuJointVelocity; N],
        mut out_accelerations: Option<&mut [CuJointAcceleration; N]>,
    ) -> CuResult<()> {
        if self.is_empty() || self.len() > MAX_POINTS || !t.get::<second>().is_finite() {
            return Err(CuError::from("Invalid quintic trajectory or sample time"));
        }
        let pts = self.points();
        let ts = t.get::<second>();
        let last = pts.len() - 1;
        if last == 0 || ts <= pts[0].time_from_start.get::<second>() {
            *out_positions = pts[0].positions;
            *out_velocities = pts[0].velocities;
            hold_accelerations(out_positions, out_accelerations.as_deref_mut());
            return Ok(());
        }
        if ts >= pts[last].time_from_start.get::<second>() {
            *out_positions = pts[last].positions;
            *out_velocities = pts[last].velocities;
            hold_accelerations(out_positions, out_accelerations.as_deref_mut());
            return Ok(());
        }
        let i = segment_index(pts, ts);
        let a = &pts[i];
        let b = &pts[i + 1];
        let t0 = a.time_from_start.get::<second>();
        let duration = b.time_from_start.get::<second>() - t0;
        if !duration.is_finite() || duration <= 0.0 {
            return Err(CuError::from("Invalid trajectory segment duration"));
        }
        let u = (ts - t0) / duration;
        let want_acc = out_accelerations.is_some();
        let basis = quintic::QuinticBasis::try_new(u, duration, want_acc);
        for j in 0..N {
            let (q, v, is_revolute) = match (
                a.positions[j],
                b.positions[j],
                a.velocities[j],
                b.velocities[j],
            ) {
                (
                    CuJointPosition::Revolute(q0),
                    CuJointPosition::Revolute(q1),
                    CuJointVelocity::Revolute(v0),
                    CuJointVelocity::Revolute(v1),
                ) => (
                    [q0.get::<radian>(), q1.get::<radian>()],
                    [v0.get::<radian_per_second>(), v1.get::<radian_per_second>()],
                    true,
                ),
                (
                    CuJointPosition::Prismatic(q0),
                    CuJointPosition::Prismatic(q1),
                    CuJointVelocity::Prismatic(v0),
                    CuJointVelocity::Prismatic(v1),
                ) => (
                    [q0.get::<meter>(), q1.get::<meter>()],
                    [v0.get::<meter_per_second>(), v1.get::<meter_per_second>()],
                    false,
                ),
                (
                    CuJointPosition::Fixed,
                    CuJointPosition::Fixed,
                    CuJointVelocity::Fixed,
                    CuJointVelocity::Fixed,
                ) => {
                    let a0 = a.accelerations[j].si_value();
                    let a1 = b.accelerations[j].si_value();
                    if !(a0.is_finite() & a1.is_finite()) {
                        return Err(CuError::from("Non-finite trajectory knot"));
                    }
                    out_positions[j] = CuJointPosition::Fixed;
                    out_velocities[j] = CuJointVelocity::Fixed;
                    if let Some(acc) = out_accelerations.as_deref_mut() {
                        acc[j] = CuJointAcceleration::Fixed;
                    }
                    continue;
                }
                _ => return Err(CuError::from("Trajectory joint kinds disagree")),
            };
            let acc_knots = [a.accelerations[j].si_value(), b.accelerations[j].si_value()];
            if !(q[0].is_finite()
                & q[1].is_finite()
                & v[0].is_finite()
                & v[1].is_finite()
                & acc_knots[0].is_finite()
                & acc_knots[1].is_finite())
            {
                return Err(CuError::from("Non-finite trajectory knot"));
            }
            let (pos, vel, acceleration) = if let Some(basis) = basis {
                let (pos, vel) = basis.eval_pv(q, v, acc_knots);
                let acceleration = if want_acc {
                    basis.eval_acc(q, v, acc_knots)
                } else {
                    0.0
                };
                (pos, vel, acceleration)
            } else {
                let (pos, vel, acceleration) =
                    quintic::Quintic::new(q, v, acc_knots, duration).eval(u);
                (pos, vel, if want_acc { acceleration } else { 0.0 })
            };
            if !(pos.is_finite() & vel.is_finite() & acceleration.is_finite()) {
                return Err(CuError::from("Non-finite trajectory knot"));
            }
            if is_revolute {
                out_positions[j] = CuJointPosition::Revolute(Angle::new::<radian>(pos));
                out_velocities[j] =
                    CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(vel));
            } else {
                out_positions[j] = CuJointPosition::Prismatic(Length::new::<meter>(pos));
                out_velocities[j] =
                    CuJointVelocity::Prismatic(Velocity::new::<meter_per_second>(vel));
            }
            if let Some(acc) = out_accelerations.as_deref_mut() {
                acc[j] = if is_revolute {
                    CuJointAcceleration::Revolute(AngularAcceleration::new::<
                        radian_per_second_squared,
                    >(acceleration))
                } else {
                    CuJointAcceleration::Prismatic(Acceleration::new::<meter_per_second_squared>(
                        acceleration,
                    ))
                };
            }
        }
        Ok(())
    }
}
