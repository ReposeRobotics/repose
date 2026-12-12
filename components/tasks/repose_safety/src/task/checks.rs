//! Allocation-free per-cycle checks used by [`CuSafetyShieldTask::evaluate`].

use super::CuSafetyShieldTask;
use crate::params::MAX_SWEEP_SAMPLES;
use crate::report::CuSafetyWitness;
use cu_spatial_payloads::Transform3D;
use cu29::prelude::*;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use repose_collision::CuCollisionEnv;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointLimits;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointType;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuRobotStatus;
use repose_trajectory::CuTrajectoryFollowOutput;

/// Relative slack for finite-difference velocity checks (floating-point noise).
const FD_VELOCITY_SLACK: f64 = 1e-9;

/// Collision and workspace evaluation of one configuration.
#[derive(Clone, Copy)]
pub(super) struct ConfigEval {
    pub(super) collision_dist_m: f64,
    pub(super) collision_witness: CuSafetyWitness,
    pub(super) in_collision: bool,
    pub(super) fence_dist_m: f64,
    pub(super) fence_witness: CuSafetyWitness,
}

impl ConfigEval {
    /// Tightest clearance and its witness across collision and fence checks.
    pub(super) fn tightest(&self) -> (f64, CuSafetyWitness) {
        if self.fence_dist_m < self.collision_dist_m {
            (self.fence_dist_m, self.fence_witness)
        } else {
            (self.collision_dist_m, self.collision_witness)
        }
    }
}

/// Outcome of sweeping a joint-space segment.
pub(super) enum SweepOutcome {
    /// Every sample is clear; tightest clearance seen (`INFINITY` if none sampled).
    Clear {
        min_dist_m: f64,
        witness: CuSafetyWitness,
    },
    /// A sample collides.
    Collision {
        dist_m: f64,
        witness: CuSafetyWitness,
    },
    /// A sample's TCP leaves the workspace.
    Fence {
        dist_m: f64,
        witness: CuSafetyWitness,
    },
    /// The segment needs more than [`MAX_SWEEP_SAMPLES`]; offending joint index.
    TooLong { joint: u16 },
    /// The scene failed validation against the robot model.
    InvalidScene,
}

/// Maps a faulted robot status to its witness.
pub(super) const fn fault_witness(status: CuRobotStatus) -> Option<CuSafetyWitness> {
    match status {
        CuRobotStatus::EmergencyStop => Some(CuSafetyWitness::EmergencyStop),
        CuRobotStatus::Fault(code) => Some(CuSafetyWitness::RobotFault { code }),
        CuRobotStatus::NotReady | CuRobotStatus::Ready => None,
    }
}

const fn velocity_kind_ok(joint_type: CuJointType, v: CuJointVelocity) -> bool {
    matches!(
        (joint_type, v),
        (CuJointType::Revolute, CuJointVelocity::Revolute(_))
            | (CuJointType::Prismatic, CuJointVelocity::Prismatic(_))
            | (CuJointType::Fixed, CuJointVelocity::Fixed)
    )
}

const fn acceleration_kind_ok(joint_type: CuJointType, a: CuJointAcceleration) -> bool {
    matches!(
        (joint_type, a),
        (CuJointType::Revolute, CuJointAcceleration::Revolute(_))
            | (CuJointType::Prismatic, CuJointAcceleration::Prismatic(_))
            | (CuJointType::Fixed, CuJointAcceleration::Fixed)
    )
}

impl<
    const N: usize,
    const M: usize,
    const MAX_OBS: usize,
    const MAX_ATTACHED: usize,
    const MAX_CONTACTS: usize,
> CuSafetyShieldTask<N, M, MAX_OBS, MAX_ATTACHED, MAX_CONTACTS>
{
    /// Returns the first joint whose position unit/finiteness, velocity, or
    /// acceleration is malformed (no range checks).
    pub(super) fn malformed_joint(&self, sp: &CuTrajectoryFollowOutput<N>) -> Option<u16> {
        (0..N)
            .find(|&j| {
                let joint = &self.chain.joints()[j];
                let (v, a) = (sp.velocities[j], sp.accelerations[j]);
                joint.limits.validate(sp.positions[j]).is_err()
                    || !v.si_value().is_finite()
                    || !a.si_value().is_finite()
                    || !velocity_kind_ok(joint.joint_type, v)
                    || !acceleration_kind_ok(joint.joint_type, a)
            })
            .map(|j| j as u16)
    }

    /// Validates an active setpoint's joint positions, velocities, and accelerations
    /// (units, finiteness, position range, `max_velocity`, `max_joint_acceleration`),
    /// returning the first offending joint index if invalid.
    pub(super) fn check_joint_limits(&self, sp: &CuTrajectoryFollowOutput<N>) -> Option<u16> {
        if let Some(j) = self.malformed_joint(sp) {
            return Some(j);
        }
        let max_a = self.params.max_joint_acceleration;
        (0..N)
            .find(|&j| {
                let limits = self.chain.joints()[j].limits;
                let max_v = limits.max_velocity().si_value();
                // Units and finiteness were validated above; only the range remains.
                let q = sp.positions[j].si_value();
                let in_range = matches!(limits, CuJointLimits::Continuous { .. })
                    || (q >= limits.lower().si_value() && q <= limits.upper().si_value());
                !in_range
                    || !max_v.is_finite()
                    || sp.velocities[j].si_value().abs() > max_v
                    || max_a.is_some_and(|max_a| sp.accelerations[j].si_value().abs() > max_a)
            })
            .map(|j| j as u16)
    }

    /// Signed joint displacement `to - from` (shortest arc for continuous joints).
    pub(super) fn joint_delta(&self, j: usize, from: CuJointPosition, to: CuJointPosition) -> f64 {
        let d = to.si_value() - from.si_value();
        if matches!(
            self.chain.joints()[j].limits,
            CuJointLimits::Continuous { .. }
        ) {
            libm::remainder(d, 2.0 * core::f64::consts::PI)
        } else {
            d
        }
    }

    /// Finite-difference velocity `(to - from) / cycle_period`, if configured.
    pub(super) fn finite_difference_velocity(
        &self,
        from: &[CuJointPosition; N],
        to: &[CuJointPosition; N],
    ) -> Option<[f64; N]> {
        let dt = self.params.cycle_period?.get::<second>();
        Some(core::array::from_fn(|j| {
            self.joint_delta(j, from[j], to[j]) / dt
        }))
    }

    /// First joint whose finite-difference speed exceeds its `max_velocity`.
    pub(super) fn finite_difference_violation(&self, v_fd: &[f64; N]) -> Option<u16> {
        (0..N)
            .find(|&j| {
                let max_v = self.chain.joints()[j].limits.max_velocity().si_value();
                !v_fd[j].is_finite() || v_fd[j].abs() > max_v * (1.0 + FD_VELOCITY_SLACK)
            })
            .map(|j| j as u16)
    }

    /// Measured joint velocities when every value is finite and of the right unit kind.
    pub(super) fn valid_measured_velocity(
        &self,
        state: Option<&CuJointStatePayload<N>>,
    ) -> Option<[f64; N]> {
        let state = state?;
        let ok = (0..N).all(|j| {
            let v = state.velocities[j];
            v.si_value().is_finite() && velocity_kind_ok(self.chain.joints()[j].joint_type, v)
        });
        ok.then(|| state.velocities.map(CuJointVelocity::si_value))
    }

    /// Evaluates collision and workspace clearance of `q` in `env`.
    ///
    /// `Ok(None)` means the scene failed validation against the robot model.
    pub(super) fn evaluate_config(
        &mut self,
        q: &[CuJointPosition; N],
        env: &CuCollisionEnv<'_>,
    ) -> CuResult<Option<ConfigEval>> {
        let mut frames = [Transform3D::<f64>::identity(); N];
        let mut ee = Transform3D::<f64>::identity();
        self.chain.forward_frames(q, &mut frames, &mut ee)?;
        let Ok(closest) =
            self.model
                .check_frames_with_closest(&frames, env, &mut self.scratch_report)
        else {
            return Ok(None);
        };
        let robot_shape_count = self.model.shape_count();
        let (fence_dist_m, fence_witness) = match &self.params.workspace {
            Some(ws) => {
                let mat = ee.to_matrix();
                ws.evaluate_point([mat[0][3], mat[1][3], mat[2][3]])
            }
            None => (f64::INFINITY, CuSafetyWitness::None),
        };
        Ok(Some(ConfigEval {
            collision_dist_m: self.scratch_report.min_signed_distance().get::<meter>(),
            collision_witness: closest
                .map(|c| CuSafetyWitness::from_contact(c, robot_shape_count))
                .unwrap_or(CuSafetyWitness::None),
            in_collision: !self.scratch_report.is_collision_free(),
            fence_dist_m,
            fence_witness,
        }))
    }

    /// Sweeps the straight joint-space segment `from -> to` at `sweep_resolution`,
    /// checking interior samples and, when `include_end`, the endpoint `to`.
    ///
    /// Without a `sweep_resolution` only the endpoint (if requested) is checked.
    pub(super) fn sweep(
        &mut self,
        from: &[CuJointPosition; N],
        to: &[CuJointPosition; N],
        env: &CuCollisionEnv<'_>,
        include_end: bool,
    ) -> CuResult<SweepOutcome> {
        let mut delta = [0.0_f64; N];
        let mut max_step = 0.0_f64;
        let mut max_joint = 0_u16;
        for j in 0..N {
            delta[j] = self.joint_delta(j, from[j], to[j]);
            if delta[j].abs() > max_step || !delta[j].is_finite() {
                max_step = delta[j].abs();
                max_joint = j as u16;
            }
        }
        let steps = match self.params.sweep_resolution {
            Some(resolution) => libm::ceil(max_step / resolution).max(1.0),
            None => 1.0,
        };
        if !steps.is_finite() || steps > MAX_SWEEP_SAMPLES as f64 {
            return Ok(SweepOutcome::TooLong { joint: max_joint });
        }
        let n = steps as usize;
        let last = if include_end { n } else { n - 1 };
        let mut min_dist_m = f64::INFINITY;
        let mut witness = CuSafetyWitness::None;
        for k in 1..=last {
            let q = if k == n {
                *to
            } else {
                let frac = k as f64 / n as f64;
                core::array::from_fn(|j| {
                    from[j].with_si_value(from[j].si_value() + frac * delta[j])
                })
            };
            let Some(eval) = self.evaluate_config(&q, env)? else {
                return Ok(SweepOutcome::InvalidScene);
            };
            if eval.in_collision {
                return Ok(SweepOutcome::Collision {
                    dist_m: eval.collision_dist_m,
                    witness: eval.collision_witness,
                });
            }
            if eval.fence_dist_m < 0.0 {
                return Ok(SweepOutcome::Fence {
                    dist_m: eval.fence_dist_m,
                    witness: eval.fence_witness,
                });
            }
            let (d, w) = eval.tightest();
            if d < min_dist_m {
                min_dist_m = d;
                witness = w;
            }
        }
        Ok(SweepOutcome::Clear {
            min_dist_m,
            witness,
        })
    }

    /// Linear braking extrapolation `clamp_to_limits(q + v * horizon)`.
    ///
    /// Non-finite extrapolations saturate to the bound in the direction of
    /// motion; for continuous or fixed joints the offending joint is returned.
    pub(super) fn braking_target(
        &self,
        q: &[CuJointPosition; N],
        v: &[f64; N],
        horizon_s: f64,
    ) -> CuResult<Result<[CuJointPosition; N], u16>> {
        let mut q_brake = *q;
        for (j, qb) in q_brake.iter_mut().enumerate() {
            let raw = q[j].si_value() + v[j] * horizon_s;
            if raw.is_finite() {
                *qb = qb.with_si_value(raw);
                continue;
            }
            let limits = self.chain.joints()[j].limits;
            match limits {
                CuJointLimits::Revolute { .. } | CuJointLimits::Prismatic { .. } => {
                    let bound = if raw.is_sign_positive() {
                        limits.upper()
                    } else {
                        limits.lower()
                    };
                    *qb = bound;
                }
                CuJointLimits::Continuous { .. } | CuJointLimits::Fixed => {
                    return Ok(Err(j as u16));
                }
            }
        }
        self.chain.clamp_to_limits(&mut q_brake)?;
        Ok(Ok(q_brake))
    }

    /// TCP linear speed `|J_v(q) * v|` from the geometric Jacobian rows `0..3`.
    pub(super) fn tcp_speed(jac: &[[f64; N]; 6], v: &[f64; N]) -> f64 {
        let mut lin = [0.0_f64; 3];
        for (row, out) in lin.iter_mut().enumerate() {
            *out = (0..N).map(|j| jac[row][j] * v[j]).sum();
        }
        libm::sqrt(lin[0] * lin[0] + lin[1] * lin[1] + lin[2] * lin[2])
    }
}
