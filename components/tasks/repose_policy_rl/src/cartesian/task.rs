//! [`CuCartesianActionTask`] execution and per-cycle report.

use super::math::limit_norm;
use super::math::rotation_vector_of;
use super::math::rpy_matrix;
use super::params::CARTESIAN_ACTION_WIDTH;
use super::params::CuCartesianActionParams;
use super::params::CuRotationEncoding;
use crate::payload::CuPolicyAction;
use crate::payload::CuPolicyStatus;
use bincode::Decode;
use bincode::Encode;
use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::DecodeError;
use bincode::error::EncodeError;
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::AngularVelocity;
use cu29::units::si::f64::Velocity;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use cu29::units::si::velocity::meter_per_second;
use repose_kinematics::CuDiffIkStatus;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuKinematicChain;
use repose_kinematics::CuRobotStatus;
use repose_kinematics::CuTwist6D;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;
use serde::Deserialize;
use serde::Serialize;

/// What [`CuCartesianActionTask`] did with the action this cycle, published
/// next to the setpoint so a log shows how much of the model's request was
/// executed.
#[derive(Default, Debug, Clone, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct CuCartesianActionReport {
    /// Status of this cycle's differential IK solve: `nominal`,
    /// `singularity_damped` (with the manipulability and the effective
    /// damping), or `velocity_scaled` (with the scale applied to respect
    /// joint velocity limits). `None` when no solve ran: a hold, or a held
    /// delta keeping its target.
    pub ik_status: Option<CuDiffIkStatus>,
    /// The translation was shortened to `max_translation`.
    pub translation_limited: bool,
    /// The rotation was reduced to `max_rotation`.
    pub rotation_limited: bool,
}

/// Turns an end-effector pose delta (the action of most vision-language-action
/// models) into a limited joint setpoint.
///
/// Inputs are `(action, state)`: a [`CuPolicyAction<ACT>`] and a
/// [`CuJointStatePayload<N>`]. Outputs are the [`CuTrajectoryFollowOutput<N>`]
/// that `repose_controller::CuControllerTask` consumes and a
/// [`CuCartesianActionReport`]; both carry the joint state's `Tov`.
///
/// Per cycle, for a usable (`Fresh` or `Held`) action and a `Ready` robot:
///
/// 1. Action elements `[offset, offset + 3)` times `translation_scale` are
///    the translation, `[offset + 3, offset + 6)` times `rotation_scale` the
///    rotation in `rotation` encoding, both in `frame`.
/// 2. The translation is shortened to `max_translation` and the rotation
///    reduced to `max_rotation`, each keeping its direction.
/// 3. The delta becomes the twist `delta / period`, and
///    [`CuKinematicChain::differential_ik`] solves it at the **measured**
///    joint positions with damped least squares: adaptive damping near
///    singularities, damping of motion toward a joint limit inside the limit
///    margin, and uniform scaling to the chain's joint velocity limits.
/// 4. `target = measured + joint_velocity * period`, clamped to the joint
///    limits, is emitted with [`CuFollowStatus::Running`] and a setpoint
///    velocity of `(target - measured) / period`.
///
/// A measured position beyond a joint limit is clamped to the limit before
/// the solve, as in [`crate::CuJointActionTask`]: the target then moves to
/// the limit in one cycle, and the setpoint velocity, taken from the actual
/// measurement, shows that jump.
///
/// The delta is applied to the measured pose, as VLA datasets record it, so
/// a target cannot run ahead of an arm that lags behind it, and the
/// linearization error of one small step does not accumulate. Near a
/// singularity or a joint limit the arm executes less than the model asked
/// for instead of producing large joint motion; the report says when.
///
/// A `Held` action (policy decimation) keeps the target its delta produced
/// with [`CuFollowStatus::Running`] and zero velocity; with no target yet it
/// is applied once.
///
/// Hold cases drop the target and emit the measured position with zero
/// velocity, as in [`crate::CuJointActionTask`]:
///
/// | Situation | Status emitted |
/// |---|---|
/// | No action yet, action status `Idle`, or robot not `Ready` | `Idle` |
/// | Action status `Fault`, a non-finite value in this task's action slice, a joint state that is not finite or whose units do not match the chain, or a failed IK solve | `ErrorEmptyTrajectory` |
///
/// With no joint state at all the previous target is kept and emitted (zeros
/// before the first state) with `Idle`. The previous target and whether one
/// exists round-trip through `Freezable`; nothing on the hot path allocates.
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuCartesianActionTask<const N: usize, const ACT: usize> {
    #[reflect(ignore)]
    params: CuCartesianActionParams<N>,
    #[reflect(ignore)]
    chain: CuKinematicChain<N>,
    period_s: f64,
    #[reflect(ignore)]
    previous_target: [CuJointPosition; N],
    has_target: bool,
    /// The current action's delta produced `previous_target`, so a `Held`
    /// repeat of it must not be applied again.
    applied: bool,
}

impl<const N: usize, const ACT: usize> CuCartesianActionTask<N, ACT> {
    /// Creates the task from validated params. Also rejects an `offset`
    /// whose slice `[offset, offset + 6)` does not fit in the `ACT`-wide
    /// action.
    pub fn from_params(params: CuCartesianActionParams<N>) -> CuResult<Self> {
        params.validate()?;
        match params.offset.checked_add(CARTESIAN_ACTION_WIDTH) {
            Some(end) if end <= ACT => {}
            _ => {
                return Err(CuError::from(
                    "repose-policy-rl: 'offset' + 6 exceeds the policy action width ACT",
                ));
            }
        }
        let chain = params.resolve_chain()?;
        let period_s = params.period.map_or(0.0, |p| p.get::<second>());
        Ok(Self {
            params,
            chain,
            period_s,
            previous_target: [CuJointPosition::default(); N],
            has_target: false,
            applied: false,
        })
    }

    /// Params this task runs with.
    pub fn params(&self) -> &CuCartesianActionParams<N> {
        &self.params
    }

    fn setpoint(
        positions: [CuJointPosition; N],
        status: CuFollowStatus,
    ) -> CuTrajectoryFollowOutput<N> {
        CuTrajectoryFollowOutput {
            positions,
            velocities: positions.map(|q| CuJointVelocity::from_coordinate(q, 0.0)),
            accelerations: positions.map(|q| CuJointAcceleration::from_coordinate(q, 0.0)),
            status,
        }
    }

    /// Positions emitted when there is no joint state at all.
    fn held_positions(&self) -> [CuJointPosition; N] {
        if self.has_target {
            self.previous_target
        } else {
            [CuJointPosition::default(); N]
        }
    }

    /// The scaled and limited delta of one action slice, as a twist over
    /// one period. Returns `None` for a non-finite result.
    pub(super) fn twist(&self, values: &[f32]) -> Option<(CuTwist6D, bool, bool)> {
        let t_scale = self.params.translation_scale.get::<meter>();
        let r_scale = self.params.rotation_scale.get::<radian>();
        let mut translation = [0.0; 3];
        let mut rotation = [0.0; 3];
        for i in 0..3 {
            translation[i] = t_scale * f64::from(*values.get(i)?);
            rotation[i] = r_scale * f64::from(*values.get(i + 3)?);
        }
        let mut rotation_vector = match self.params.rotation {
            CuRotationEncoding::RotationVector => rotation,
            CuRotationEncoding::Rpy => {
                rotation_vector_of(&rpy_matrix(rotation[0], rotation[1], rotation[2]))
            }
        };
        let translation_limited = self
            .params
            .max_translation
            .is_some_and(|max| limit_norm(&mut translation, max.get::<meter>()));
        let rotation_limited = self
            .params
            .max_rotation
            .is_some_and(|max| limit_norm(&mut rotation_vector, max.get::<radian>()));
        let p = self.period_s;
        let linear = translation.map(|v| v / p);
        let angular = rotation_vector.map(|v| v / p);
        if !linear.iter().chain(angular.iter()).all(|v| v.is_finite()) {
            return None;
        }
        let twist = CuTwist6D::new(
            linear.map(Velocity::new::<meter_per_second>),
            angular.map(AngularVelocity::new::<radian_per_second>),
            self.params.frame,
        );
        Some((twist, translation_limited, rotation_limited))
    }
}

impl<const N: usize, const ACT: usize> Freezable for CuCartesianActionTask<N, ACT> {
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.previous_target, encoder)?;
        Encode::encode(&self.has_target, encoder)?;
        Encode::encode(&self.applied, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        self.previous_target = Decode::decode(decoder)?;
        self.has_target = Decode::decode(decoder)?;
        self.applied = Decode::decode(decoder)?;
        Ok(())
    }
}

impl<const N: usize, const ACT: usize> CuTask for CuCartesianActionTask<N, ACT> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, CuPolicyAction<ACT>, CuJointStatePayload<N>);
    type Output<'m> = output_msg!(CuTrajectoryFollowOutput<N>, CuCartesianActionReport);

    fn new(cfg: Option<&ComponentConfig>, _res: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let params = cfg
            .map(ComponentConfig::deserialize_into::<CuCartesianActionParams<N>>)
            .transpose()?
            .unwrap_or_default();
        Self::from_params(params)
    }

    fn process<'i, 'o>(
        &mut self,
        _ctx: &CuContext,
        input: &Self::Input<'i>,
        output: &mut Self::Output<'o>,
    ) -> CuResult<()> {
        let (setpoint_out, report_out) = output;
        setpoint_out.tov = input.1.tov;
        report_out.tov = input.1.tov;
        let action = input.0.payload();

        // No state at all: keep the previous target, whatever the action.
        let Some(state) = input.1.payload() else {
            let held = self.held_positions();
            // Any action other than a `Held` repeat is a new request: when the
            // state returns, its `Held` repeat must still be applied once.
            if !action.is_some_and(|a| a.status == CuPolicyStatus::Held) {
                self.applied = false;
            }
            setpoint_out.set_payload(Self::setpoint(held, CuFollowStatus::Idle));
            report_out.set_payload(CuCartesianActionReport::default());
            return Ok(());
        };

        // Every hold drops the target, so the next active cycle starts from
        // where the arm is (see `CuJointActionTask`).
        let mut emit = |task: &mut Self,
                        positions: [CuJointPosition; N],
                        status: CuFollowStatus,
                        report: CuCartesianActionReport| {
            if status != CuFollowStatus::Running {
                task.has_target = false;
                task.applied = false;
            }
            setpoint_out.set_payload(Self::setpoint(positions, status));
            report_out.set_payload(report);
        };
        let measured_hold = state.positions;
        if state.status != CuRobotStatus::Ready {
            emit(
                self,
                measured_hold,
                CuFollowStatus::Idle,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        }
        let mut measured = state.positions;
        if self.chain.clamp_to_limits(&mut measured).is_err()
            || !measured.iter().all(|q| q.si_value().is_finite())
        {
            emit(
                self,
                measured_hold,
                CuFollowStatus::ErrorEmptyTrajectory,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        }
        let Some(action) = action.filter(|a| a.status != CuPolicyStatus::Idle) else {
            emit(
                self,
                measured_hold,
                CuFollowStatus::Idle,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        };
        let offset = self.params.offset;
        let Some(values) = action
            .values
            .get(offset..offset.saturating_add(CARTESIAN_ACTION_WIDTH))
        else {
            emit(
                self,
                measured_hold,
                CuFollowStatus::ErrorEmptyTrajectory,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        };
        if action.status == CuPolicyStatus::Fault || !values.iter().all(|v| v.is_finite()) {
            emit(
                self,
                measured_hold,
                CuFollowStatus::ErrorEmptyTrajectory,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        }

        // A held delta was already applied on the cycle it was inferred.
        if action.status == CuPolicyStatus::Held && self.has_target && self.applied {
            emit(
                self,
                self.previous_target,
                CuFollowStatus::Running,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        }

        let Some((twist, translation_limited, rotation_limited)) = self.twist(values) else {
            emit(
                self,
                measured_hold,
                CuFollowStatus::ErrorEmptyTrajectory,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        };
        let mut joint_velocities = [CuJointVelocity::default(); N];
        let Ok(ik_status) = self.chain.differential_ik(
            &measured,
            &twist,
            &self.params.diff_ik,
            &mut joint_velocities,
        ) else {
            emit(
                self,
                measured_hold,
                CuFollowStatus::ErrorEmptyTrajectory,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        };

        let period = self.period_s;
        let mut target = measured;
        for j in 0..N {
            let q = measured[j].si_value() + joint_velocities[j].si_value() * period;
            target[j] = measured[j].with_si_value(q);
        }
        let mut setpoint = Self::setpoint(target, CuFollowStatus::Running);
        let clamped = self.chain.clamp_to_limits(&mut target);
        let mut finite = clamped.is_ok();
        for j in 0..N {
            // From the actual measurement, not the clamped one, so a target
            // pulled back inside the limits shows the jump it commands.
            let velocity = (target[j].si_value() - measured_hold[j].si_value()) / period;
            finite &= velocity.is_finite() && target[j].si_value().is_finite();
            setpoint.velocities[j] = CuJointVelocity::from_coordinate(target[j], velocity);
        }
        if !finite {
            emit(
                self,
                measured_hold,
                CuFollowStatus::ErrorEmptyTrajectory,
                CuCartesianActionReport::default(),
            );
            return Ok(());
        }
        setpoint.positions = target;
        self.previous_target = target;
        self.has_target = true;
        self.applied = true;
        setpoint_out.set_payload(setpoint);
        report_out.set_payload(CuCartesianActionReport {
            ik_status: Some(ik_status),
            translation_limited,
            rotation_limited,
        });
        Ok(())
    }
}
