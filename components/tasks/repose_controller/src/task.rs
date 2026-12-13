//! Unified joint controller [`CuTask`] implementation, effort computation, and state freezing.

use crate::params::CuControllerMode;
use crate::params::CuControllerParams;
use crate::params::CuControllerStatus;
use crate::params::CuEffortGains;
use crate::params::CuJointCommandPayload;
use crate::rate_limit::CuRateLimit;
use crate::rate_limit::RateLimitHistory;
use bincode::Decode;
use bincode::Encode;
use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::DecodeError;
use bincode::error::EncodeError;
use cu29::prelude::*;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use repose_kinematics::CuInverseDynamicsInput;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointEffort;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuKinematicChain;
use repose_kinematics::CuRobotStatus;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;

/// Converts a positive time to nanoseconds, rounded to nearest and at least
/// 1 ns (`as` saturates beyond `u64::MAX`).
fn to_nanos(t: Time) -> u64 {
    ((t.get::<second>() * 1e9 + 0.5) as u64).max(1)
}

/// Unified robot-agnostic joint controller task.
///
/// Inputs are `(setpoint, state)`: a `CuTrajectoryFollowOutput<N>` and a
/// `repose_kinematics::CuJointStatePayload<N>`. Output is a
/// [`CuJointCommandPayload<N>`] addressed to any bridge exposing a
/// `joint_command` channel. The node `config:` block is a
/// [`CuControllerParams`].
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuControllerTask<const N: usize> {
    #[reflect(ignore)]
    params: CuControllerParams<N>,
    /// Resolved chain of `params.effort_model`.
    #[reflect(ignore)]
    pub(crate) model_chain: Option<CuKinematicChain<N>>,
    #[reflect(ignore)]
    pub(crate) state_timeout_ns: Option<u64>,
    #[reflect(ignore)]
    pub(crate) last_command: [CuJointPosition; N],
    #[reflect(ignore)]
    pub(crate) last_status: CuControllerStatus,
    has_command: bool,
    last_time: Option<CuTime>,
    #[reflect(ignore)]
    last_velocity: [CuJointVelocity; N],
}

impl<const N: usize> CuControllerTask<N> {
    /// Creates a controller from validated params.
    pub fn from_params(params: CuControllerParams<N>) -> CuResult<Self> {
        params.validate()?;
        let model_chain = match &params.effort_model {
            Some(model) => Some(model.chain.resolve()?),
            None => None,
        };
        Ok(Self::with_valid_params(params, model_chain))
    }

    fn with_valid_params(
        params: CuControllerParams<N>,
        model_chain: Option<CuKinematicChain<N>>,
    ) -> Self {
        Self {
            state_timeout_ns: params.state_timeout.map(to_nanos),
            params,
            model_chain,
            last_command: [CuJointPosition::default(); N],
            last_status: CuControllerStatus::Idle,
            has_command: false,
            last_time: None,
            last_velocity: [CuJointVelocity::default(); N],
        }
    }

    /// Clear a latched fault. The next cycle checks all inputs again.
    pub fn reset_fault(&mut self) {
        if self.last_status == CuControllerStatus::Fault {
            self.last_status = CuControllerStatus::Idle;
        }
    }

    fn bounded_effort(&self, value: f64) -> f64 {
        self.params
            .max_effort
            .map_or(value, |limit| value.clamp(-limit, limit))
    }

    /// Params this task runs with (including `set_mode`/`set_effort_gains`
    /// changes).
    pub fn params(&self) -> &CuControllerParams<N> {
        &self.params
    }

    /// Sets the command level (takes effect on the next cycle).
    pub fn set_mode(&mut self, mode: CuControllerMode) {
        self.params.mode = mode;
    }

    /// Returns the active command level.
    pub fn mode(&self) -> CuControllerMode {
        self.params.mode
    }

    /// Sets the per-joint effort-mode PD gains. Invalid gains (any entry
    /// non-finite or negative) are rejected and leave the current gains
    /// unchanged.
    pub fn set_effort_gains(&mut self, gains: CuEffortGains<N>) -> CuResult<()> {
        gains.validate()?;
        self.params.effort_gains = gains;
        Ok(())
    }

    /// Writes the model efforts (SI per joint kind) at `positions` into
    /// `out`: the gravity load, plus, when `motion` (desired velocities and
    /// accelerations) is given, the full inverse dynamics of that motion.
    /// Without a model `out` is all zero. On error `out` is left untouched.
    fn model_efforts(
        &self,
        positions: &[CuJointPosition; N],
        motion: Option<(&[CuJointVelocity; N], &[CuJointAcceleration; N])>,
        out: &mut [f64; N],
    ) -> CuResult<()> {
        let (Some(chain), Some(model)) = (&self.model_chain, &self.params.effort_model) else {
            *out = [0.0; N];
            return Ok(());
        };
        let mut efforts = [CuJointEffort::default(); N];
        match motion {
            Some((velocities, accelerations)) => {
                let input = CuInverseDynamicsInput::new(
                    positions,
                    velocities,
                    accelerations,
                    model.gravity,
                );
                chain.inverse_dynamics(&model.inertia, &input, &mut efforts)?;
            }
            None => {
                chain.gravity_compensation(
                    &model.inertia,
                    positions,
                    model.gravity,
                    &mut efforts,
                )?;
            }
        }
        for j in 0..N {
            out[j] = efforts[j].si_value();
        }
        Ok(())
    }

    /// Effort-mode hold: a damping brake on the measured velocity plus, with
    /// a model, the gravity load at the measured positions. No stiffness
    /// towards any setpoint. If the model cannot be evaluated (or any resulting
    /// effort overflows to non-finite), the command faults and keeps every
    /// emitted effort finite.
    fn brake(&self, state: &CuJointStatePayload<N>, command: &mut CuJointCommandPayload<N>) {
        let mut gravity = [0.0; N];
        if self
            .model_efforts(&state.positions, None, &mut gravity)
            .is_err()
            || gravity.iter().any(|g| !g.is_finite())
        {
            gravity = [0.0; N];
            command.status = CuControllerStatus::Fault;
        }
        let kv = &self.params.effort_gains.kv;
        for j in 0..N {
            let raw = gravity[j] - kv[j] * state.velocities[j].si_value();
            // An overflowed brake is not a brake: command no effort at all
            // instead of the largest representable one.
            let effort = if raw.is_finite() {
                raw
            } else {
                command.status = CuControllerStatus::Fault;
                0.0
            };
            command.efforts[j] =
                CuJointEffort::from_position(state.positions[j], self.bounded_effort(effort));
        }
    }
}

fn is_finite_position<const N: usize>(positions: &[CuJointPosition; N]) -> bool {
    positions.iter().all(|p| p.si_value().is_finite())
}

fn is_finite_velocity<const N: usize>(velocities: &[CuJointVelocity; N]) -> bool {
    velocities.iter().all(|v| v.si_value().is_finite())
}

fn is_finite_acceleration<const N: usize>(accelerations: &[CuJointAcceleration; N]) -> bool {
    accelerations.iter().all(|a| a.si_value().is_finite())
}

fn is_finite_state<const N: usize>(state: &CuJointStatePayload<N>) -> bool {
    is_finite_position(&state.positions) && is_finite_velocity(&state.velocities)
}

fn is_finite_setpoint<const N: usize>(setpoint: &CuTrajectoryFollowOutput<N>) -> bool {
    is_finite_position(&setpoint.positions)
        && is_finite_velocity(&setpoint.velocities)
        && is_finite_acceleration(&setpoint.accelerations)
}

impl<const N: usize> Default for CuControllerTask<N> {
    fn default() -> Self {
        Self::with_valid_params(CuControllerParams::default(), None)
    }
}

impl<const N: usize> Freezable for CuControllerTask<N> {
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        let p = &self.params;
        Encode::encode(&p.tracking_error_limit, encoder)?;
        Encode::encode(&p.mode, encoder)?;
        Encode::encode(&p.effort_gains.kp, encoder)?;
        Encode::encode(&p.effort_gains.kv, encoder)?;
        Encode::encode(&self.last_command, encoder)?;
        Encode::encode(&self.last_status, encoder)?;
        Encode::encode(&self.has_command, encoder)?;
        Encode::encode(&self.state_timeout_ns, encoder)?;
        Encode::encode(&p.state_timeout.map(|t| t.get::<second>()), encoder)?;
        Encode::encode(&p.rate_limit.map(|r| r.max_speed), encoder)?;
        Encode::encode(&p.rate_limit.map(|r| r.max_acceleration), encoder)?;
        Encode::encode(&self.last_time, encoder)?;
        Encode::encode(&self.last_velocity, encoder)?;
        Encode::encode(&p.max_effort, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        self.params.tracking_error_limit = Decode::decode(decoder)?;
        self.params.mode = Decode::decode(decoder)?;
        self.params.effort_gains.kp = Decode::decode(decoder)?;
        self.params.effort_gains.kv = Decode::decode(decoder)?;
        self.last_command = Decode::decode(decoder)?;
        self.last_status = Decode::decode(decoder)?;
        self.has_command = Decode::decode(decoder)?;
        self.state_timeout_ns = Decode::decode(decoder)?;
        let timeout: Option<f64> = Decode::decode(decoder)?;
        self.params.state_timeout = timeout.map(Time::new::<second>);
        let speed: Option<f64> = Decode::decode(decoder)?;
        let acceleration: Option<f64> = Decode::decode(decoder)?;
        self.params.rate_limit = speed
            .zip(acceleration)
            .map(|(max_speed, max_acceleration)| CuRateLimit {
                max_speed,
                max_acceleration,
            });
        self.last_time = Decode::decode(decoder)?;
        self.last_velocity = Decode::decode(decoder)?;
        let limit: Option<f64> = Decode::decode(decoder)?;
        if limit.is_some_and(|v| !v.is_finite() || v <= 0.0) {
            return Err(DecodeError::Other("invalid max_effort"));
        }
        self.params.max_effort = limit;
        Ok(())
    }
}

impl<const N: usize> CuTask for CuControllerTask<N> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, CuTrajectoryFollowOutput<N>, CuJointStatePayload<N>);
    type Output<'m> = output_msg!(CuJointCommandPayload<N>);

    fn new(cfg: Option<&ComponentConfig>, _res: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let params = cfg
            .map(ComponentConfig::deserialize_into::<CuControllerParams<N>>)
            .transpose()?
            .unwrap_or_default();
        Self::from_params(params)
    }

    fn process<'i, 'o>(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'i>,
        output: &mut Self::Output<'o>,
    ) -> CuResult<()> {
        output.tov = input.1.tov;
        let state = input.1.payload();
        // An `Idle` follower (no trajectory yet, or cancelled) carries no
        // motion request: treat it as no setpoint, so the controller holds the
        // measured state instead of driving to the placeholder positions.
        let setpoint = input
            .0
            .payload()
            .filter(|setpoint| setpoint.status != CuFollowStatus::Idle);

        let mode = self.params.mode;
        let effort = mode == CuControllerMode::Effort;
        let mut command = CuJointCommandPayload::<N> {
            mode,
            ..Default::default()
        };
        let now = ctx.now();
        let stale = self
            .state_timeout_ns
            .is_some_and(|timeout| match input.1.tov {
                Tov::Time(t) => {
                    t.as_nanos() > now.as_nanos() || now.as_nanos() - t.as_nanos() > timeout
                }
                _ => true,
            });
        match (setpoint, state) {
            (_, _) if stale => {
                command.positions = self.last_command;
                command.status = CuControllerStatus::Fault;
            }
            (_, Some(state)) if !is_finite_state(state) => {
                command.positions = self.last_command;
                command.status = CuControllerStatus::Fault;
            }
            (_, Some(state)) if state.status != CuRobotStatus::Ready => {
                command.positions = state.positions;
                command.status = CuControllerStatus::Fault;
            }
            (_, None) if self.last_status == CuControllerStatus::Fault => {
                command.positions = self.last_command;
                command.status = CuControllerStatus::Fault;
            }
            (_, Some(state)) if self.last_status == CuControllerStatus::Fault => {
                command.positions = state.positions;
                command.status = CuControllerStatus::Fault;
                if effort {
                    self.brake(state, &mut command);
                }
            }
            (None, None) => {
                command.positions = self.last_command;
                command.status = if self.has_command {
                    CuControllerStatus::Holding
                } else {
                    CuControllerStatus::Idle
                };
            }
            (None, Some(state)) => {
                command.positions = state.positions;
                command.status = CuControllerStatus::Idle;
                if effort {
                    self.brake(state, &mut command);
                }
            }
            (Some(_), None) => {
                command.positions = self.last_command;
                command.status = CuControllerStatus::Fault;
            }
            (Some(setpoint), Some(state)) if !is_finite_setpoint(setpoint) => {
                command.positions = state.positions;
                command.status = CuControllerStatus::Fault;
                if effort {
                    self.brake(state, &mut command);
                }
            }
            (Some(setpoint), Some(state)) => {
                let mut max_err = 0.0f64;
                let mut max_kind = CuJointPosition::default();
                let mut err_overflow = false;
                for j in 0..N {
                    let err =
                        (setpoint.positions[j].si_value() - state.positions[j].si_value()).abs();
                    if !err.is_finite() {
                        err_overflow = true;
                        max_err = f64::MAX;
                        max_kind = setpoint.positions[j];
                    } else if !err_overflow && err > max_err {
                        max_err = err;
                        max_kind = setpoint.positions[j];
                    }
                }
                command.max_tracking_error = max_kind.with_si_value(max_err);
                // Feedforward: model efforts at the measured positions and the
                // desired velocities and accelerations (zero without a model). A model that
                // cannot be evaluated is a fault, not a silent pure-PD cycle.
                let mut feedforward = [0.0; N];
                let model_failed = effort
                    && (self
                        .model_efforts(
                            &state.positions,
                            Some((&setpoint.velocities, &setpoint.accelerations)),
                            &mut feedforward,
                        )
                        .is_err()
                        || feedforward.iter().any(|f| !f.is_finite()));
                if setpoint.status == CuFollowStatus::ErrorEmptyTrajectory
                    || err_overflow
                    || max_err > self.params.tracking_error_limit
                    || model_failed
                {
                    command.positions = state.positions;
                    command.status = CuControllerStatus::Fault;
                    if effort {
                        // No stiffness towards the setpoint, but resist
                        // motion (and gravity, with a model) instead of
                        // going limp.
                        self.brake(state, &mut command);
                    }
                } else {
                    command.positions = setpoint.positions;
                    command.velocities = setpoint.velocities;
                    let mut effort_non_finite = false;
                    if effort {
                        let CuEffortGains { kp, kv } = &self.params.effort_gains;
                        for j in 0..N {
                            let pos_err =
                                setpoint.positions[j].si_value() - state.positions[j].si_value();
                            let vel_err =
                                setpoint.velocities[j].si_value() - state.velocities[j].si_value();
                            let tau = kp[j] * pos_err + kv[j] * vel_err + feedforward[j];
                            if !tau.is_finite() {
                                effort_non_finite = true;
                                break;
                            }
                            command.efforts[j] = CuJointEffort::from_position(
                                setpoint.positions[j],
                                self.bounded_effort(tau),
                            );
                        }
                    }
                    if effort_non_finite {
                        command.positions = state.positions;
                        command.velocities = [CuJointVelocity::default(); N];
                        command.efforts = [CuJointEffort::default(); N];
                        command.status = CuControllerStatus::Fault;
                        self.brake(state, &mut command);
                    } else {
                        command.status = match setpoint.status {
                            CuFollowStatus::Running => CuControllerStatus::Running,
                            CuFollowStatus::Finished => CuControllerStatus::Holding,
                            // Filtered out above; kept for exhaustiveness.
                            CuFollowStatus::Idle => CuControllerStatus::Idle,
                            CuFollowStatus::ErrorEmptyTrajectory => CuControllerStatus::Fault,
                        };
                    }
                }
            }
        }

        // Rate limiting applies while a setpoint is followed (running or
        // holding its end). It starts from the measured state after idle or
        // fault, so no stale command or velocity carries over.
        if let Some(rate_limit) = self.params.rate_limit
            && let Some(measured) = state
        {
            rate_limit.apply(
                now,
                RateLimitHistory {
                    time: self.last_time,
                    status: self.last_status,
                    positions: &self.last_command,
                    velocities: &self.last_velocity,
                },
                measured,
                &mut command,
            );
        }
        self.last_time = Some(now);
        self.last_velocity = command.velocities;
        self.last_command = command.positions;
        self.last_status = command.status;
        self.has_command = true;
        output.set_payload(command);
        Ok(())
    }
}
