//! [`CuJointActionTask`] execution and per-cycle clamping report.

use super::params::CuJointActionKind;
use super::params::CuJointActionParams;
use crate::payload::CuPolicyAction;
use crate::payload::CuPolicyStatus;
use bincode::Decode;
use bincode::Encode;
use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::DecodeError;
use bincode::error::EncodeError;
use cu29::prelude::*;
use cu29::units::si::time::second;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuKinematicChain;
use repose_kinematics::CuRobotStatus;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;
use serde::Deserialize;
use serde::Serialize;

/// What [`CuJointActionTask`] did with the action on its most recent cycle.
///
/// Logged alongside the setpoint as the second Copper output. Also available
/// through [`CuJointActionTask::last_report`].
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
pub struct CuJointActionReport {
    /// Bitmask of joints (`1u64 << j`, for `j < 64`) whose target change from
    /// the reference position was clamped by `max_step`.
    pub step_limited_mask: u64,
    /// Bitmask of joints (`1u64 << j`, for `j < 64`) whose target was clamped
    /// by the chain's joint limits.
    pub joint_limited_mask: u64,
    /// Number of joints clamped by `max_step` on the cycle.
    pub step_limited_count: u16,
    /// Number of joints clamped by the chain's joint limits on the cycle.
    pub joint_limited_count: u16,
    /// Maximum `|raw_target[j] - reference[j]|` across all joints on the
    /// cycle, in each joint's SI unit (radians or meters), before `max_step`
    /// and joint-limit clamping. Zero on hold or held-delta cycles.
    pub max_requested_delta_si: f64,
}

impl CuJointActionReport {
    /// Returns `true` if joint `j` was clamped by `max_step` (`false` when
    /// `j >= 64`).
    pub const fn is_step_limited(&self, j: usize) -> bool {
        j < 64 && (self.step_limited_mask & (1u64 << j)) != 0
    }

    /// Returns `true` if joint `j` was clamped by the chain's joint limits
    /// (`false` when `j >= 64`).
    pub const fn is_joint_limited(&self, j: usize) -> bool {
        j < 64 && (self.joint_limited_mask & (1u64 << j)) != 0
    }

    /// Returns `true` if any joint was clamped by `max_step` or joint limits.
    pub const fn any_limited(&self) -> bool {
        self.step_limited_count > 0 || self.joint_limited_count > 0
    }
}

/// Turns a raw policy action into a limited joint setpoint.
///
/// Inputs are `(action, state)`: a [`CuPolicyAction<ACT>`] and a
/// [`CuJointStatePayload<N>`]. The task reads action elements
/// `[offset, offset + N)` (see [`CuJointActionParams::offset`]), so one flat
/// policy action can feed several action tasks, each owning its own slice;
/// `offset + N <= ACT` is checked at construction. Output is a
/// [`CuTrajectoryFollowOutput<N>`] for `repose_controller::CuControllerTask`,
/// with zero velocity and acceleration; its `Tov` is propagated from the
/// joint-state input.
///
/// Without `period` the setpoint carries a position target only, so the
/// controller must run in `position` or `effort` mode: in `velocity` mode
/// the zero setpoint velocity is what the bridge would execute, and the arm
/// would not move. With `period` set to the control cycle period, the
/// setpoint velocity is the target change of the cycle divided by the
/// period, so a controller in `velocity` mode moves the arm by exactly that
/// change. Every hold case, and a held delta, has zero velocity. With a
/// policy `decimation` above 1 a delta is therefore executed in the one
/// cycle it is inferred in, as in `position` mode; bound its speed with
/// `max_step` (`max_step / period`).
///
/// Per cycle, for a usable (`Fresh` or `Held`) action and a `Ready` robot:
///
/// 1. `position_delta`: `target = measured_position + scale * action`. The
///    offset is taken from the measured position, not from the previous
///    target, so a target cannot run ahead of an arm that lags behind it.
///    A zero action therefore commands the measured position.
///    `position_absolute`: `target = default_positions + scale * action`.
/// 2. The change from the previous target (from the measured position when
///    there is no previous target yet) is limited to `max_step`.
/// 3. The target is clamped to the chain's joint limits. The clamp wins
///    over `max_step`: a target that starts outside the limits (a measured
///    position beyond them) moves to the limit in one cycle.
/// 4. The target is emitted with [`CuFollowStatus::Running`].
///
/// A `Held` action repeats the last inferred action (policy decimation). A
/// delta is applied once, on the cycle it was inferred: while it is `Held`
/// the existing target is kept with [`CuFollowStatus::Running`], which is
/// how trainers hold a target across control substeps. With no target yet
/// (the first action seen is already `Held`) the delta is applied once. A
/// `Held` absolute action is re-applied, so a `max_step`-limited target
/// keeps approaching it.
///
/// Hold cases drop the target and emit the measured position with zero
/// velocity:
///
/// | Situation | Status emitted |
/// |---|---|
/// | No action yet, action status `Idle`, or robot not `Ready` | `Idle` |
/// | Action status `Fault`, a non-finite value in this task's action slice or a non-finite setpoint velocity, or a joint state that is not finite or whose units do not match the chain | `ErrorEmptyTrajectory` |
///
/// The controller holds the measured position during a hold, and a robot
/// that is not `Ready` (fault, emergency stop) may be moved while it is
/// down. Dropping the target makes the first active cycle afterwards start
/// from where the arm is: `max_step` and the setpoint velocity are then
/// measured from the measured position, not from a target the arm never
/// reached. With no joint state at all the previous target is kept and
/// emitted (zeros before the first state) with `Idle`.
///
/// Only the slice this task reads is checked for finiteness: a non-finite
/// value outside it belongs to another consumer and does not fault this
/// task (the policy task already faults the whole action on any non-finite
/// output). The action status is shared, so a `Fault` or `Idle` action
/// holds every task reading it.
///
/// `ErrorEmptyTrajectory` is the plan's naming compromise so the unchanged
/// controller maps it to its `Fault` status.
///
/// Previous target and whether a target exists round-trip through
/// `Freezable`, so deterministic replay resumes identically. Parameters are
/// not frozen: they come from the configuration and cannot change at run
/// time.
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuJointActionTask<const N: usize, const ACT: usize> {
    #[reflect(ignore)]
    params: CuJointActionParams<N>,
    #[reflect(ignore)]
    chain: CuKinematicChain<N>,
    #[reflect(ignore)]
    previous_target: [CuJointPosition; N],
    has_target: bool,
    #[reflect(ignore)]
    last_report: CuJointActionReport,
}

impl<const N: usize, const ACT: usize> CuJointActionTask<N, ACT> {
    /// Creates an action task from validated params. Also rejects an
    /// `offset` whose slice `[offset, offset + N)` does not fit in the
    /// `ACT`-wide action.
    pub fn from_params(params: CuJointActionParams<N>) -> CuResult<Self> {
        params.validate()?;
        match params.offset.checked_add(N) {
            Some(end) if end <= ACT => {}
            _ => {
                return Err(CuError::from(
                    "repose-policy-rl: 'offset' + joint count N exceeds the policy action width ACT",
                ));
            }
        }
        let chain = params.resolve_chain()?;
        Ok(Self {
            params,
            chain,
            previous_target: [CuJointPosition::default(); N],
            has_target: false,
            last_report: CuJointActionReport::default(),
        })
    }

    /// Params this task runs with.
    pub fn params(&self) -> &CuJointActionParams<N> {
        &self.params
    }

    /// Diagnostic report of clamping and requested delta magnitude from the
    /// most recent `process` call.
    pub fn last_report(&self) -> &CuJointActionReport {
        &self.last_report
    }

    /// Setpoint at rest: zero velocity and acceleration carrying each
    /// joint's unit kind.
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

    fn held_positions(&self, state: Option<&CuJointStatePayload<N>>) -> [CuJointPosition; N] {
        if self.has_target {
            self.previous_target
        } else if let Some(state) = state {
            state.positions
        } else {
            [CuJointPosition::default(); N]
        }
    }
}

impl<const N: usize, const ACT: usize> Freezable for CuJointActionTask<N, ACT> {
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.previous_target, encoder)?;
        Encode::encode(&self.has_target, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        self.previous_target = Decode::decode(decoder)?;
        self.has_target = Decode::decode(decoder)?;
        Ok(())
    }
}

impl<const N: usize, const ACT: usize> CuTask for CuJointActionTask<N, ACT> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, CuPolicyAction<ACT>, CuJointStatePayload<N>);
    type Output<'m> = output_msg!(CuTrajectoryFollowOutput<N>, CuJointActionReport);

    fn new(cfg: Option<&ComponentConfig>, _res: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let params = cfg
            .map(ComponentConfig::deserialize_into::<CuJointActionParams<N>>)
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
        let (output, report_out) = output;
        output.tov = input.1.tov;
        report_out.tov = input.1.tov;
        report_out.set_payload(CuJointActionReport::default());
        self.last_report = CuJointActionReport::default();
        let action = input.0.payload();
        let state = input.1.payload();

        let hold = |task: &Self, status: CuFollowStatus| {
            Self::setpoint(task.held_positions(state), status)
        };

        // No state at all: hold, whatever the action.
        let Some(state) = state else {
            output.set_payload(hold(self, CuFollowStatus::Idle));
            return Ok(());
        };
        // Every hold below drops the target: the controller holds the
        // measured position during a hold, so the next active cycle has to
        // start from where the arm is, not from a target it never reached.
        //
        // Robot not ready (the arm may be moved while it is down).
        if state.status != CuRobotStatus::Ready {
            self.has_target = false;
            output.set_payload(hold(self, CuFollowStatus::Idle));
            return Ok(());
        }
        // A joint state whose units do not match the chain, or that is not
        // finite, is a fault of the cycle, not of the task.
        let mut measured = state.positions;
        if self.chain.clamp_to_limits(&mut measured).is_err() {
            self.has_target = false;
            output.set_payload(hold(self, CuFollowStatus::ErrorEmptyTrajectory));
            return Ok(());
        }
        // No action yet, or an idle action.
        let Some(action) = action.filter(|a| a.status != CuPolicyStatus::Idle) else {
            self.has_target = false;
            output.set_payload(hold(self, CuFollowStatus::Idle));
            return Ok(());
        };
        // This task's slice; the bound was checked at construction, so
        // `None` is unreachable but still holds rather than panicking.
        let offset = self.params.offset;
        let Some(values) = action.values.get(offset..offset.saturating_add(N)) else {
            self.has_target = false;
            output.set_payload(hold(self, CuFollowStatus::ErrorEmptyTrajectory));
            return Ok(());
        };
        // A faulted action, or a non-finite value in this task's slice.
        if action.status == CuPolicyStatus::Fault || !values.iter().all(|v| v.is_finite()) {
            self.has_target = false;
            output.set_payload(hold(self, CuFollowStatus::ErrorEmptyTrajectory));
            return Ok(());
        }

        // A held delta was already applied on the cycle it was inferred:
        // keep that target instead of stepping again.
        if self.params.kind == CuJointActionKind::PositionDelta
            && action.status == CuPolicyStatus::Held
            && self.has_target
        {
            output.set_payload(Self::setpoint(
                self.previous_target,
                CuFollowStatus::Running,
            ));
            return Ok(());
        }

        // Usable action (`Fresh` or `Held`): build the raw target in each
        // joint's SI unit, keeping the joint kind of the base coordinate.
        let base: [CuJointPosition; N] = match self.params.kind {
            CuJointActionKind::PositionDelta => state.positions,
            CuJointActionKind::PositionAbsolute => self.params.default_positions,
        };
        let reference: [CuJointPosition; N] = if self.has_target {
            self.previous_target
        } else {
            state.positions
        };
        let mut target = [CuJointPosition::default(); N];
        let mut report = CuJointActionReport::default();
        for j in 0..N {
            let raw = base[j].si_value() + self.params.scale[j] * f64::from(values[j]);
            if !raw.is_finite() {
                self.has_target = false;
                output.set_payload(hold(self, CuFollowStatus::ErrorEmptyTrajectory));
                return Ok(());
            }
            let ref_si = reference[j].si_value();
            let requested_delta = raw - ref_si;
            let delta_abs = requested_delta.abs();
            if delta_abs > report.max_requested_delta_si {
                report.max_requested_delta_si = delta_abs;
            }
            let stepped = match self.params.max_step {
                Some(max_step) => {
                    if delta_abs > max_step {
                        if j < 64 {
                            report.step_limited_mask |= 1u64 << j;
                        }
                        report.step_limited_count = report.step_limited_count.saturating_add(1);
                    }
                    let change = requested_delta.clamp(-max_step, max_step);
                    ref_si + change
                }
                None => raw,
            };
            target[j] = base[j].with_si_value(stepped);
        }
        let pre_limit = target;
        if self.chain.clamp_to_limits(&mut target).is_err() {
            self.has_target = false;
            output.set_payload(hold(self, CuFollowStatus::ErrorEmptyTrajectory));
            return Ok(());
        }
        for j in 0..N {
            if target[j].si_value() != pre_limit[j].si_value() {
                if j < 64 {
                    report.joint_limited_mask |= 1u64 << j;
                }
                report.joint_limited_count = report.joint_limited_count.saturating_add(1);
            }
        }
        let mut setpoint = Self::setpoint(target, CuFollowStatus::Running);
        if let Some(period) = self.params.period {
            let period = period.get::<second>();
            for j in 0..N {
                let velocity = (target[j].si_value() - reference[j].si_value()) / period;
                if !velocity.is_finite() {
                    self.has_target = false;
                    output.set_payload(hold(self, CuFollowStatus::ErrorEmptyTrajectory));
                    return Ok(());
                }
                setpoint.velocities[j] = CuJointVelocity::from_coordinate(target[j], velocity);
            }
        }
        self.previous_target = target;
        self.has_target = true;
        self.last_report = report;
        report_out.set_payload(report);
        output.set_payload(setpoint);
        Ok(())
    }
}
