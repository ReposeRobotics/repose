//! [`CuSetpointMuxTask`] implementation, bumpless arbitration, and `Freezable` state.

use super::CuSetpointMuxParams;
use super::CuSetpointMuxReport;
use super::CuSetpointSource;
use super::CuSetpointSwitchReason;
use super::params::Blend;
use super::params::quintic_correction;
use super::params::usable;
use crate::CuFollowStatus;
use crate::CuTrajectoryFollowOutput;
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
use repose_kinematics::CuJointVelocity;

/// Deterministic, bumpless mux between a classical and a policy setpoint.
///
/// Inputs are `(classical, policy)`, both [`CuTrajectoryFollowOutput<N>`];
/// output is one [`CuTrajectoryFollowOutput<N>`] for
/// `repose_controller::CuControllerTask`. Use [`CuAuditedSetpointMuxTask`](super::CuAuditedSetpointMuxTask)
/// when you also want [`CuSetpointMuxReport`] published as a Copper output
/// message in the `.copper` log.
///
/// # Arbitration
///
/// | Source | Switches to | When |
/// |---|---|---|
/// | `Classical` | `Policy` | the classical setpoint was `Running` since the last switch, is now `Finished` (transit reached, e.g. a pre-grasp pose), and the policy setpoint is `Running` |
/// | `Policy` | `Classical` | the classical setpoint is `Running` again (a new plan, e.g. a retract, preempts the policy) |
/// | `Policy` | `Hold` | the policy setpoint is missing, `Idle`, `ErrorEmptyTrajectory` (policy `Fault`), `Finished`, or not usable |
/// | `Classical` | `Hold` | the classical setpoint is not usable |
/// | `Hold` | `Classical` | the classical setpoint is `Running` and usable |
///
/// A setpoint is usable when every position, velocity, and acceleration is
/// finite and its joint kinds match the last emitted setpoint. The classical
/// source must be `Running` again before it can hand over to the policy a
/// second time, so a policy that stopped is never resumed on its own, and a
/// classical `Finished` hold that the arm has since moved away from is never
/// re-entered (that would snap back to the pre-grasp pose): `Hold` waits for
/// a new classical plan, typically one starting from the measured state.
///
/// # Bumpless transfer
///
/// On every switch the mux records the difference between the setpoint it
/// emitted last and the newly selected source, per joint, for position,
/// velocity, and acceleration. It then emits the source plus a quintic
/// correction that starts at that difference and reaches zero difference,
/// with zero rate, at `blend_time`, so position, velocity, and acceleration
/// are continuous across the switch. `Hold` targets the position emitted at
/// the switch with zero velocity; the correction carries the current
/// velocity into a short stop. A switch during a blend starts a new blend
/// from the blended setpoint. The correction can overshoot the source by a
/// fraction of the switching velocity times `blend_time`; the controller's
/// own joint limits still apply.
///
/// # Status
///
/// The source status is passed through, except that a blend into a
/// `Finished` source or into `Hold` reports `Running`, and a settled `Hold`
/// reports `Finished`, so the controller tracks the held target (`Holding`)
/// rather than falling back to the measured position. A missing classical
/// setpoint while `Classical` is active emits the last setpoint with zero
/// velocity and `Idle`.
///
/// # Clock and replay
///
/// The blend clock is the `Tov::Time` of the active source's input (the
/// other input's, then `ctx.now()`, as fallback); that `Tov` is propagated
/// to the output. Source, arming, last setpoint, and blend round-trip
/// through `Freezable`.
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuSetpointMuxTask<const N: usize> {
    params: CuSetpointMuxParams,
    source: CuSetpointSource,
    /// The classical source ran since the last switch and may hand over.
    armed: bool,
    #[reflect(ignore)]
    last: Option<CuTrajectoryFollowOutput<N>>,
    #[reflect(ignore)]
    hold: [CuJointPosition; N],
    #[reflect(ignore)]
    blend: Option<Blend<N>>,
    #[reflect(ignore)]
    pub(super) reason: CuSetpointSwitchReason,
    #[reflect(ignore)]
    pub(super) last_report: CuSetpointMuxReport,
}

impl<const N: usize> Default for CuSetpointMuxTask<N> {
    fn default() -> Self {
        Self {
            params: CuSetpointMuxParams::default(),
            source: CuSetpointSource::Classical,
            armed: false,
            last: None,
            hold: [CuJointPosition::default(); N],
            blend: None,
            reason: CuSetpointSwitchReason::Initial,
            last_report: CuSetpointMuxReport::default(),
        }
    }
}

impl<const N: usize> CuSetpointMuxTask<N> {
    /// Creates a mux following the classical source.
    pub fn from_params(params: CuSetpointMuxParams) -> CuResult<Self> {
        params.validate()?;
        Ok(Self {
            params,
            ..Self::default()
        })
    }

    /// Params this task runs with.
    pub fn params(&self) -> &CuSetpointMuxParams {
        &self.params
    }

    /// Source the mux currently follows.
    pub fn source(&self) -> CuSetpointSource {
        self.source
    }

    /// Whether a bumpless blend is in progress.
    pub fn is_blending(&self) -> bool {
        self.blend.is_some()
    }

    /// Most recent per-cycle arbitration telemetry report updated by
    /// [`Self::evaluate`] (or [`CuAuditedSetpointMuxTask`](super::CuAuditedSetpointMuxTask)).
    pub fn last_report(&self) -> &CuSetpointMuxReport {
        &self.last_report
    }

    fn hold_setpoint(&self) -> CuTrajectoryFollowOutput<N> {
        CuTrajectoryFollowOutput {
            positions: self.hold,
            velocities: self.hold.map(|q| CuJointVelocity::from_coordinate(q, 0.0)),
            accelerations: self
                .hold
                .map(|q| CuJointAcceleration::from_coordinate(q, 0.0)),
            status: CuFollowStatus::Finished,
        }
    }

    /// Switches to `source` with `reference` as its setpoint this cycle,
    /// starting a blend from the last emitted setpoint.
    fn switch(
        &mut self,
        source: CuSetpointSource,
        reference: &CuTrajectoryFollowOutput<N>,
        now: CuTime,
    ) {
        self.source = source;
        self.armed =
            source == CuSetpointSource::Classical && reference.status == CuFollowStatus::Running;
        self.blend = None;
        let Some(last) = self.last.as_ref() else {
            return;
        };
        if self.params.blend_time.get::<second>() <= 0.0 {
            return;
        }
        let mut blend = Blend {
            start_ns: now.as_nanos(),
            position: [0.0; N],
            velocity: [0.0; N],
            acceleration: [0.0; N],
        };
        for j in 0..N {
            blend.position[j] = last.positions[j].si_value() - reference.positions[j].si_value();
            blend.velocity[j] = last.velocities[j].si_value() - reference.velocities[j].si_value();
            blend.acceleration[j] =
                last.accelerations[j].si_value() - reference.accelerations[j].si_value();
        }
        self.blend = Some(blend);
    }

    /// Enters `Hold` at the last emitted position.
    fn enter_hold(&mut self, now: CuTime) {
        if let Some(last) = self.last.as_ref() {
            self.hold = last.positions;
        }
        let reference = self.hold_setpoint();
        self.switch(CuSetpointSource::Hold, &reference, now);
    }

    /// Applies the active blend to `reference`; ends it once settled.
    fn apply_blend(&mut self, reference: &mut CuTrajectoryFollowOutput<N>, now: CuTime) {
        let Some(blend) = self.blend else {
            return;
        };
        let duration = self.params.blend_time.get::<second>();
        let elapsed = now.as_nanos().saturating_sub(blend.start_ns) as f64 / 1_000_000_000.0;
        if elapsed >= duration {
            self.blend = None;
            return;
        }
        for j in 0..N {
            let (p, v, a) = quintic_correction(
                blend.position[j],
                blend.velocity[j],
                blend.acceleration[j],
                duration,
                elapsed,
            );
            let q = reference.positions[j];
            reference.positions[j] = q.with_si_value(q.si_value() + p);
            reference.velocities[j] =
                CuJointVelocity::from_coordinate(q, reference.velocities[j].si_value() + v);
            reference.accelerations[j] =
                CuJointAcceleration::from_coordinate(q, reference.accelerations[j].si_value() + a);
        }
        if matches!(
            reference.status,
            CuFollowStatus::Finished | CuFollowStatus::Idle
        ) {
            reference.status = CuFollowStatus::Running;
        }
    }

    /// Evaluates one arbitration cycle, writing the setpoint and telemetry
    /// report into caller-provided buffers without allocating.
    pub fn evaluate(
        &mut self,
        classical: Option<&CuTrajectoryFollowOutput<N>>,
        policy: Option<&CuTrajectoryFollowOutput<N>>,
        now: CuTime,
        out_setpoint: &mut CuTrajectoryFollowOutput<N>,
        out_report: &mut CuSetpointMuxReport,
    ) {
        let (out, switched) = self.step_core(classical, policy, now);
        *out_setpoint = out;
        let (blending, blend_progress) = match self.blend {
            Some(blend) => {
                let duration = self.params.blend_time.get::<second>();
                if duration > 0.0 {
                    let elapsed =
                        now.as_nanos().saturating_sub(blend.start_ns) as f64 / 1_000_000_000.0;
                    (true, (elapsed / duration).clamp(0.0, 1.0))
                } else {
                    (false, 1.0)
                }
            }
            None => (false, 1.0),
        };
        let report = CuSetpointMuxReport {
            source: self.source,
            switched,
            reason: self.reason,
            blending,
            blend_progress,
        };
        self.last_report = report;
        *out_report = report;
    }

    #[inline]
    fn step_core(
        &mut self,
        classical: Option<&CuTrajectoryFollowOutput<N>>,
        policy: Option<&CuTrajectoryFollowOutput<N>>,
        now: CuTime,
    ) -> (CuTrajectoryFollowOutput<N>, bool) {
        let prev_source = self.source;
        let last = self.last.clone();
        let classical_running =
            classical.filter(|c| c.status == CuFollowStatus::Running && usable(c, last.as_ref()));

        match self.source {
            CuSetpointSource::Classical => match classical {
                Some(c) if !usable(c, last.as_ref()) => {
                    self.reason = CuSetpointSwitchReason::ClassicalUnusable;
                    self.enter_hold(now);
                }
                Some(c) => {
                    let policy_ready = policy.filter(|p| {
                        p.status == CuFollowStatus::Running && usable(p, last.as_ref())
                    });
                    match (c.status, policy_ready) {
                        (CuFollowStatus::Running, _) => self.armed = true,
                        (CuFollowStatus::Finished, Some(p)) if self.armed => {
                            self.reason = CuSetpointSwitchReason::TransitFinishedToPolicy;
                            self.switch(CuSetpointSource::Policy, p, now);
                        }
                        _ => {}
                    }
                }
                None => {}
            },
            CuSetpointSource::Policy => {
                if let Some(c) = classical_running {
                    self.reason = CuSetpointSwitchReason::ClassicalPreempted;
                    self.switch(CuSetpointSource::Classical, c, now);
                } else {
                    let drop_reason = match policy {
                        None => Some(CuSetpointSwitchReason::PolicyMissing),
                        Some(p) => match p.status {
                            CuFollowStatus::Running if usable(p, last.as_ref()) => None,
                            CuFollowStatus::Running => Some(CuSetpointSwitchReason::PolicyUnusable),
                            CuFollowStatus::Idle => Some(CuSetpointSwitchReason::PolicyIdle),
                            CuFollowStatus::Finished => {
                                Some(CuSetpointSwitchReason::PolicyFinished)
                            }
                            CuFollowStatus::ErrorEmptyTrajectory => {
                                Some(CuSetpointSwitchReason::PolicyFault)
                            }
                        },
                    };
                    if let Some(reason) = drop_reason {
                        self.reason = reason;
                        self.enter_hold(now);
                    }
                }
            }
            CuSetpointSource::Hold => {
                if let Some(c) = classical_running {
                    self.reason = CuSetpointSwitchReason::ClassicalPreempted;
                    self.switch(CuSetpointSource::Classical, c, now);
                }
            }
        }

        let mut out = match self.source {
            CuSetpointSource::Classical => match classical {
                Some(c) => c.clone(),
                None => {
                    self.blend = None;
                    let positions = last
                        .as_ref()
                        .map_or([CuJointPosition::default(); N], |l| l.positions);
                    CuTrajectoryFollowOutput {
                        positions,
                        velocities: positions.map(|q| CuJointVelocity::from_coordinate(q, 0.0)),
                        accelerations: positions
                            .map(|q| CuJointAcceleration::from_coordinate(q, 0.0)),
                        status: CuFollowStatus::Idle,
                    }
                }
            },
            // Usable and `Running`, checked above.
            CuSetpointSource::Policy => policy.cloned().unwrap_or_else(|| self.hold_setpoint()),
            CuSetpointSource::Hold => self.hold_setpoint(),
        };
        // A classical cancel (`Idle` / `ErrorEmptyTrajectory`) passes through
        // unblended: the controller then holds the measured state.
        if matches!(
            out.status,
            CuFollowStatus::Idle | CuFollowStatus::ErrorEmptyTrajectory
        ) && self.source == CuSetpointSource::Classical
        {
            self.blend = None;
        }
        self.apply_blend(&mut out, now);
        self.last = Some(out.clone());
        (out, self.source != prev_source)
    }

    /// Arbitration and output for one cycle; see the type docs.
    #[cfg(test)]
    pub(super) fn step(
        &mut self,
        classical: Option<&CuTrajectoryFollowOutput<N>>,
        policy: Option<&CuTrajectoryFollowOutput<N>>,
        now: CuTime,
    ) -> CuTrajectoryFollowOutput<N> {
        self.step_core(classical, policy, now).0
    }

    pub(super) fn input_now<'m>(
        &self,
        ctx: &CuContext,
        input: &<Self as CuTask>::Input<'m>,
    ) -> CuTime {
        let (primary, secondary) = match self.source {
            CuSetpointSource::Policy => (input.1.tov, input.0.tov),
            _ => (input.0.tov, input.1.tov),
        };
        match (primary, secondary) {
            (Tov::Time(t), _) | (_, Tov::Time(t)) => t,
            _ => ctx.now(),
        }
    }

    pub(super) fn output_tov<'m>(&self, input: &<Self as CuTask>::Input<'m>) -> Tov {
        match self.source {
            CuSetpointSource::Policy => input.1.tov,
            _ => input.0.tov,
        }
    }
}

/// The frozen state has the same encoded size in every state (no `Option`,
/// no varint counter), because Copper sizes the keyframe buffer once, before
/// the first cycle, from each task's frozen size at that time.
impl<const N: usize> Freezable for CuSetpointMuxTask<N> {
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.source, encoder)?;
        Encode::encode(&self.armed, encoder)?;
        Encode::encode(&self.last.is_some(), encoder)?;
        match self.last.as_ref() {
            Some(last) => Encode::encode(last, encoder)?,
            None => Encode::encode(&CuTrajectoryFollowOutput::<N>::default(), encoder)?,
        }
        Encode::encode(&self.hold, encoder)?;
        let blend = self.blend.unwrap_or(Blend {
            start_ns: 0,
            position: [0.0; N],
            velocity: [0.0; N],
            acceleration: [0.0; N],
        });
        Encode::encode(&self.blend.is_some(), encoder)?;
        Encode::encode(&blend.start_ns.to_le_bytes(), encoder)?;
        Encode::encode(&blend.position, encoder)?;
        Encode::encode(&blend.velocity, encoder)?;
        Encode::encode(&blend.acceleration, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        self.source = Decode::decode(decoder)?;
        self.armed = Decode::decode(decoder)?;
        let has_last: bool = Decode::decode(decoder)?;
        let last: CuTrajectoryFollowOutput<N> = Decode::decode(decoder)?;
        self.last = has_last.then_some(last);
        self.hold = Decode::decode(decoder)?;
        let has_blend: bool = Decode::decode(decoder)?;
        let start: [u8; 8] = Decode::decode(decoder)?;
        let blend = Blend {
            start_ns: u64::from_le_bytes(start),
            position: Decode::decode(decoder)?,
            velocity: Decode::decode(decoder)?,
            acceleration: Decode::decode(decoder)?,
        };
        self.blend = has_blend.then_some(blend);
        self.reason = CuSetpointSwitchReason::Initial;
        self.last_report = CuSetpointMuxReport {
            source: self.source,
            switched: false,
            reason: self.reason,
            blending: self.blend.is_some(),
            blend_progress: if self.blend.is_some() { 0.0 } else { 1.0 },
        };
        Ok(())
    }
}

impl<const N: usize> CuTask for CuSetpointMuxTask<N> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, CuTrajectoryFollowOutput<N>, CuTrajectoryFollowOutput<N>);
    type Output<'m> = output_msg!(CuTrajectoryFollowOutput<N>);

    fn new(cfg: Option<&ComponentConfig>, _res: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let params = cfg
            .map(ComponentConfig::deserialize_into::<CuSetpointMuxParams>)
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
        let now = self.input_now(ctx, input);
        let (out, _) = self.step_core(input.0.payload(), input.1.payload(), now);
        output.tov = self.output_tov(input);
        output.set_payload(out);
        Ok(())
    }
}
