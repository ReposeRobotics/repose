//! Real-time [`CuSafetyShieldTask`] implementation.

mod checks;
mod evaluate;

use crate::params::CuHoldRelease;
use crate::params::CuSafetyShieldParams;
use crate::report::CuSafetyReport;
use crate::report::CuSafetyVerdict;
use crate::report::CuSafetyWitness;
use bincode::Decode;
use bincode::Encode;
use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::DecodeError;
use bincode::error::EncodeError;
use cu_spatial_payloads::Transform3D;
use cu29::prelude::*;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Velocity;
use cu29::units::si::length::meter;
use repose_collision::CuCollisionEnv;
use repose_collision::CuCollisionMonitor;
use repose_collision::CuCollisionReport;
use repose_collision::CuPlanningScene;
use repose_collision::CuRobotCollisionModel;
use repose_collision::CuSceneRevision;
use repose_collision::DEFAULT_MAX_ATTACHED;
use repose_collision::DEFAULT_MAX_CONTACTS;
use repose_collision::DEFAULT_MAX_OBSTACLES;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuKinematicChain;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;

/// Real-time safety shield `CuTask` sitting between a setpoint source and
/// `CuControllerTask`.
///
/// Evaluates robot health (`EmergencyStop` / `Fault`), joint position, velocity,
/// and acceleration limits, self/environment/attached collision margins along the
/// swept segment from the last accepted configuration, optional Cartesian
/// workspace bounds, optional TCP linear speed limit, and an optional swept
/// braking-horizon lookahead. TCP speed and braking use the largest of the
/// commanded, measured, and finite-difference velocities, so a position jump
/// commanded at zero velocity cannot bypass them. Any violation holds the last
/// safe configuration (or clamped measured state) with zero velocity and
/// acceleration, never passing an unsafe setpoint downstream; with
/// [`CuHoldRelease::OnIdle`] or [`CuHoldRelease::Manual`] the hold latches.
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuSafetyShieldTask<
    const N: usize,
    const M: usize = N,
    const MAX_OBS: usize = DEFAULT_MAX_OBSTACLES,
    const MAX_ATTACHED: usize = DEFAULT_MAX_ATTACHED,
    const MAX_CONTACTS: usize = DEFAULT_MAX_CONTACTS,
> {
    #[reflect(ignore)]
    params: CuSafetyShieldParams<N, M>,
    #[reflect(ignore)]
    chain: CuKinematicChain<N>,
    #[reflect(ignore)]
    model: CuRobotCollisionModel<N, M>,
    monitor: CuCollisionMonitor,
    #[reflect(ignore)]
    last_safe: Option<[CuJointPosition; N]>,
    #[reflect(ignore)]
    latched: Option<CuSafetyWitness>,
    #[reflect(ignore)]
    scratch_report: CuCollisionReport<MAX_CONTACTS>,
}

/// Everything needed to finish a held cycle besides the verdict itself.
struct HoldContext<'a, 'e, const N: usize> {
    /// Scene to revalidate `last_safe` against; `None` emits an unverified hold.
    verify: Option<&'a CuCollisionEnv<'e>>,
    state: Option<&'a CuJointStatePayload<N>>,
    min_clearance_m: f64,
    tcp_speed: Velocity,
    scene_revision: CuSceneRevision,
}

impl<
    const N: usize,
    const M: usize,
    const MAX_OBS: usize,
    const MAX_ATTACHED: usize,
    const MAX_CONTACTS: usize,
> CuSafetyShieldTask<N, M, MAX_OBS, MAX_ATTACHED, MAX_CONTACTS>
{
    /// Builds and validates a safety shield from [`CuSafetyShieldParams`].
    pub fn from_params(params: CuSafetyShieldParams<N, M>) -> CuResult<Self> {
        params.validate()?;
        let chain = params.resolve_chain()?;
        let model = params.resolve_collision_model()?;
        Ok(Self {
            params,
            chain,
            model,
            monitor: CuCollisionMonitor::new(),
            last_safe: None,
            latched: None,
            scratch_report: CuCollisionReport::default(),
        })
    }

    /// Borrows the shield parameters.
    pub const fn params(&self) -> &CuSafetyShieldParams<N, M> {
        &self.params
    }

    /// Borrows the resolved kinematic chain.
    pub const fn chain(&self) -> &CuKinematicChain<N> {
        &self.chain
    }

    /// Borrows the resolved robot collision model.
    pub const fn model(&self) -> &CuRobotCollisionModel<N, M> {
        &self.model
    }

    /// Borrows the internal edge-detecting collision monitor.
    pub const fn monitor(&self) -> &CuCollisionMonitor {
        &self.monitor
    }

    /// Returns the currently latched safe joint positions, if any.
    pub const fn last_safe(&self) -> Option<&[CuJointPosition; N]> {
        self.last_safe.as_ref()
    }

    /// Returns the witness of the violation that latched the hold, if latched.
    pub const fn latched(&self) -> Option<CuSafetyWitness> {
        self.latched
    }

    /// Releases a latched hold (operator acknowledgement for
    /// [`CuHoldRelease::Manual`]). The next cycle is evaluated from scratch: an
    /// active robot fault or a still-unsafe setpoint holds (and latches) again.
    pub fn reset_hold(&mut self) {
        self.latched = None;
    }

    /// Latches the hold on `witness` unless releases are automatic or a latch
    /// is already engaged (the first cause is kept).
    fn engage_latch(&mut self, witness: CuSafetyWitness) {
        if self.params.hold_release != CuHoldRelease::Automatic && self.latched.is_none() {
            self.latched = Some(witness);
        }
    }

    /// Writes a held cycle: hold setpoint, latch, monitor edge, and report.
    fn finish_hold(
        &mut self,
        verdict: CuSafetyVerdict,
        witness: CuSafetyWitness,
        ctx: &HoldContext<'_, '_, N>,
        out_setpoint: &mut CuTrajectoryFollowOutput<N>,
        out_report: &mut CuSafetyReport,
    ) {
        match ctx.verify {
            Some(env) => self.write_validated_safe_hold(env, ctx.state, out_setpoint),
            None => {
                let had_anchor = self.last_safe.is_some();
                self.write_unverified_hold(had_anchor, ctx.state, out_setpoint);
            }
        }
        if verdict != CuSafetyVerdict::HeldLatched {
            self.engage_latch(witness);
        }
        *out_report = CuSafetyReport {
            verdict,
            transition: self.monitor.update(true),
            near_miss: false,
            min_clearance: Length::new::<meter>(ctx.min_clearance_m),
            tcp_speed: ctx.tcp_speed,
            witness,
            scene_revision: ctx.scene_revision,
        };
    }

    /// Zero positions matching each joint's coordinate variant in the chain.
    fn zero_positions(&self) -> [CuJointPosition; N] {
        core::array::from_fn(|j| self.chain.joints()[j].limits.lower().with_si_value(0.0))
    }

    /// Returns measured joint positions clamped to chain limits if every coordinate
    /// is finite and matches its joint type.
    fn valid_clamped_measured(
        &self,
        state: Option<&CuJointStatePayload<N>>,
    ) -> Option<[CuJointPosition; N]> {
        let state = state?;
        let mut clamped = state.positions;
        self.chain.clamp_to_limits(&mut clamped).ok()?;
        Some(clamped)
    }

    /// Returns `true` when `hold_q` is collision-free in `env` and inside any
    /// configured workspace bounds.
    fn is_hold_safe(&mut self, hold_q: &[CuJointPosition; N], env: &CuCollisionEnv<'_>) -> bool {
        let mut hold_frames = [Transform3D::<f64>::identity(); N];
        let mut hold_ee = Transform3D::<f64>::identity();
        if self
            .chain
            .forward_frames(hold_q, &mut hold_frames, &mut hold_ee)
            .is_err()
        {
            return false;
        }
        if self
            .model
            .check_frames_with_closest(&hold_frames, env, &mut self.scratch_report)
            .is_err()
            || !self.scratch_report.is_collision_free()
        {
            return false;
        }
        if let Some(ws) = &self.params.workspace {
            let mat = hold_ee.to_matrix();
            if ws.evaluate_point([mat[0][3], mat[1][3], mat[2][3]]).0 < 0.0 {
                return false;
            }
        }
        true
    }

    /// Writes a zero-velocity, zero-acceleration setpoint at `positions`.
    fn write_still(
        positions: [CuJointPosition; N],
        status: CuFollowStatus,
        out_setpoint: &mut CuTrajectoryFollowOutput<N>,
    ) {
        *out_setpoint = CuTrajectoryFollowOutput {
            positions,
            velocities: positions.map(|q| CuJointVelocity::from_coordinate(q, 0.0)),
            accelerations: positions.map(|q| CuJointAcceleration::from_coordinate(q, 0.0)),
            status,
        };
    }

    /// Writes a non-motion fallback when no safe cached configuration can be
    /// verified against the current scene: `Idle` when an anchor existed (so the
    /// controller holds measured state / brakes instead of driving toward a stale
    /// configuration or zeros), or `ErrorEmptyTrajectory` zeros when uninitialized.
    fn write_unverified_hold(
        &self,
        had_anchor: bool,
        state: Option<&CuJointStatePayload<N>>,
        out_setpoint: &mut CuTrajectoryFollowOutput<N>,
    ) {
        if had_anchor {
            let positions = self
                .valid_clamped_measured(state)
                .unwrap_or_else(|| self.zero_positions());
            Self::write_still(positions, CuFollowStatus::Idle, out_setpoint);
        } else {
            Self::write_still(
                self.zero_positions(),
                CuFollowStatus::ErrorEmptyTrajectory,
                out_setpoint,
            );
        }
    }

    /// Revalidates any cached `last_safe` against `env` (and workspace bounds)
    /// before emitting it as a `Finished` hold. If `last_safe` is no longer safe
    /// in `env`, clears it and emits a non-motion `Idle` fallback instead.
    fn write_validated_safe_hold(
        &mut self,
        env: &CuCollisionEnv<'_>,
        state: Option<&CuJointStatePayload<N>>,
        out_setpoint: &mut CuTrajectoryFollowOutput<N>,
    ) {
        if let Some(pos) = self.last_safe {
            if self.is_hold_safe(&pos, env) {
                Self::write_still(pos, CuFollowStatus::Finished, out_setpoint);
            } else {
                self.last_safe = None;
                self.write_unverified_hold(true, state, out_setpoint);
            }
        } else {
            self.write_unverified_hold(false, state, out_setpoint);
        }
    }
}

/// Fixed-size snapshot: Copper sizes the keyframe buffer from the first frozen
/// snapshot, so `in_collision`, `last_safe`, and the latch always encode to the
/// exact same byte count regardless of `Some`/`None` or witness variant.
impl<
    const N: usize,
    const M: usize,
    const MAX_OBS: usize,
    const MAX_ATTACHED: usize,
    const MAX_CONTACTS: usize,
> Freezable for CuSafetyShieldTask<N, M, MAX_OBS, MAX_ATTACHED, MAX_CONTACTS>
{
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.monitor.in_collision(), encoder)?;
        Encode::encode(&self.last_safe.is_some(), encoder)?;
        let pos = self.last_safe.unwrap_or_else(|| self.zero_positions());
        Encode::encode(&pos, encoder)?;
        Encode::encode(&self.latched.is_some(), encoder)?;
        let witness = self.latched.unwrap_or_default().to_fixed();
        Encode::encode(&witness, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        let in_collision: bool = Decode::decode(decoder)?;
        let has_last_safe: bool = Decode::decode(decoder)?;
        let pos: [CuJointPosition; N] = Decode::decode(decoder)?;
        let is_latched: bool = Decode::decode(decoder)?;
        let witness: [u8; 9] = Decode::decode(decoder)?;
        if in_collision {
            let _ = self.monitor.update(true);
        } else {
            self.monitor.reset();
        }
        self.last_safe = has_last_safe.then_some(pos);
        self.latched = is_latched.then(|| CuSafetyWitness::from_fixed(witness));
        Ok(())
    }
}

impl<
    const N: usize,
    const M: usize,
    const MAX_OBS: usize,
    const MAX_ATTACHED: usize,
    const MAX_CONTACTS: usize,
> CuTask for CuSafetyShieldTask<N, M, MAX_OBS, MAX_ATTACHED, MAX_CONTACTS>
{
    type Resources<'r> = ();
    type Input<'m> = input_msg!(
        'm,
        CuTrajectoryFollowOutput<N>,
        CuJointStatePayload<N>,
        CuPlanningScene<MAX_OBS, MAX_ATTACHED>
    );
    type Output<'m> = output_msg!(CuTrajectoryFollowOutput<N>, CuSafetyReport);

    fn new(cfg: Option<&ComponentConfig>, _res: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let params: CuSafetyShieldParams<N, M> = cfg
            .map(ComponentConfig::deserialize_into::<CuSafetyShieldParams<N, M>>)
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
        let tov = if !matches!(input.0.tov, Tov::None) {
            input.0.tov
        } else if !matches!(input.1.tov, Tov::None) {
            input.1.tov
        } else {
            input.2.tov
        };
        output.0.tov = tov;
        output.1.tov = tov;

        let mut out_setpoint = CuTrajectoryFollowOutput::default();
        let mut out_report = CuSafetyReport::default();
        self.evaluate(
            input.0.payload(),
            input.1.payload(),
            input.2.payload(),
            &mut out_setpoint,
            &mut out_report,
        )?;
        output.0.set_payload(out_setpoint);
        output.1.set_payload(out_report);
        Ok(())
    }
}
