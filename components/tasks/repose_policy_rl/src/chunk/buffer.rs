//! [`CuActionChunkTask`]: zero-allocation ring buffer and temporal ensembling for action chunks.

use super::params::CuActionChunkMode;
use super::params::CuActionChunkParams;
use crate::payload::CuPolicyAction;
use crate::payload::CuPolicyActionChunk;
use crate::payload::CuPolicyStatus;
use bincode::Decode;
use bincode::Encode;
use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::DecodeError;
use bincode::error::EncodeError;
use cu29::prelude::*;

/// Running weighted accumulator for one future step in the ring buffer.
#[derive(Clone, Copy, Debug, PartialEq, Encode, Decode)]
struct ChunkSlot<const ACT: usize> {
    weighted_sum: [f64; ACT],
    weight_total: f64,
    count: u32,
}

impl<const ACT: usize> Default for ChunkSlot<ACT> {
    fn default() -> Self {
        Self {
            weighted_sum: [0.0; ACT],
            weight_total: 0.0,
            count: 0,
        }
    }
}

/// Buffers or temporally ensembles [`CuPolicyActionChunk<H, ACT>`] inputs into
/// one [`CuPolicyAction<ACT>`] per control cycle, with zero heap allocation on
/// the hot path.
///
/// Downstream [`crate::CuJointActionTask`], [`crate::CuCartesianActionTask`],
/// and [`crate::CuGripperActionTask`] connect unchanged.
///
/// # Example
///
/// ```rust
/// use cu29::prelude::*;
/// use repose_policy_rl::{
///     CuActionChunkMode, CuActionChunkParams, CuActionChunkTask, CuPolicyAction,
///     CuPolicyActionChunk, CuPolicyStatus,
/// };
///
/// let mut task = CuActionChunkTask::<3, 2>::from_params(CuActionChunkParams {
///     mode: CuActionChunkMode::TemporalEnsemble { decay: 0.0 },
///     ..CuActionChunkParams::default()
/// })?;
/// let (ctx, _clock) = CuContext::new_mock_clock();
///
/// let c0 = CuMsg::new(Some(CuPolicyActionChunk {
///     model_identity: None,
///     values: [[1.0, 2.0], [3.0, 4.0], [5.0, 6.0]],
///     status: CuPolicyStatus::Fresh,
/// }));
/// let mut out = CuMsg::<CuPolicyAction<2>>::default();
/// task.process(&ctx, &c0, &mut out)?;
/// assert_eq!(out.payload().unwrap().values, [1.0, 2.0]);
///
/// // Next cycle: a second chunk overlaps step 1 ([3.0, 4.0] and [5.0, 8.0]).
/// let c1 = CuMsg::new(Some(CuPolicyActionChunk {
///     model_identity: None,
///     values: [[5.0, 8.0], [7.0, 10.0], [9.0, 12.0]],
///     status: CuPolicyStatus::Fresh,
/// }));
/// task.process(&ctx, &c1, &mut out)?;
/// assert_eq!(out.payload().unwrap().values, [4.0, 6.0]);
/// # Ok::<(), CuError>(())
/// ```
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuActionChunkTask<const H: usize, const ACT: usize> {
    params: CuActionChunkParams,
    #[reflect(ignore)]
    weights: [f64; H],
    max_steps: usize,
    #[reflect(ignore)]
    slots: [ChunkSlot<ACT>; H],
    head: usize,
    step_cycle: u32,
    steps_since_fresh: usize,
    #[reflect(ignore)]
    last_action: [f32; ACT],
    model_identity: Option<crate::CuModelIdentity>,
    faulted: bool,
}

impl<const H: usize, const ACT: usize> CuActionChunkTask<H, ACT> {
    /// Creates an action-chunk task from validated params.
    pub fn from_params(params: CuActionChunkParams) -> CuResult<Self> {
        if H == 0 {
            return Err(CuError::from(
                "repose-policy-rl: chunk horizon H must be at least 1",
            ));
        }
        if ACT == 0 {
            return Err(CuError::from(
                "repose-policy-rl: action width ACT must be at least 1",
            ));
        }
        params.validate()?;
        let max_steps = match params.execution_horizon {
            Some(limit) if limit > H => {
                return Err(CuError::from(
                    "repose-policy-rl: 'execution_horizon' must not exceed the chunk horizon H",
                ));
            }
            Some(limit) => limit,
            None => H,
        };
        let mut weights = [1.0f64; H];
        if let CuActionChunkMode::TemporalEnsemble { decay } = params.mode {
            let mut sum = 0.0f64;
            for (i, slot) in weights.iter_mut().enumerate() {
                let w = (-decay * (i as f64)).exp();
                *slot = w;
                sum += w;
            }
            if !weights.iter().all(|w| w.is_finite()) || !sum.is_finite() || sum <= 0.0 {
                return Err(CuError::from(
                    "repose-policy-rl: temporal ensemble 'decay' overflows over horizon H",
                ));
            }
        }
        Ok(Self {
            params,
            weights,
            max_steps,
            slots: [ChunkSlot::default(); H],
            head: 0,
            step_cycle: 0,
            steps_since_fresh: 0,
            last_action: [0.0; ACT],
            faulted: false,
            model_identity: None,
        })
    }

    /// Params this task runs with.
    pub fn params(&self) -> &CuActionChunkParams {
        &self.params
    }

    fn reset(&mut self) {
        self.slots = [ChunkSlot::default(); H];
        self.head = 0;
        self.step_cycle = 0;
        self.steps_since_fresh = 0;
        self.last_action = [0.0; ACT];
        self.faulted = false;
    }

    fn fault(&mut self) -> CuPolicyAction<ACT> {
        self.reset();
        self.faulted = true;
        CuPolicyAction {
            model_identity: self.model_identity,
            values: [0.0; ACT],
            status: CuPolicyStatus::Fault,
        }
    }

    fn idle_action(&self) -> CuPolicyAction<ACT> {
        CuPolicyAction {
            model_identity: self.model_identity,
            values: [0.0; ACT],
            status: CuPolicyStatus::Idle,
        }
    }

    fn weight_for(&self, count: u32) -> f64 {
        let idx = count as usize;
        if let Some(&w) = self.weights.get(idx) {
            w
        } else if let CuActionChunkMode::TemporalEnsemble { decay } = self.params.mode {
            (-decay * f64::from(count)).exp()
        } else {
            1.0
        }
    }

    /// Ingests a validated finite `Fresh` chunk; returns `false` if ensemble
    /// weights overflowed `f64`.
    fn ingest_fresh(&mut self, values: &[[f32; ACT]; H]) -> bool {
        self.faulted = false;
        self.steps_since_fresh = 0;
        match self.params.mode {
            CuActionChunkMode::Replace => {
                self.slots = [ChunkSlot::default(); H];
                self.head = 0;
                self.step_cycle = 0;
                for (slot, step) in self.slots.iter_mut().zip(values.iter()) {
                    slot.weighted_sum = step.map(f64::from);
                    slot.weight_total = 1.0;
                    slot.count = 1;
                }
                true
            }
            CuActionChunkMode::TemporalEnsemble { .. } => {
                for (s, step) in values.iter().enumerate() {
                    let idx = (self.head + s) % H;
                    let w = self.weight_for(self.slots[idx].count);
                    if !w.is_finite() {
                        return false;
                    }
                    let slot = &mut self.slots[idx];
                    for (acc, &val) in slot.weighted_sum.iter_mut().zip(step.iter()) {
                        *acc += w * f64::from(val);
                    }
                    slot.weight_total += w;
                    if !slot.weight_total.is_finite() {
                        return false;
                    }
                    slot.count = slot.count.saturating_add(1);
                }
                true
            }
        }
    }

    fn advance_step_if_complete(&mut self) {
        if self.step_cycle >= self.params.step_decimation {
            self.slots[self.head] = ChunkSlot::default();
            self.head = (self.head + 1) % H;
            self.step_cycle = 0;
        }
    }
}

impl<const H: usize, const ACT: usize> Freezable for CuActionChunkTask<H, ACT> {
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.model_identity, encoder)?;
        Encode::encode(&self.slots, encoder)?;
        Encode::encode(&self.head, encoder)?;
        Encode::encode(&self.step_cycle, encoder)?;
        Encode::encode(&self.steps_since_fresh, encoder)?;
        Encode::encode(&self.last_action, encoder)?;
        Encode::encode(&self.faulted, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        let model_identity = Decode::decode(decoder)?;
        let slots: [ChunkSlot<ACT>; H] = Decode::decode(decoder)?;
        let head: usize = Decode::decode(decoder)?;
        let step_cycle: u32 = Decode::decode(decoder)?;
        let steps_since_fresh: usize = Decode::decode(decoder)?;
        let last_action: [f32; ACT] = Decode::decode(decoder)?;
        let faulted: bool = Decode::decode(decoder)?;
        if head >= H || step_cycle >= self.params.step_decimation {
            return Err(DecodeError::Other(
                "repose-policy-rl: thawed CuActionChunkTask indices out of bounds",
            ));
        }
        self.model_identity = model_identity;
        self.slots = slots;
        self.head = head;
        self.step_cycle = step_cycle;
        self.steps_since_fresh = steps_since_fresh;
        self.last_action = last_action;
        self.faulted = faulted;
        Ok(())
    }
}

impl<const H: usize, const ACT: usize> CuTask for CuActionChunkTask<H, ACT> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(CuPolicyActionChunk<H, ACT>);
    type Output<'m> = output_msg!(CuPolicyAction<ACT>);

    fn new(cfg: Option<&ComponentConfig>, _res: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let params = cfg
            .map(ComponentConfig::deserialize_into::<CuActionChunkParams>)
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
        output.tov = input.tov;

        if let Some(chunk) = input.payload() {
            // Never ensemble or hold predictions across model changes.
            if self.model_identity != chunk.model_identity {
                self.reset();
                self.model_identity = chunk.model_identity;
            }
            match chunk.status {
                CuPolicyStatus::Idle => {
                    self.reset();
                    output.set_payload(self.idle_action());
                    return Ok(());
                }
                CuPolicyStatus::Fault => {
                    output.set_payload(self.fault());
                    return Ok(());
                }
                CuPolicyStatus::Fresh => {
                    if chunk.values.iter().flatten().any(|v| !v.is_finite())
                        || !self.ingest_fresh(&chunk.values)
                    {
                        output.set_payload(self.fault());
                        return Ok(());
                    }
                }
                CuPolicyStatus::Held => {}
            }
        }

        if self.faulted {
            output.set_payload(CuPolicyAction {
                model_identity: self.model_identity,
                values: [0.0; ACT],
                status: CuPolicyStatus::Fault,
            });
            return Ok(());
        }

        if self.step_cycle > 0 {
            let held = CuPolicyAction {
                model_identity: self.model_identity,
                values: self.last_action,
                status: CuPolicyStatus::Held,
            };
            self.step_cycle += 1;
            self.advance_step_if_complete();
            output.set_payload(held);
            return Ok(());
        }

        let slot = &self.slots[self.head];
        if self.steps_since_fresh >= self.max_steps || slot.count == 0 || slot.weight_total <= 0.0 {
            self.reset();
            output.set_payload(self.idle_action());
            return Ok(());
        }

        let inv_weight = 1.0 / slot.weight_total;
        let mut values = [0.0f32; ACT];
        for (dst, &acc) in values.iter_mut().zip(slot.weighted_sum.iter()) {
            *dst = (acc * inv_weight) as f32;
        }
        if values.iter().any(|v| !v.is_finite()) {
            output.set_payload(self.fault());
            return Ok(());
        }

        self.last_action = values;
        self.steps_since_fresh = self.steps_since_fresh.saturating_add(1);
        self.step_cycle = 1;
        self.advance_step_if_complete();
        output.set_payload(CuPolicyAction {
            model_identity: self.model_identity,
            values,
            status: CuPolicyStatus::Fresh,
        });
        Ok(())
    }
}
