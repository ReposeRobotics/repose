//! Configuration parameters for [`CuActionChunkTask`] and [`CuChunkPolicyTask`].

#[cfg(doc)]
use super::CuActionChunkTask;
#[cfg(doc)]
use super::CuChunkPolicyTask;
#[cfg(doc)]
use crate::payload::CuPolicyStatus;
use crate::policy::CuBoundPolicy;
use cu29::prelude::*;
use serde::Deserialize;
use serde::Serialize;

/// Canonical exponential temporal-ensembling decay (`0.01`, Zhao et al., ACT).
pub const DEFAULT_ENSEMBLE_DECAY: f64 = 0.01;

fn default_ensemble_decay() -> f64 {
    DEFAULT_ENSEMBLE_DECAY
}

fn default_decimation() -> u32 {
    1
}

/// How [`CuActionChunkTask`] combines incoming `Fresh` chunks across cycles.
///
/// In RON:
///
/// ```ron
/// "mode": "replace"
/// // or
/// "mode": {"temporal_ensemble": {"decay": 0.01}}
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[serde(rename_all = "snake_case")]
pub enum CuActionChunkMode {
    /// Receding-horizon execution: each `Fresh` chunk discards any remaining
    /// buffered steps and starts immediately from its step `0`. Use for
    /// multimodal policies (diffusion, flow matching) where averaging distinct
    /// action modes across chunks is undesirable.
    Replace,
    /// Exponential temporal ensembling (Zhao et al., ACT): overlapping chunks
    /// covering the same target step are combined with normalized weights
    /// `w_i = exp(-decay * i)`, where `i = 0` is the oldest chunk covering
    /// that step and larger `i` are newer chunks.
    ///
    /// - `decay > 0.0` weights older committed predictions higher for smooth
    ///   execution (ACT default: [`DEFAULT_ENSEMBLE_DECAY`] = `0.01`).
    /// - `decay == 0.0` averages all overlapping predictions uniformly.
    /// - `decay < 0.0` weights newer predictions higher for faster reaction.
    TemporalEnsemble {
        /// Exponential decay per overlapping chunk (dimensionless); defaults
        /// to [`DEFAULT_ENSEMBLE_DECAY`] (`0.01`).
        #[serde(default = "default_ensemble_decay")]
        decay: f64,
    },
}

impl Default for CuActionChunkMode {
    fn default() -> Self {
        Self::TemporalEnsemble {
            decay: DEFAULT_ENSEMBLE_DECAY,
        }
    }
}

/// Parameters of [`CuActionChunkTask`]; the node `config:` block.
///
/// ```ron
/// config: {
///     "mode": {"temporal_ensemble": {"decay": 0.01}}, // or "replace"
///     "step_decimation": 1,                           // cycles per chunk step
///     "execution_horizon": 8,                         // optional; <= H
/// }
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[serde(default, deny_unknown_fields)]
pub struct CuActionChunkParams {
    /// How incoming `Fresh` chunks update the horizon; defaults to
    /// `temporal_ensemble` with `decay = 0.01`.
    pub mode: CuActionChunkMode,
    /// Control cycles each chunk step spans (`>= 1`); defaults to `1`.
    ///
    /// Cycle `0` of a step emits [`CuPolicyStatus::Fresh`]; the remaining
    /// `step_decimation - 1` cycles repeat that step's action with
    /// [`CuPolicyStatus::Held`], so downstream delta action tasks apply the
    /// step once and hold between steps. The chunk step period is
    /// `step_decimation / rate_target_hz` and must match the step spacing the
    /// policy was trained at.
    pub step_decimation: u32,
    /// Maximum number of chunk steps executed without a new `Fresh` chunk
    /// before starving to [`CuPolicyStatus::Idle`] (`1..=H`). `None` allows
    /// all `H` steps of a chunk to execute.
    pub execution_horizon: Option<usize>,
}

impl Default for CuActionChunkParams {
    fn default() -> Self {
        Self {
            mode: CuActionChunkMode::default(),
            step_decimation: default_decimation(),
            execution_horizon: None,
        }
    }
}

impl CuActionChunkParams {
    /// Checks `step_decimation`, `execution_horizon`, and finiteness of any
    /// temporal-ensemble decay. Horizon-dependent bounds (`execution_horizon <= H`
    /// and exponential overflow over `H`) are checked by
    /// [`CuActionChunkTask::from_params`].
    pub fn validate(&self) -> CuResult<()> {
        if self.step_decimation == 0 {
            return Err(CuError::from(
                "repose-policy-rl: 'step_decimation' must be at least 1",
            ));
        }
        if self.execution_horizon == Some(0) {
            return Err(CuError::from(
                "repose-policy-rl: 'execution_horizon' must be at least 1",
            ));
        }
        if let CuActionChunkMode::TemporalEnsemble { decay } = self.mode
            && !decay.is_finite()
        {
            return Err(CuError::from(
                "repose-policy-rl: temporal ensemble 'decay' must be finite",
            ));
        }
        Ok(())
    }
}

/// Parameters of [`CuChunkPolicyTask`]; the node `config:` block.
///
/// ```ron
/// config: {
///     "model": "act_policy.onnx",
///     "model_hash": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
///     "decimation": 1,
///     "max_observation_abs": 10.0,
///     "observation_bound_policy": "clamp",
///     "max_action_abs": 1.0,
///     "action_bound_policy": "clamp",
/// }
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Reflect)]
#[serde(default, deny_unknown_fields)]
pub struct CuChunkPolicyParams {
    /// ONNX model path, resolved relative to the process working directory.
    /// Required: an empty path is rejected by [`Self::validate`].
    pub model: String,
    /// Optional trusted SHA-384 pin (96 hex digits). Every load computes and logs the digest.
    #[serde(default)]
    pub model_hash: Option<crate::CuModelHash>,
    /// Maximum regular file size in bytes (default 256 MiB).
    #[serde(default = "crate::provenance::default_max_model_bytes")]
    pub max_model_bytes: u64,
    /// Required signature checks. Defaults to hash_only.
    #[serde(default)]
    pub model_verification: crate::CuModelVerification,
    /// Detached Ed25519 signature for ed25519 or hybrid_required.
    #[serde(default)]
    pub model_signature: Option<crate::CuModelSignature>,
    /// Detached ML-DSA-65 signature for hybrid_required.
    #[serde(default)]
    pub ml_dsa_signature: Option<crate::CuModelSignature>,
    /// Optional trusted signer key identifier when verifying against a [`repose_crypto::CuTrustStore`].
    #[serde(default)]
    pub signer_key_id: Option<repose_crypto::CuKeyId>,
    /// Infer a new chunk every `decimation`-th cycle and emit
    /// [`CuPolicyStatus::Held`] on the cycles in between. Counts cycles, not
    /// wall time, so replay is cycle-exact. Defaults to `1`.
    pub decimation: u32,
    /// Optional symmetric magnitude bound on observation features
    /// (dimensionless; must be positive and finite when `Some`). Checked on
    /// every usable cycle after finiteness; behavior when exceeded is
    /// governed by `observation_bound_policy`. `None` disables the check.
    pub max_observation_abs: Option<f32>,
    /// Policy when a finite observation feature exceeds `max_observation_abs`;
    /// defaults to `clamp`.
    pub observation_bound_policy: CuBoundPolicy,
    /// Optional symmetric magnitude bound on raw ONNX action chunk elements
    /// (dimensionless; must be positive and finite when `Some`). Behavior when
    /// exceeded is governed by `action_bound_policy`. `None` disables the
    /// check.
    pub max_action_abs: Option<f32>,
    /// Policy when a finite raw chunk element exceeds `max_action_abs`;
    /// defaults to `clamp`.
    pub action_bound_policy: CuBoundPolicy,
}

impl Default for CuChunkPolicyParams {
    fn default() -> Self {
        Self {
            model: String::new(),
            model_hash: None,
            max_model_bytes: crate::provenance::default_max_model_bytes(),
            model_signature: None,
            model_verification: Default::default(),
            ml_dsa_signature: None,
            signer_key_id: None,
            decimation: default_decimation(),
            max_observation_abs: None,
            observation_bound_policy: CuBoundPolicy::default(),
            max_action_abs: None,
            action_bound_policy: CuBoundPolicy::default(),
        }
    }
}

impl CuChunkPolicyParams {
    /// Checks the model path, decimation, and optional observation/action bounds.
    pub fn validate(&self) -> CuResult<()> {
        crate::provenance::validate_limit(self.max_model_bytes)?;
        crate::provenance::validate_verification_inputs(
            self.model_verification,
            self.model_signature.as_ref(),
            self.ml_dsa_signature.as_ref(),
        )?;
        if self.model.is_empty() {
            return Err(CuError::from(
                "repose-policy-rl: missing required 'model' path",
            ));
        }
        if self.decimation == 0 {
            return Err(CuError::from(
                "repose-policy-rl: 'decimation' must be at least 1",
            ));
        }
        if let Some(limit) = self.max_observation_abs
            && (!limit.is_finite() || limit <= 0.0)
        {
            return Err(CuError::from(
                "repose-policy-rl: 'max_observation_abs' must be positive and finite",
            ));
        }
        if let Some(limit) = self.max_action_abs
            && (!limit.is_finite() || limit <= 0.0)
        {
            return Err(CuError::from(
                "repose-policy-rl: 'max_action_abs' must be positive and finite",
            ));
        }
        Ok(())
    }
}
