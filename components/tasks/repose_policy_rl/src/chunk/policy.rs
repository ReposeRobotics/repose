//! [`CuChunkPolicyTask`]: stateless chunked ONNX inference (`[1, OBS] -> [1, H, ACT]`).

#[cfg(doc)]
use super::CuActionChunkTask;
use super::params::CuChunkPolicyParams;
use crate::backend::CuPolicyBackend;
use crate::payload::CuPolicyActionChunk;
use crate::payload::CuPolicyObservation;
use crate::payload::CuPolicyStatus;
use crate::policy::CuBoundPolicy;
use bincode::Decode;
use bincode::Encode;
use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::DecodeError;
use bincode::error::EncodeError;
use cu29::prelude::*;
use std::path::Path;

/// Runs a stateless chunked ONNX policy (`[1, OBS] -> [1, H, ACT]`) inside the
/// Copper graph and feeds [`CuActionChunkTask`].
///
/// Input is a flat [`CuPolicyObservation<OBS>`] feature vector from an upstream
/// observation task; output is the raw [`CuPolicyActionChunk<H, ACT>`] carrying
/// the input's `Tov`:
///
/// - **No input payload**: [`CuPolicyStatus::Idle`], resetting the decimation
///   counter so the first usable observation after a gap always infers.
/// - **A non-finite input**, a failed inference, or a non-finite model output:
///   [`CuPolicyStatus::Fault`], latched across between-query cycles until the
///   next inference or `Idle`.
/// - **Inference cycle** (`cycle % decimation == 0`): [`CuPolicyStatus::Fresh`]
///   with the inferred `[H, ACT]` chunk.
/// - **Between-query cycle**: [`CuPolicyStatus::Held`] with zero values and no
///   inference, telling [`CuActionChunkTask`] to keep stepping its buffered
///   horizon while still checking every cycle's observation for faults.
///
/// When `max_observation_abs` is set, finite observation elements exceeding
/// `[-limit, limit]` are either clamped before inference
/// (`CuBoundPolicy::Clamp`) or faulted without running inference
/// (`CuBoundPolicy::Fault`). When `max_action_abs` is set, finite raw chunk
/// elements exceeding `[-limit, limit]` are either clamped
/// (`CuBoundPolicy::Clamp`) or faulted (`CuBoundPolicy::Fault`).
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuChunkPolicyTask<const OBS: usize, const H: usize, const ACT: usize> {
    params: CuChunkPolicyParams,
    #[reflect(ignore)]
    backend: CuPolicyBackend,
    cycle: u64,
    last_status: CuPolicyStatus,
}

impl<const OBS: usize, const H: usize, const ACT: usize> CuChunkPolicyTask<OBS, H, ACT> {
    /// Creates a chunked policy task from validated params, loading and
    /// optimizing the `[1, OBS] -> [1, H, ACT]` ONNX model.
    pub fn from_params(params: CuChunkPolicyParams) -> CuResult<Self> {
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
        let backend = CuPolicyBackend::load_chunk(
            Path::new(&params.model),
            OBS,
            H,
            ACT,
            crate::provenance::ModelChecks {
                pin: params.model_hash,
                limit: params.max_model_bytes,
                signature: params.model_signature.as_ref(),
                verification: params.model_verification,
                ml_dsa: params.ml_dsa_signature.as_ref(),
                signer_key_id: params.signer_key_id,
                trust_store: None,
            },
        )?;
        Ok(Self {
            params,
            backend,
            cycle: 0,
            last_status: CuPolicyStatus::Idle,
        })
    }

    /// Creates a chunked policy task verified against an independently provisioned
    /// [`repose_crypto::CuTrustStore`].
    pub fn from_params_with_trust_store(
        params: CuChunkPolicyParams,
        trust_store: &repose_crypto::CuTrustStore,
        now_unix_s: Option<u64>,
    ) -> CuResult<Self> {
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
        let backend = CuPolicyBackend::load_chunk(
            Path::new(&params.model),
            OBS,
            H,
            ACT,
            crate::provenance::ModelChecks {
                pin: params.model_hash,
                limit: params.max_model_bytes,
                signature: params.model_signature.as_ref(),
                verification: params.model_verification,
                ml_dsa: params.ml_dsa_signature.as_ref(),
                signer_key_id: params.signer_key_id,
                trust_store: Some((trust_store, now_unix_s)),
            },
        )?;
        Ok(Self {
            params,
            backend,
            cycle: 0,
            last_status: CuPolicyStatus::Idle,
        })
    }

    /// Creates a chunked policy task directly from a [`repose_crypto::CuVerifiedDeploymentBundle`].
    pub fn from_verified_bundle(
        mut params: CuChunkPolicyParams,
        bundle: &repose_crypto::CuVerifiedDeploymentBundle,
    ) -> CuResult<Self> {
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
        let (bytes, identity) = crate::provenance::read_model_from_bundle(
            bundle,
            &params.model,
            params.model_hash,
            params.model_verification,
            params.max_model_bytes,
        )?;
        if params.model.is_empty()
            && let Some(artifact) = bundle
                .manifest()
                .artifact_of_kind(repose_crypto::CuBundleArtifactKind::PolicyOnnx)
        {
            params.model = artifact.path.clone();
        }
        params.model_verification = crate::CuModelVerification::HashOnly;
        params.model_signature = None;
        params.ml_dsa_signature = None;
        params.validate()?;
        params.model_verification = identity.verification;
        params.signer_key_id = identity.signer_key_id;
        let backend = CuPolicyBackend::load_chunk_verified(bytes, identity, OBS, H, ACT)?;
        Ok(Self {
            params,
            backend,
            cycle: 0,
            last_status: CuPolicyStatus::Idle,
        })
    }

    /// Params this task runs with.
    pub fn params(&self) -> &CuChunkPolicyParams {
        &self.params
    }

    /// Verified file identity and exporter-declared metadata.
    pub fn model_metadata(&self) -> &crate::CuModelMetadata {
        &self.backend.metadata
    }
}

impl<const OBS: usize, const H: usize, const ACT: usize> Freezable
    for CuChunkPolicyTask<OBS, H, ACT>
{
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.backend.metadata.identity, encoder)?;
        Encode::encode(&self.cycle, encoder)?;
        Encode::encode(&self.last_status, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        let identity: crate::CuModelIdentity = Decode::decode(decoder)?;
        if !self.backend.metadata.identity.ct_matches(&identity) {
            return Err(DecodeError::Other(
                "repose-policy-rl: keyframe model identity or verification mismatch",
            ));
        }
        self.cycle = Decode::decode(decoder)?;
        self.last_status = Decode::decode(decoder)?;
        Ok(())
    }
}

impl<const OBS: usize, const H: usize, const ACT: usize> CuTask for CuChunkPolicyTask<OBS, H, ACT> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(CuPolicyObservation<OBS>);
    type Output<'m> = output_msg!(CuPolicyActionChunk<H, ACT>);

    fn new(cfg: Option<&ComponentConfig>, _res: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let params = cfg
            .map(ComponentConfig::deserialize_into::<CuChunkPolicyParams>)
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

        let Some(observation) = input.payload() else {
            self.last_status = CuPolicyStatus::Idle;
            self.cycle = 0;
            output.set_payload(CuPolicyActionChunk {
                model_identity: Some(self.backend.metadata.identity),
                ..Default::default()
            });
            return Ok(());
        };

        let mut obs_values = observation.values;
        let non_finite_input = obs_values.iter().any(|v| !v.is_finite());
        let mut input_bad = non_finite_input;
        if !non_finite_input && let Some(limit) = self.params.max_observation_abs {
            match self.params.observation_bound_policy {
                CuBoundPolicy::Clamp => {
                    for value in &mut obs_values {
                        *value = value.clamp(-limit, limit);
                    }
                }
                CuBoundPolicy::Fault => {
                    if obs_values.iter().any(|v| v.abs() > limit) {
                        input_bad = true;
                    }
                }
            }
        }
        let infer_now = self.cycle.is_multiple_of(u64::from(self.params.decimation));
        self.cycle = self.cycle.wrapping_add(1);

        let (values, status) = if infer_now {
            let mut fresh = [[0.0f32; ACT]; H];
            let mut failed = input_bad
                || self.backend.infer_chunk(&obs_values, &mut fresh).is_err()
                || fresh.iter().flatten().any(|v| !v.is_finite());
            if !failed && let Some(limit) = self.params.max_action_abs {
                match self.params.action_bound_policy {
                    CuBoundPolicy::Clamp => {
                        for value in fresh.iter_mut().flatten() {
                            *value = value.clamp(-limit, limit);
                        }
                    }
                    CuBoundPolicy::Fault => {
                        if fresh.iter().flatten().any(|v| v.abs() > limit) {
                            failed = true;
                        }
                    }
                }
            }
            if failed {
                ([[0.0; ACT]; H], CuPolicyStatus::Fault)
            } else {
                (fresh, CuPolicyStatus::Fresh)
            }
        } else if input_bad || self.last_status == CuPolicyStatus::Fault {
            ([[0.0; ACT]; H], CuPolicyStatus::Fault)
        } else {
            ([[0.0; ACT]; H], CuPolicyStatus::Held)
        };

        self.last_status = status;
        output.set_payload(CuPolicyActionChunk {
            model_identity: Some(self.backend.metadata.identity),
            values,
            status,
        });
        Ok(())
    }
}
