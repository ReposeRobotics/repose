//! Startup verification and fixed-size model identity backed by [`repose_crypto`].

use cu29::prelude::*;
use repose_crypto::CuBundleArtifactKind;
use repose_crypto::CuHybridSignature;
use repose_crypto::CuKeyId;
use repose_crypto::CuKeyRole;
use repose_crypto::CuTrustStore;
use repose_crypto::CuVerifiedDeploymentBundle;
use repose_crypto::DEFAULT_MAX_ARTIFACT_BYTES;
use repose_crypto::read_bounded_regular_file;
use repose_crypto::validate_byte_limit;
use std::path::Path;

/// SHA-384 over the exact ONNX file. Serialized as 96 hex digits in manifests.
pub use repose_crypto::CuSha384Digest as CuModelHash;

/// Signature policy applied at startup. A recorded value means all required checks passed.
pub use repose_crypto::CuVerificationPolicy as CuModelVerification;

/// Fixed-size identity carried in Copper payloads and replay keyframes.
pub use repose_crypto::CuArtifactIdentity as CuModelIdentity;

/// Detached signature over the raw ONNX file and verification key.
pub use repose_crypto::CuDetachedSignature as CuModelSignature;

/// ONNX header and custom metadata as declared by the exporter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CuModelMetadata {
    /// Verified digest, verification policy, and optional trusted signer key ID.
    pub identity: CuModelIdentity,
    /// ONNX intermediate representation version.
    pub ir_version: i64,
    /// Exporter producer name.
    pub producer_name: String,
    /// Exporter producer version.
    pub producer_version: String,
    /// Model domain string.
    pub domain: String,
    /// Model version integer.
    pub model_version: i64,
    /// Imported `(domain, version)` opset list.
    pub opsets: Vec<(String, i64)>,
    /// Custom `(key, value)` exporter metadata properties.
    pub properties: Vec<(String, String)>,
}

pub(crate) const fn default_max_model_bytes() -> u64 {
    DEFAULT_MAX_ARTIFACT_BYTES
}

pub(crate) fn validate_limit(limit: u64) -> CuResult<()> {
    validate_byte_limit(limit)
        .map_err(|_| CuError::from("repose-policy-rl: invalid max_model_bytes"))
}

pub(crate) fn validate_verification_inputs(
    verification: CuModelVerification,
    ed: Option<&CuModelSignature>,
    pq: Option<&CuModelSignature>,
) -> CuResult<()> {
    match (verification, ed, pq) {
        (CuModelVerification::HashOnly, None, None)
        | (CuModelVerification::Ed25519, Some(_), None)
        | (CuModelVerification::HybridRequired, Some(_), Some(_)) => Ok(()),
        _ => Err(CuError::from(
            "repose-policy-rl: missing or unexpected signature for model_verification",
        )),
    }
}

pub(crate) struct ModelChecks<'a> {
    pub verification: CuModelVerification,
    pub ml_dsa: Option<&'a CuModelSignature>,
    pub pin: Option<CuModelHash>,
    pub signature: Option<&'a CuModelSignature>,
    pub signer_key_id: Option<CuKeyId>,
    pub trust_store: Option<(&'a CuTrustStore, Option<u64>)>,
    pub limit: u64,
}

impl ModelChecks<'_> {
    pub fn read(&self, path: &Path) -> CuResult<(Vec<u8>, CuModelIdentity)> {
        validate_verification_inputs(self.verification, self.signature, self.ml_dsa)?;
        let bytes = read_bounded_regular_file(path, self.limit)?;
        let hash = CuModelHash::from_bytes(&bytes);
        if self.pin.is_some_and(|pin| !hash.ct_matches(&pin)) {
            return Err(CuError::from(
                "repose-policy-rl: model file does not match model_hash",
            ));
        }

        let signer_key_id = if let Some((trust_store, now_unix_s)) = self.trust_store {
            trust_store.validate()?;
            trust_store.enforce_policy(self.verification)?;
            match self.verification {
                CuModelVerification::HashOnly => None,
                CuModelVerification::Ed25519 | CuModelVerification::HybridRequired => {
                    let key_id = self.resolve_trusted_key_id()?;
                    let trusted =
                        trust_store.lookup_active_key(key_id, CuKeyRole::Deployment, now_unix_s)?;

                    if let Some(ed) = self.signature
                        && !ed.public_key.is_empty()
                        && ed.public_key.trim().to_ascii_lowercase()
                            != trusted.key.ed25519_public_key
                    {
                        return Err(CuError::from(
                            "repose-policy-rl: inline Ed25519 public_key does not match trust store key",
                        ));
                    }
                    if let Some(pq) = self.ml_dsa
                        && !pq.public_key.is_empty()
                        && trusted.key.ml_dsa_65_public_key.as_deref()
                            != Some(pq.public_key.trim().to_ascii_lowercase().as_str())
                    {
                        return Err(CuError::from(
                            "repose-policy-rl: inline ML-DSA-65 public_key does not match trust store key",
                        ));
                    }

                    let hybrid_sig = CuHybridSignature {
                        key_id: trusted.key.key_id,
                        ed25519: self.signature.map(|s| s.signature.clone()),
                        ml_dsa_65: self.ml_dsa.map(|s| s.signature.clone()),
                    };
                    trusted
                        .key
                        .verify_raw(&bytes, &hybrid_sig, self.verification)?;
                    Some(trusted.key.key_id)
                }
            }
        } else {
            if let Some(signature) = self.signature {
                signature.verify_ed25519(&bytes)?;
            }
            if let Some(signature) = self.ml_dsa {
                signature.verify_ml_dsa_65(&bytes)?;
            }
            self.signer_key_id
        };

        Ok((
            bytes,
            CuModelIdentity::new(hash, self.verification, signer_key_id),
        ))
    }

    fn resolve_trusted_key_id(&self) -> CuResult<CuKeyId> {
        if let Some(id) = self.signer_key_id {
            return Ok(id);
        }
        // Derive key_id from the provided public key(s) so trust-store lookup still
        // enforces membership, role, revocation, and validity window.
        let ed = self
            .signature
            .ok_or_else(|| CuError::from("repose-policy-rl: missing Ed25519 signature"))?;
        let ed_bytes = decode_hex_vec(&ed.public_key, "invalid Ed25519 public key hex")?;
        let pq_bytes = match self.ml_dsa {
            Some(pq) => Some(decode_hex_vec(
                &pq.public_key,
                "invalid ML-DSA-65 public key hex",
            )?),
            None => None,
        };
        Ok(CuKeyId::from_public_keys(&ed_bytes, pq_bytes.as_deref()))
    }
}

pub(crate) fn read_model_from_bundle(
    bundle: &CuVerifiedDeploymentBundle,
    declared_model_path: &str,
    pin: Option<CuModelHash>,
    min_verification: CuModelVerification,
    limit: u64,
) -> CuResult<(Vec<u8>, CuModelIdentity)> {
    validate_limit(limit)?;
    let artifact = bundle
        .manifest()
        .artifact_of_kind(CuBundleArtifactKind::PolicyOnnx)
        .ok_or_else(|| {
            CuError::from(
                "repose-policy-rl: verified deployment bundle has no policy_onnx artifact",
            )
        })?;
    if !declared_model_path.is_empty() && declared_model_path != artifact.path {
        return Err(CuError::from(
            "repose-policy-rl: configured model path does not match deployment bundle policy_onnx",
        ));
    }
    if artifact.size_bytes > limit {
        return Err(CuError::from(
            "repose-policy-rl: bundle policy_onnx exceeds max_model_bytes",
        ));
    }
    if !bundle
        .manifest()
        .verification_policy
        .satisfies_minimum(min_verification)
    {
        return Err(CuError::from(
            "repose-policy-rl: deployment bundle verification policy is weaker than model_verification",
        ));
    }
    let bytes = bundle.read_verified_artifact(CuBundleArtifactKind::PolicyOnnx)?;
    let identity = bundle.policy_identity().ok_or_else(|| {
        CuError::from("repose-policy-rl: deployment bundle missing policy identity")
    })?;
    if pin.is_some_and(|expected| !identity.sha384.ct_matches(&expected)) {
        return Err(CuError::from(
            "repose-policy-rl: bundle policy_onnx does not match configured model_hash",
        ));
    }
    Ok((bytes, identity))
}

fn decode_hex_vec(input: &str, err_msg: &'static str) -> CuResult<Vec<u8>> {
    let s = input.trim();
    if s.is_empty() || !s.len().is_multiple_of(2) {
        return Err(CuError::from(err_msg));
    }
    let mut out = Vec::with_capacity(s.len() / 2);
    let bytes = s.as_bytes();
    let (pairs, _) = bytes.as_chunks::<2>();
    for pair in pairs {
        let hi = from_hex_nibble(pair[0]).ok_or_else(|| CuError::from(err_msg))?;
        let lo = from_hex_nibble(pair[1]).ok_or_else(|| CuError::from(err_msg))?;
        out.push((hi << 4) | lo);
    }
    Ok(out)
}

const fn from_hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}
