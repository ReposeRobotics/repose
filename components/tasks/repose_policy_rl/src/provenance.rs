//! Startup verification and fixed-size model identity.
use bincode::{Decode, Encode};
use cu29::prelude::*;
use ed25519_dalek::{Signature, VerifyingKey};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha384};
use std::fs::File;
use std::io::Read;
use std::path::Path;
use subtle::ConstantTimeEq;

/// SHA-384 over the exact ONNX file. Serialized as hex in manifests.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect)]
#[serde(transparent)]
pub struct CuModelHash(#[serde(with = "hex::serde")] pub [u8; 48]);

impl CuModelHash {
    /// Computes the digest for an in-memory model at startup.
    pub fn from_bytes(bytes: &[u8]) -> Self {
        Self(Sha384::digest(bytes).into())
    }

    pub(crate) fn matches(&self, other: &Self) -> bool {
        self.0.ct_eq(&other.0).into()
    }
}

/// Signature policy applied at startup. A recorded value means all required checks passed.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuModelVerification {
    /// Compute SHA-384 and check the pin if configured. No signature authentication.
    #[default]
    HashOnly,
    /// Require strict Ed25519 verification.
    Ed25519,
    /// Require both Ed25519 and ML-DSA-65 over the same file.
    HybridRequired,
}

impl CuModelVerification {
    pub(crate) fn validate(
        self,
        ed: Option<&CuModelSignature>,
        pq: Option<&CuModelSignature>,
    ) -> CuResult<()> {
        match (self, ed, pq) {
            (Self::HashOnly, None, None)
            | (Self::Ed25519, Some(_), None)
            | (Self::HybridRequired, Some(_), Some(_)) => Ok(()),
            _ => Err(CuError::from(
                "repose-policy-rl: missing or unexpected signature for model_verification",
            )),
        }
    }
}

/// Fixed-size identity carried in Copper payloads and replay keyframes.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
pub struct CuModelIdentity {
    pub sha384: CuModelHash,
    pub verification: CuModelVerification,
}

impl CuModelIdentity {
    pub(crate) fn matches(&self, other: &Self) -> bool {
        self.sha384.matches(&other.sha384) && self.verification == other.verification
    }
}

impl Default for CuModelHash {
    fn default() -> Self {
        Self([0; 48])
    }
}

/// ONNX header and custom metadata as declared by the exporter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CuModelMetadata {
    pub identity: CuModelIdentity,
    pub ir_version: i64,
    pub producer_name: String,
    pub producer_version: String,
    pub domain: String,
    pub model_version: i64,
    pub opsets: Vec<(String, i64)>,
    pub properties: Vec<(String, String)>,
}

/// Detached signature over the raw ONNX file and trusted verification key.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuModelSignature {
    /// Hex public key, 32 bytes for Ed25519 or 1952 for ML-DSA-65.
    pub public_key: String,
    /// Hex signature, 64 bytes for Ed25519 or 3309 for ML-DSA-65.
    pub signature: String,
}

impl CuModelSignature {
    fn verify_ml_dsa(&self, bytes: &[u8]) -> CuResult<()> {
        use ml_dsa::{EncodedSignature, EncodedVerifyingKey, MlDsa65, Verifier};
        let mut key = EncodedVerifyingKey::<MlDsa65>::default();
        let mut sig = EncodedSignature::<MlDsa65>::default();
        hex::decode_to_slice(&self.public_key, &mut key)
            .map_err(|_| CuError::from("invalid ML-DSA-65 public key hex"))?;
        hex::decode_to_slice(&self.signature, &mut sig)
            .map_err(|_| CuError::from("invalid ML-DSA-65 signature hex"))?;
        let signature = ml_dsa::Signature::<MlDsa65>::decode(&sig)
            .ok_or_else(|| CuError::from("invalid ML-DSA-65 signature encoding"))?;
        ml_dsa::VerifyingKey::<MlDsa65>::decode(&key)
            .verify(bytes, &signature)
            .map_err(|_| CuError::from("repose-policy-rl: ML-DSA-65 verification failed"))
    }

    fn verify(&self, bytes: &[u8]) -> CuResult<()> {
        let mut key = [0; 32];
        let mut sig = [0; 64];
        hex::decode_to_slice(&self.public_key, &mut key)
            .map_err(|_| CuError::from("invalid Ed25519 public key hex"))?;
        hex::decode_to_slice(&self.signature, &mut sig)
            .map_err(|_| CuError::from("invalid Ed25519 signature hex"))?;
        VerifyingKey::from_bytes(&key)
            .and_then(|key| key.verify_strict(bytes, &Signature::from_bytes(&sig)))
            .map_err(|_| CuError::from("repose-policy-rl: Ed25519 verification failed"))
    }
}

pub(crate) const fn default_max_model_bytes() -> u64 {
    256 * 1024 * 1024
}

pub(crate) fn validate_limit(limit: u64) -> CuResult<()> {
    if limit == 0 || limit >= isize::MAX as u64 {
        return Err(CuError::from("repose-policy-rl: invalid max_model_bytes"));
    }
    Ok(())
}

pub(crate) struct ModelChecks<'a> {
    pub verification: CuModelVerification,
    pub ml_dsa: Option<&'a CuModelSignature>,
    pub pin: Option<CuModelHash>,
    pub signature: Option<&'a CuModelSignature>,
    pub limit: u64,
}

impl ModelChecks<'_> {
    pub fn read(&self, path: &Path) -> CuResult<(Vec<u8>, CuModelIdentity)> {
        self.verification.validate(self.signature, self.ml_dsa)?;
        let io_error = |e| CuError::new_with_cause("repose-policy-rl: cannot read model file", e);
        let limit = self.limit;
        let check = |meta: std::fs::Metadata| {
            if !meta.is_file() || meta.len() > limit {
                return Err(CuError::from(
                    "repose-policy-rl: expected regular file within max_model_bytes",
                ));
            }
            Ok(())
        };
        // Reject named pipes before opening, then check the opened handle too.
        check(path.metadata().map_err(io_error)?)?;
        let file = File::open(path).map_err(io_error)?;
        check(file.metadata().map_err(io_error)?)?;
        let mut bytes = Vec::new();
        file.take(limit + 1)
            .read_to_end(&mut bytes)
            .map_err(io_error)?;
        if bytes.len() as u64 > limit {
            return Err(CuError::from("repose-policy-rl: exceeded max_model_bytes"));
        }
        let hash = CuModelHash::from_bytes(&bytes);
        if self.pin.is_some_and(|pin| !hash.matches(&pin)) {
            return Err(CuError::from(
                "repose-policy-rl: model file does not match model_hash",
            ));
        }
        if let Some(signature) = self.signature {
            signature.verify(&bytes)?;
        }
        if let Some(signature) = self.ml_dsa {
            signature.verify_ml_dsa(&bytes)?;
        }
        Ok((
            bytes,
            CuModelIdentity {
                sha384: hash,
                verification: self.verification,
            },
        ))
    }
}
