//! Fixed-size `no_std` cryptographic identity, verification policy, and key metadata types.

use crate::digest::CuSha384Digest;
use crate::digest::CuSha384Hasher;
use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use serde::Deserialize;
use serde::Serialize;
use subtle::ConstantTimeEq;

extern crate alloc;
use alloc::string::String;
use core::fmt;

/// Byte length of a key fingerprint identifier (16 bytes / 32 hex digits).
pub const KEY_ID_LEN: usize = 16;

const KEY_ID_HYBRID_DOMAIN: &[u8] = b"repose.key-id.hybrid.v1";
const KEY_ID_ED25519_DOMAIN: &[u8] = b"repose.key-id.ed25519.v1";

/// Deterministic 128-bit key identifier derived from a verifying key's SHA-384 fingerprint.
///
/// Serialized as 32 lowercase hexadecimal characters in JSON and RON, and as
/// raw 16 bytes in bincode.
#[derive(
    Default,
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    Encode,
    Decode,
    Serialize,
    Deserialize,
    Reflect,
)]
#[serde(transparent)]
pub struct CuKeyId(#[serde(with = "hex::serde")] pub [u8; KEY_ID_LEN]);

impl CuKeyId {
    /// All-zero key identifier sentinel.
    pub const ZERO: Self = Self([0; KEY_ID_LEN]);

    /// Derives a deterministic key ID from an Ed25519 public key and optional
    /// ML-DSA-65 public key.
    pub fn from_public_keys(ed25519_pub: &[u8], ml_dsa_65_pub: Option<&[u8]>) -> Self {
        let digest = match ml_dsa_65_pub {
            Some(pq) => {
                let mut h = CuSha384Hasher::with_domain(KEY_ID_HYBRID_DOMAIN);
                h.update_len_prefixed(ed25519_pub);
                h.update_len_prefixed(pq);
                h.finalize()
            }
            None => {
                let mut h = CuSha384Hasher::with_domain(KEY_ID_ED25519_DOMAIN);
                h.update_len_prefixed(ed25519_pub);
                h.finalize()
            }
        };
        let mut id = [0u8; KEY_ID_LEN];
        id.copy_from_slice(&digest.as_bytes()[..KEY_ID_LEN]);
        Self(id)
    }

    /// Parses a 32-character hexadecimal key identifier.
    pub fn from_hex(input: &str) -> CuResult<Self> {
        let mut out = [0u8; KEY_ID_LEN];
        hex::decode_to_slice(input.trim(), &mut out)
            .map_err(|_| CuError::from("repose-crypto: invalid key_id hex"))?;
        Ok(Self(out))
    }

    /// Encodes the key identifier as 32 lowercase hexadecimal characters.
    pub fn to_hex(&self) -> String {
        hex::encode(self.0)
    }

    /// Borrows the raw 16 identifier bytes.
    pub const fn as_bytes(&self) -> &[u8; KEY_ID_LEN] {
        &self.0
    }

    /// Constant-time comparison against another key identifier.
    pub fn ct_matches(&self, other: &Self) -> bool {
        self.0.ct_eq(&other.0).into()
    }
}

impl fmt::Display for CuKeyId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for byte in self.0 {
            write!(f, "{byte:02x}")?;
        }
        Ok(())
    }
}

/// Authorized role for a trusted public key inside a trust store.
///
/// Key separation ensures a compromise of a runtime audit or release key cannot
/// authorize deployment manifests or modify the trust store itself.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, Hash, Encode, Decode, Serialize, Deserialize, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuKeyRole {
    /// Offline root trust anchor authorizing trust-store updates, rotations, and revocations.
    Root,
    /// Signs robot deployment bundles, RON configurations, robot descriptions, calibration, and ONNX models.
    Deployment,
    /// Signs tamper-evident Copper log segments, checkpoints, replay keyframes, incident reports, and scorecards.
    Audit,
    /// Signs software release manifests and build provenance records.
    Release,
}

/// Verification policy enforced when authenticating an artifact or audit record.
///
/// Variants are ordered from weakest to strongest so anti-downgrade checks can
/// enforce `policy.satisfies_minimum(floor)`.
#[derive(
    Default,
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    Encode,
    Decode,
    Serialize,
    Deserialize,
    Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuVerificationPolicy {
    /// Compute SHA-384 integrity digest (and optional pin); no signature check.
    #[default]
    HashOnly,
    /// Require strict Ed25519 signature verification over the artifact.
    Ed25519,
    /// Require both Ed25519 and post-quantum ML-DSA-65 (NIST FIPS 204) signatures.
    HybridRequired,
}

impl CuVerificationPolicy {
    /// Returns `true` when `self` is at least as strong as `minimum`.
    pub const fn satisfies_minimum(self, minimum: Self) -> bool {
        self.rank() >= minimum.rank()
    }

    /// Returns a stable single-byte discriminant for canonical hashing.
    pub const fn tag(self) -> u8 {
        self.rank()
    }

    const fn rank(self) -> u8 {
        match self {
            Self::HashOnly => 0,
            Self::Ed25519 => 1,
            Self::HybridRequired => 2,
        }
    }
}

/// Fixed-size verified artifact identity carried in Copper payloads, keyframes,
/// log segment headers, and incident reports.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
pub struct CuArtifactIdentity {
    /// SHA-384 digest over the exact artifact bytes.
    pub sha384: CuSha384Digest,
    /// Verification policy that succeeded at startup.
    pub verification: CuVerificationPolicy,
    /// Trusted signer key identifier when verified against a trust store or named key.
    #[serde(default)]
    pub signer_key_id: Option<CuKeyId>,
}

impl CuArtifactIdentity {
    /// Creates an identity for an artifact verified with `policy`.
    pub const fn new(
        sha384: CuSha384Digest,
        verification: CuVerificationPolicy,
        signer_key_id: Option<CuKeyId>,
    ) -> Self {
        Self {
            sha384,
            verification,
            signer_key_id,
        }
    }

    /// Constant-time digest match plus exact verification policy and signer match.
    pub fn ct_matches(&self, other: &Self) -> bool {
        let signer_eq = match (self.signer_key_id, other.signer_key_id) {
            (Some(a), Some(b)) => a.ct_matches(&b),
            (None, None) => true,
            _ => false,
        };
        self.sha384.ct_matches(&other.sha384)
            && self.verification == other.verification
            && signer_eq
    }
}
