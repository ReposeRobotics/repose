//! Classical Ed25519 and post-quantum ML-DSA-65 (NIST FIPS 204) hybrid signatures and key material.

use crate::identity::CuKeyId;
use crate::identity::CuVerificationPolicy;
use cu29::prelude::*;
use ed25519_dalek::Signature as Ed25519Sig;
use ed25519_dalek::Signer as _;
use ed25519_dalek::SigningKey as Ed25519SigningKey;
use ed25519_dalek::VerifyingKey as Ed25519VerifyingKey;
use ml_dsa::EncodedSignature;
use ml_dsa::EncodedVerifyingKey;
use ml_dsa::Keypair as _;
use ml_dsa::MlDsa65;
use ml_dsa::Signature as MlDsaSignature;
use ml_dsa::Signer as _;
use ml_dsa::SigningKey as MlDsaSigningKey;
use ml_dsa::Verifier as _;
use ml_dsa::VerifyingKey as MlDsaVerifyingKey;
use serde::Deserialize;
use serde::Serialize;
use std::fs;
use std::path::Path;
use zeroize::Zeroize;
use zeroize::ZeroizeOnDrop;

/// Ed25519 public key byte length (RFC 8032).
pub const ED25519_PUBLIC_KEY_LEN: usize = 32;
/// Ed25519 signature byte length (RFC 8032).
pub const ED25519_SIGNATURE_LEN: usize = 64;
/// ML-DSA-65 public key byte length (NIST FIPS 204).
pub const ML_DSA_65_PUBLIC_KEY_LEN: usize = 1952;
/// ML-DSA-65 signature byte length (NIST FIPS 204).
pub const ML_DSA_65_SIGNATURE_LEN: usize = 3309;
/// Seed length in bytes for both Ed25519 and ML-DSA-65 signing keys.
pub const SIGNING_SEED_LEN: usize = 32;

const SIGNING_KEY_FILE_SCHEMA: &str = "repose.signing-key.v1";

/// Detached single-algorithm signature paired with its hex-encoded public key.
///
/// Used for standalone RON configurations when an external trust store is not
/// configured. For production deployments, prefer [`CuHybridSignature`] verified
/// against a root-signed [`crate::CuTrustStore`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuDetachedSignature {
    /// Hex public key: 32 bytes (64 hex chars) for Ed25519 or 1952 bytes (3904 hex chars) for ML-DSA-65.
    pub public_key: String,
    /// Hex signature: 64 bytes (128 hex chars) for Ed25519 or 3309 bytes (6618 hex chars) for ML-DSA-65.
    pub signature: String,
}

impl CuDetachedSignature {
    /// Verifies a strict Ed25519 signature over `bytes`.
    pub fn verify_ed25519(&self, bytes: &[u8]) -> CuResult<()> {
        verify_ed25519_hex(&self.public_key, &self.signature, bytes)
    }

    /// Verifies a NIST FIPS 204 ML-DSA-65 signature over `bytes`.
    pub fn verify_ml_dsa_65(&self, bytes: &[u8]) -> CuResult<()> {
        verify_ml_dsa_65_hex(&self.public_key, &self.signature, bytes)
    }
}

/// Public verifying key supporting classical Ed25519 and post-quantum ML-DSA-65.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuHybridVerifyingKey {
    /// Deterministic 128-bit fingerprint derived from the public key bytes.
    pub key_id: CuKeyId,
    /// Hex-encoded 32-byte Ed25519 public key.
    pub ed25519_public_key: String,
    /// Optional hex-encoded 1952-byte ML-DSA-65 public key (`Some` for all hybrid keys).
    #[serde(default)]
    pub ml_dsa_65_public_key: Option<String>,
}

impl CuHybridVerifyingKey {
    /// Builds a hybrid verifying key from raw Ed25519 and ML-DSA-65 public key bytes.
    pub fn from_raw_hybrid(
        ed25519_pub: &[u8; ED25519_PUBLIC_KEY_LEN],
        ml_dsa_65_pub: &[u8],
    ) -> CuResult<Self> {
        // Validate both public keys parse cleanly.
        let _ = Ed25519VerifyingKey::from_bytes(ed25519_pub)
            .map_err(|_| CuError::from("repose-crypto: invalid Ed25519 public key"))?;
        let enc = EncodedVerifyingKey::<MlDsa65>::try_from(ml_dsa_65_pub)
            .map_err(|_| CuError::from("repose-crypto: invalid ML-DSA-65 public key length"))?;
        let _ = MlDsaVerifyingKey::<MlDsa65>::decode(&enc);
        let key_id = CuKeyId::from_public_keys(ed25519_pub, Some(ml_dsa_65_pub));
        Ok(Self {
            key_id,
            ed25519_public_key: hex::encode(ed25519_pub),
            ml_dsa_65_public_key: Some(hex::encode(ml_dsa_65_pub)),
        })
    }

    /// Builds an Ed25519-only verifying key (cannot satisfy [`CuVerificationPolicy::HybridRequired`]).
    pub fn from_raw_ed25519(ed25519_pub: &[u8; ED25519_PUBLIC_KEY_LEN]) -> CuResult<Self> {
        let _ = Ed25519VerifyingKey::from_bytes(ed25519_pub)
            .map_err(|_| CuError::from("repose-crypto: invalid Ed25519 public key"))?;
        let key_id = CuKeyId::from_public_keys(ed25519_pub, None);
        Ok(Self {
            key_id,
            ed25519_public_key: hex::encode(ed25519_pub),
            ml_dsa_65_public_key: None,
        })
    }

    /// Returns `true` when this key carries both Ed25519 and ML-DSA-65 public material.
    pub const fn is_hybrid(&self) -> bool {
        self.ml_dsa_65_public_key.is_some()
    }

    /// Validates key encodings and confirms `key_id` matches the public key fingerprint.
    pub fn validate(&self) -> CuResult<()> {
        let ed_bytes = decode_fixed_hex::<ED25519_PUBLIC_KEY_LEN>(
            &self.ed25519_public_key,
            "repose-crypto: invalid Ed25519 public key hex",
        )?;
        let _ = Ed25519VerifyingKey::from_bytes(&ed_bytes)
            .map_err(|_| CuError::from("repose-crypto: invalid Ed25519 public key"))?;
        let expected_id = match &self.ml_dsa_65_public_key {
            Some(pq_hex) => {
                let mut pq_bytes = EncodedVerifyingKey::<MlDsa65>::default();
                hex::decode_to_slice(pq_hex.trim(), &mut pq_bytes).map_err(|_| {
                    CuError::from("repose-crypto: invalid ML-DSA-65 public key hex")
                })?;
                let _ = MlDsaVerifyingKey::<MlDsa65>::decode(&pq_bytes);
                CuKeyId::from_public_keys(&ed_bytes, Some(pq_bytes.as_slice()))
            }
            None => CuKeyId::from_public_keys(&ed_bytes, None),
        };
        if !self.key_id.ct_matches(&expected_id) {
            return Err(CuError::from(
                "repose-crypto: key_id does not match public key fingerprint",
            ));
        }
        Ok(())
    }

    /// Verifies `signature` over raw `bytes` under `policy`.
    ///
    /// Rejects mismatched `key_id`, missing required signatures, or unexpected
    /// signatures for weaker policies.
    pub fn verify_raw(
        &self,
        bytes: &[u8],
        signature: &CuHybridSignature,
        policy: CuVerificationPolicy,
    ) -> CuResult<()> {
        self.validate()?;
        if !self.key_id.ct_matches(&signature.key_id) {
            return Err(CuError::from(
                "repose-crypto: signature key_id does not match verifying key",
            ));
        }
        match policy {
            CuVerificationPolicy::HashOnly => {
                if signature.ed25519.is_some() || signature.ml_dsa_65.is_some() {
                    return Err(CuError::from(
                        "repose-crypto: unexpected signature for hash_only policy",
                    ));
                }
                Ok(())
            }
            CuVerificationPolicy::Ed25519 => {
                let ed_sig = signature.ed25519.as_deref().ok_or_else(|| {
                    CuError::from("repose-crypto: missing Ed25519 signature for ed25519 policy")
                })?;
                if signature.ml_dsa_65.is_some() {
                    return Err(CuError::from(
                        "repose-crypto: unexpected ML-DSA-65 signature for ed25519 policy",
                    ));
                }
                verify_ed25519_hex(&self.ed25519_public_key, ed_sig, bytes)
            }
            CuVerificationPolicy::HybridRequired => {
                let ed_sig = signature.ed25519.as_deref().ok_or_else(|| {
                    CuError::from(
                        "repose-crypto: missing Ed25519 signature for hybrid_required policy",
                    )
                })?;
                let pq_sig = signature.ml_dsa_65.as_deref().ok_or_else(|| {
                    CuError::from(
                        "repose-crypto: missing ML-DSA-65 signature for hybrid_required policy",
                    )
                })?;
                let pq_pub = self.ml_dsa_65_public_key.as_deref().ok_or_else(|| {
                    CuError::from(
                        "repose-crypto: verifying key lacks ML-DSA-65 material for hybrid_required",
                    )
                })?;
                verify_ed25519_hex(&self.ed25519_public_key, ed_sig, bytes)?;
                verify_ml_dsa_65_hex(pq_pub, pq_sig, bytes)
            }
        }
    }

    /// Verifies `signature` over domain-separated `domain || 0x00 || data`.
    pub fn verify_domain(
        &self,
        domain: &str,
        data: &[u8],
        signature: &CuHybridSignature,
        policy: CuVerificationPolicy,
    ) -> CuResult<()> {
        let framed = domain_frame(domain, data);
        self.verify_raw(&framed, signature, policy)
    }

    /// Loads a verifying key from a JSON file.
    pub fn load_json(path: &Path) -> CuResult<Self> {
        let bytes = crate::verification::read_bounded_regular_file(path, 64 * 1024)?;
        let key: Self = serde_json::from_slice(&bytes)
            .map_err(|e| CuError::new_with_cause("repose-crypto: invalid verifying key JSON", e))?;
        key.validate()?;
        Ok(key)
    }

    /// Writes the verifying key to a pretty-printed JSON file.
    pub fn save_json(&self, path: &Path) -> CuResult<()> {
        self.validate()?;
        let json = serde_json::to_string_pretty(self).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize verifying key", e)
        })?;
        fs::write(path, json)
            .map_err(|e| CuError::new_with_cause("repose-crypto: failed to write verifying key", e))
    }
}

/// Hybrid classical + post-quantum detached signature bundle.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuHybridSignature {
    /// Key identifier of the signer.
    pub key_id: CuKeyId,
    /// Hex-encoded 64-byte Ed25519 signature.
    #[serde(default)]
    pub ed25519: Option<String>,
    /// Hex-encoded 3309-byte ML-DSA-65 signature.
    #[serde(default)]
    pub ml_dsa_65: Option<String>,
}

/// Offline hybrid signing key holding Ed25519 and ML-DSA-65 seeds.
///
/// Private key material is zeroized on drop. Keep signing keys offline and
/// outside the robot runtime whenever practical.
#[derive(Zeroize, ZeroizeOnDrop)]
pub struct CuHybridSigningKey {
    ed25519_seed: [u8; SIGNING_SEED_LEN],
    ml_dsa_65_seed: [u8; SIGNING_SEED_LEN],
}

/// On-disk JSON representation of an offline [`CuHybridSigningKey`].
#[derive(Serialize, Deserialize, Zeroize, ZeroizeOnDrop)]
#[serde(deny_unknown_fields)]
struct SigningKeyFile {
    schema: String,
    #[zeroize(skip)]
    key_id: CuKeyId,
    ed25519_seed_hex: String,
    ml_dsa_65_seed_hex: String,
}

impl CuHybridSigningKey {
    /// Generates a fresh hybrid signing key using the OS cryptographic RNG.
    pub fn generate() -> CuResult<Self> {
        let mut ed_seed = [0u8; SIGNING_SEED_LEN];
        let mut pq_seed = [0u8; SIGNING_SEED_LEN];
        getrandom::fill(&mut ed_seed)
            .map_err(|_| CuError::from("repose-crypto: OS CSPRNG failed for Ed25519 keygen"))?;
        getrandom::fill(&mut pq_seed)
            .map_err(|_| CuError::from("repose-crypto: OS CSPRNG failed for ML-DSA-65 keygen"))?;
        Ok(Self {
            ed25519_seed: ed_seed,
            ml_dsa_65_seed: pq_seed,
        })
    }

    /// Deterministically constructs a hybrid signing key from two 32-byte seeds.
    pub const fn from_seeds(
        ed25519_seed: [u8; SIGNING_SEED_LEN],
        ml_dsa_65_seed: [u8; SIGNING_SEED_LEN],
    ) -> Self {
        Self {
            ed25519_seed,
            ml_dsa_65_seed,
        }
    }

    /// Derives the public [`CuHybridVerifyingKey`] for this signing key.
    pub fn verifying_key(&self) -> CuHybridVerifyingKey {
        let ed = Ed25519SigningKey::from_bytes(&self.ed25519_seed);
        let pq = MlDsaSigningKey::<MlDsa65>::from_seed(&self.ml_dsa_65_seed.into());
        let ed_pub = ed.verifying_key().to_bytes();
        let pq_pub = pq.verifying_key().encode();
        let key_id = CuKeyId::from_public_keys(&ed_pub, Some(pq_pub.as_slice()));
        CuHybridVerifyingKey {
            key_id,
            ed25519_public_key: hex::encode(ed_pub),
            ml_dsa_65_public_key: Some(hex::encode(pq_pub)),
        }
    }

    /// Returns the deterministic [`CuKeyId`] of this key.
    pub fn key_id(&self) -> CuKeyId {
        self.verifying_key().key_id
    }

    /// Signs raw `bytes` using the requested `policy` (`Ed25519` or `HybridRequired`).
    pub fn sign_raw(
        &self,
        bytes: &[u8],
        policy: CuVerificationPolicy,
    ) -> CuResult<CuHybridSignature> {
        let key_id = self.key_id();
        match policy {
            CuVerificationPolicy::HashOnly => Err(CuError::from(
                "repose-crypto: cannot sign under hash_only policy",
            )),
            CuVerificationPolicy::Ed25519 => {
                let ed_bytes = self.sign_raw_ed25519_bytes(bytes);
                Ok(CuHybridSignature {
                    key_id,
                    ed25519: Some(hex::encode(ed_bytes)),
                    ml_dsa_65: None,
                })
            }
            CuVerificationPolicy::HybridRequired => {
                let ed_bytes = self.sign_raw_ed25519_bytes(bytes);
                let pq_bytes = self.sign_raw_ml_dsa_65_bytes(bytes);
                Ok(CuHybridSignature {
                    key_id,
                    ed25519: Some(hex::encode(ed_bytes)),
                    ml_dsa_65: Some(hex::encode(pq_bytes)),
                })
            }
        }
    }

    /// Signs domain-separated `domain || 0x00 || data` under `policy`.
    pub fn sign_domain(
        &self,
        domain: &str,
        data: &[u8],
        policy: CuVerificationPolicy,
    ) -> CuResult<CuHybridSignature> {
        let framed = domain_frame(domain, data);
        self.sign_raw(&framed, policy)
    }

    /// Produces raw 64-byte deterministic Ed25519 signature bytes over `bytes`.
    pub fn sign_raw_ed25519_bytes(&self, bytes: &[u8]) -> [u8; ED25519_SIGNATURE_LEN] {
        let ed = Ed25519SigningKey::from_bytes(&self.ed25519_seed);
        ed.sign(bytes).to_bytes()
    }

    /// Produces raw 3309-byte deterministic ML-DSA-65 signature bytes over `bytes`.
    pub fn sign_raw_ml_dsa_65_bytes(&self, bytes: &[u8]) -> Vec<u8> {
        let pq = MlDsaSigningKey::<MlDsa65>::from_seed(&self.ml_dsa_65_seed.into());
        pq.sign(bytes).encode().to_vec()
    }

    /// Loads an offline signing key JSON file and verifies its derived `key_id`.
    pub fn load_json(path: &Path) -> CuResult<Self> {
        let bytes = crate::verification::read_bounded_regular_file(path, 64 * 1024)?;
        let file: SigningKeyFile = serde_json::from_slice(&bytes)
            .map_err(|e| CuError::new_with_cause("repose-crypto: invalid signing key JSON", e))?;
        if file.schema != SIGNING_KEY_FILE_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported signing key file schema",
            ));
        }
        let ed_seed = decode_fixed_hex::<SIGNING_SEED_LEN>(
            &file.ed25519_seed_hex,
            "repose-crypto: invalid Ed25519 seed hex",
        )?;
        let pq_seed = decode_fixed_hex::<SIGNING_SEED_LEN>(
            &file.ml_dsa_65_seed_hex,
            "repose-crypto: invalid ML-DSA-65 seed hex",
        )?;
        let key = Self::from_seeds(ed_seed, pq_seed);
        if !key.key_id().ct_matches(&file.key_id) {
            return Err(CuError::from(
                "repose-crypto: signing key file key_id mismatch",
            ));
        }
        Ok(key)
    }

    /// Saves the offline signing key to `path` (`0600` permissions on Unix).
    pub fn save_json(&self, path: &Path) -> CuResult<()> {
        let file = SigningKeyFile {
            schema: SIGNING_KEY_FILE_SCHEMA.to_string(),
            key_id: self.key_id(),
            ed25519_seed_hex: hex::encode(self.ed25519_seed),
            ml_dsa_65_seed_hex: hex::encode(self.ml_dsa_65_seed),
        };
        let mut json = serde_json::to_string_pretty(&file).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize signing key", e)
        })?;
        write_secret_file(path, json.as_bytes())?;
        json.zeroize();
        Ok(())
    }
}

#[cfg(unix)]
fn write_secret_file(path: &Path, bytes: &[u8]) -> CuResult<()> {
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    let mut file = fs::OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .mode(0o600)
        .open(path)
        .map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to create secret key file", e)
        })?;
    file.write_all(bytes)
        .map_err(|e| CuError::new_with_cause("repose-crypto: failed to write secret key file", e))
}

#[cfg(not(unix))]
fn write_secret_file(path: &Path, bytes: &[u8]) -> CuResult<()> {
    fs::write(path, bytes)
        .map_err(|e| CuError::new_with_cause("repose-crypto: failed to write secret key file", e))
}

/// Decodes a detached Ed25519 signature file containing either raw 64 bytes
/// (matching `openssl pkeyutl -sign`) or 128 ASCII hexadecimal characters.
pub fn decode_ed25519_signature_file(raw: &[u8]) -> CuResult<[u8; ED25519_SIGNATURE_LEN]> {
    if raw.len() == ED25519_SIGNATURE_LEN {
        let mut out = [0u8; ED25519_SIGNATURE_LEN];
        out.copy_from_slice(raw);
        return Ok(out);
    }
    let text = core::str::from_utf8(raw)
        .map_err(|_| CuError::from("repose-crypto: invalid Ed25519 signature file encoding"))?;
    decode_fixed_hex::<ED25519_SIGNATURE_LEN>(
        text,
        "repose-crypto: invalid Ed25519 signature file length or hex",
    )
}

/// Decodes a detached ML-DSA-65 signature file containing either raw 3309 bytes
/// (matching `openssl pkeyutl -sign`) or 6618 ASCII hexadecimal characters.
pub fn decode_ml_dsa_65_signature_file(raw: &[u8]) -> CuResult<Vec<u8>> {
    if raw.len() == ML_DSA_65_SIGNATURE_LEN {
        return Ok(raw.to_vec());
    }
    let text = core::str::from_utf8(raw)
        .map_err(|_| CuError::from("repose-crypto: invalid ML-DSA-65 signature file encoding"))?;
    let mut out = vec![0u8; ML_DSA_65_SIGNATURE_LEN];
    hex::decode_to_slice(text.trim(), &mut out).map_err(|_| {
        CuError::from("repose-crypto: invalid ML-DSA-65 signature file length or hex")
    })?;
    Ok(out)
}

/// Verifies a raw strict Ed25519 signature given hex public key and hex signature.
pub fn verify_ed25519_hex(public_key_hex: &str, signature_hex: &str, bytes: &[u8]) -> CuResult<()> {
    let key = decode_fixed_hex::<ED25519_PUBLIC_KEY_LEN>(
        public_key_hex,
        "repose-crypto: invalid Ed25519 public key hex",
    )?;
    let sig = decode_fixed_hex::<ED25519_SIGNATURE_LEN>(
        signature_hex,
        "repose-crypto: invalid Ed25519 signature hex",
    )?;
    Ed25519VerifyingKey::from_bytes(&key)
        .and_then(|vk| vk.verify_strict(bytes, &Ed25519Sig::from_bytes(&sig)))
        .map_err(|_| CuError::from("repose-crypto: Ed25519 signature verification failed"))
}

/// Verifies a raw ML-DSA-65 signature given hex public key and hex signature.
pub fn verify_ml_dsa_65_hex(
    public_key_hex: &str,
    signature_hex: &str,
    bytes: &[u8],
) -> CuResult<()> {
    let mut key = EncodedVerifyingKey::<MlDsa65>::default();
    let mut sig = EncodedSignature::<MlDsa65>::default();
    hex::decode_to_slice(public_key_hex.trim(), &mut key)
        .map_err(|_| CuError::from("repose-crypto: invalid ML-DSA-65 public key hex"))?;
    hex::decode_to_slice(signature_hex.trim(), &mut sig)
        .map_err(|_| CuError::from("repose-crypto: invalid ML-DSA-65 signature hex"))?;
    let signature = MlDsaSignature::<MlDsa65>::decode(&sig)
        .ok_or_else(|| CuError::from("repose-crypto: invalid ML-DSA-65 signature encoding"))?;
    MlDsaVerifyingKey::<MlDsa65>::decode(&key)
        .verify(bytes, &signature)
        .map_err(|_| CuError::from("repose-crypto: ML-DSA-65 signature verification failed"))
}

pub(crate) fn domain_frame(domain: &str, data: &[u8]) -> Vec<u8> {
    let mut framed = Vec::with_capacity(domain.len() + 1 + data.len());
    framed.extend_from_slice(domain.as_bytes());
    framed.push(0);
    framed.extend_from_slice(data);
    framed
}

fn decode_fixed_hex<const LEN: usize>(input: &str, err_msg: &'static str) -> CuResult<[u8; LEN]> {
    let mut out = [0u8; LEN];
    hex::decode_to_slice(input.trim(), &mut out).map_err(|_| CuError::from(err_msg))?;
    Ok(out)
}
