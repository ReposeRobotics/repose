//! Bounded regular-file I/O, signed JSON envelopes, tamper-evident Copper log archives,
//! external log checkpoints, signed replay keyframes, and release provenance manifests.

use crate::digest::CuSha384Digest;
use crate::digest::CuSha384Hasher;
use crate::hash_chain::CuKeyframeSeal;
use crate::hash_chain::CuLogChainHead;
use crate::hash_chain::CuLogHashChain;
use crate::hash_chain::CuLogSegmentHeader;
use crate::identity::CuKeyRole;
use crate::identity::CuVerificationPolicy;
use crate::signature::CuHybridSignature;
use crate::signature::CuHybridSigningKey;
use crate::trust_store::CuTrustStore;
use cu29::prelude::*;
use serde::Deserialize;
use serde::Serialize;
use serde::de::DeserializeOwned;
use std::fs;
use std::fs::File;
use std::io::Read;
use std::path::Path;

/// Default maximum regular file read size (256 MiB).
pub const DEFAULT_MAX_ARTIFACT_BYTES: u64 = 256 * 1024 * 1024;
/// Schema tag for [`CuSignedEnvelope`].
pub const SIGNED_ENVELOPE_SCHEMA: &str = "repose.signed-envelope.v1";
/// Domain tag for signed [`CuLogSegmentRecord`] entries.
pub const LOG_SEGMENT_SIGNATURE_DOMAIN: &str = "repose.log-segment.v1";
/// Schema and domain tag for externally retained [`CuLogCheckpoint`]s.
pub const LOG_CHECKPOINT_SCHEMA: &str = "repose.log-checkpoint.v1";
/// Domain tag for [`CuSignedKeyframe`] signatures.
pub const KEYFRAME_SIGNATURE_DOMAIN: &str = "repose.keyframe-seal.v1";
/// Schema tag for [`CuLogArchive`] files.
pub const LOG_ARCHIVE_SCHEMA: &str = "repose.log-archive.v1";
/// Schema and domain tag for [`CuReleaseManifest`] software release provenance.
pub const RELEASE_MANIFEST_SCHEMA: &str = "repose.release-manifest.v1";

/// Validates that a file-size limit is nonzero and safely representable.
pub fn validate_byte_limit(limit: u64) -> CuResult<()> {
    if limit == 0 || limit >= isize::MAX as u64 {
        return Err(CuError::from("repose-crypto: invalid max byte limit"));
    }
    Ok(())
}

/// Reads a regular file up to `limit` bytes, rejecting FIFOs, directories, devices,
/// and files that grow past `limit` while being read.
pub fn read_bounded_regular_file(path: &Path, limit: u64) -> CuResult<Vec<u8>> {
    validate_byte_limit(limit)?;
    let io_error = |e| CuError::new_with_cause("repose-crypto: cannot read regular file", e);
    let check_meta = |meta: fs::Metadata| {
        if !meta.is_file() || meta.len() > limit {
            return Err(CuError::from(
                "repose-crypto: expected regular file within byte limit",
            ));
        }
        Ok(())
    };
    check_meta(path.metadata().map_err(io_error)?)?;
    read_handle_bounded(path, limit, check_meta)
}

/// Like [`read_bounded_regular_file`], additionally rejecting symbolic links.
pub fn read_bounded_regular_file_no_symlink(path: &Path, limit: u64) -> CuResult<Vec<u8>> {
    validate_byte_limit(limit)?;
    let io_error = |e| CuError::new_with_cause("repose-crypto: cannot read regular file", e);
    let sym_meta = fs::symlink_metadata(path).map_err(io_error)?;
    if sym_meta.file_type().is_symlink() {
        return Err(CuError::from("repose-crypto: symbolic links are rejected"));
    }
    if !sym_meta.is_file() || sym_meta.len() > limit {
        return Err(CuError::from(
            "repose-crypto: expected regular file within byte limit",
        ));
    }
    read_handle_bounded(path, limit, |meta| {
        if !meta.is_file() || meta.len() > limit {
            return Err(CuError::from(
                "repose-crypto: expected regular file within byte limit",
            ));
        }
        Ok(())
    })
}

fn read_handle_bounded(
    path: &Path,
    limit: u64,
    check_meta: impl Fn(fs::Metadata) -> CuResult<()>,
) -> CuResult<Vec<u8>> {
    let io_error = |e| CuError::new_with_cause("repose-crypto: cannot read regular file", e);
    let file = File::open(path).map_err(io_error)?;
    check_meta(file.metadata().map_err(io_error)?)?;
    let mut bytes = Vec::new();
    file.take(limit + 1)
        .read_to_end(&mut bytes)
        .map_err(io_error)?;
    if bytes.len() as u64 > limit {
        return Err(CuError::from("repose-crypto: file exceeded byte limit"));
    }
    Ok(bytes)
}

/// Generic domain-separated hybrid-signed JSON envelope for audit artifacts,
/// incident reports, checkpoint scorecards, and release manifests.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CuSignedEnvelope<T> {
    /// Envelope schema tag (`repose.signed-envelope.v1`).
    pub schema: String,
    /// Domain tag binding the signature to one payload kind (prevents cross-type replay).
    pub domain: String,
    /// SHA-384 digest over the canonical compact JSON bytes of `payload`.
    pub payload_sha384: CuSha384Digest,
    /// Verification policy applied when signing `payload`.
    pub verification_policy: CuVerificationPolicy,
    /// Hybrid signature over `domain || 0x00 || payload_sha384.as_bytes()`.
    pub signature: CuHybridSignature,
    /// Authenticated payload.
    pub payload: T,
}

impl<T: Serialize + DeserializeOwned> CuSignedEnvelope<T> {
    /// Signs `payload` under `domain` and `policy` using `signing_key`.
    pub fn sign(
        domain: impl Into<String>,
        payload: T,
        signing_key: &CuHybridSigningKey,
        policy: CuVerificationPolicy,
    ) -> CuResult<Self> {
        let domain = domain.into();
        if domain.trim().is_empty() {
            return Err(CuError::from(
                "repose-crypto: signed envelope domain must not be empty",
            ));
        }
        let canonical = serde_json::to_vec(&payload).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize envelope payload", e)
        })?;
        let payload_sha384 = CuSha384Digest::from_bytes(&canonical);
        let signature = signing_key.sign_domain(&domain, payload_sha384.as_bytes(), policy)?;
        Ok(Self {
            schema: SIGNED_ENVELOPE_SCHEMA.to_string(),
            domain,
            payload_sha384,
            verification_policy: policy,
            signature,
            payload,
        })
    }

    /// Verifies the envelope against `trust_store`, enforcing `expected_domain`,
    /// `required_role`, key validity window, anti-downgrade floor, payload digest,
    /// and hybrid signature validity.
    pub fn verify(
        &self,
        expected_domain: &str,
        required_role: CuKeyRole,
        trust_store: &CuTrustStore,
        minimum_policy: CuVerificationPolicy,
        now_unix_s: Option<u64>,
    ) -> CuResult<&T> {
        trust_store.validate()?;
        if self.schema != SIGNED_ENVELOPE_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported signed envelope schema",
            ));
        }
        if self.domain != expected_domain {
            return Err(CuError::from(
                "repose-crypto: signed envelope domain mismatch",
            ));
        }
        let floor = trust_store.minimum_verification.max(minimum_policy);
        if !self.verification_policy.satisfies_minimum(floor) {
            return Err(CuError::from(
                "repose-crypto: signed envelope violates anti-downgrade policy",
            ));
        }
        let canonical = serde_json::to_vec(&self.payload).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to encode envelope payload", e)
        })?;
        let recomputed = CuSha384Digest::from_bytes(&canonical);
        if !recomputed.ct_matches(&self.payload_sha384) {
            return Err(CuError::from(
                "repose-crypto: signed envelope payload SHA-384 mismatch",
            ));
        }
        let trusted =
            trust_store.lookup_active_key(self.signature.key_id, required_role, now_unix_s)?;
        trusted.key.verify_domain(
            expected_domain,
            self.payload_sha384.as_bytes(),
            &self.signature,
            self.verification_policy,
        )?;
        Ok(&self.payload)
    }

    /// Serializes the signed envelope as pretty-printed JSON.
    pub fn to_json_pretty(&self) -> CuResult<String> {
        serde_json::to_string_pretty(self).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize signed envelope", e)
        })
    }

    /// Parses a signed envelope from JSON text.
    pub fn from_json_str(json: &str) -> CuResult<Self> {
        serde_json::from_str(json).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to parse signed envelope JSON", e)
        })
    }
}

/// Signed record for one segment in a tamper-evident Copper black-box log chain.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuLogSegmentRecord {
    /// Fixed-size segment linkage and provenance header.
    pub header: CuLogSegmentHeader,
    /// Canonical SHA-384 chain digest (`header.chain_digest()`).
    pub chain_digest: CuSha384Digest,
    /// Verification policy used to sign `chain_digest`.
    pub verification_policy: CuVerificationPolicy,
    /// Hybrid signature from a [`CuKeyRole::Audit`] key over `chain_digest`.
    pub signature: CuHybridSignature,
}

impl CuLogSegmentRecord {
    /// Signs `header` using an audit signing key and returns the committed record.
    pub fn sign(
        header: CuLogSegmentHeader,
        audit_key: &CuHybridSigningKey,
        policy: CuVerificationPolicy,
    ) -> CuResult<Self> {
        header.validate()?;
        let chain_digest = header.chain_digest();
        let signature = audit_key.sign_domain(
            LOG_SEGMENT_SIGNATURE_DOMAIN,
            chain_digest.as_bytes(),
            policy,
        )?;
        Ok(Self {
            header,
            chain_digest,
            verification_policy: policy,
            signature,
        })
    }

    /// Verifies the header invariants, recomputed chain digest, and audit signature.
    pub fn verify(
        &self,
        trust_store: &CuTrustStore,
        minimum_policy: CuVerificationPolicy,
        now_unix_s: Option<u64>,
    ) -> CuResult<()> {
        self.header.validate()?;
        let floor = trust_store.minimum_verification.max(minimum_policy);
        if !self.verification_policy.satisfies_minimum(floor) {
            return Err(CuError::from(
                "repose-crypto: log segment violates anti-downgrade verification policy",
            ));
        }
        let expected = self.header.chain_digest();
        if !expected.ct_matches(&self.chain_digest) {
            return Err(CuError::from(
                "repose-crypto: log segment chain_digest mismatch",
            ));
        }
        let trusted =
            trust_store.lookup_active_key(self.signature.key_id, CuKeyRole::Audit, now_unix_s)?;
        trusted.key.verify_domain(
            LOG_SEGMENT_SIGNATURE_DOMAIN,
            self.chain_digest.as_bytes(),
            &self.signature,
            self.verification_policy,
        )
    }
}

/// Externally retained periodic log checkpoint detecting truncation or full-history replacement.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuLogCheckpoint {
    /// Schema tag (`repose.log-checkpoint.v1`).
    pub schema: String,
    /// Monotonic checkpoint identifier (`>= 1`).
    pub checkpoint_id: u64,
    /// Chain head (`sequence` + `tip_digest`) witnessed at checkpoint time.
    pub head: CuLogChainHead,
    /// Wall-clock Unix timestamp (seconds) when checkpoint was sealed.
    pub recorded_at_unix_s: u64,
    /// SHA-384 digest of the active deployment `manifest.json` (`ZERO` if standalone).
    pub bundle_digest: CuSha384Digest,
    /// Verification policy applied to the checkpoint signature.
    pub verification_policy: CuVerificationPolicy,
    /// Hybrid signature from a [`CuKeyRole::Audit`] key.
    pub signature: CuHybridSignature,
}

impl CuLogCheckpoint {
    /// Seals a periodic checkpoint over `head` with `audit_key`.
    pub fn sign(
        checkpoint_id: u64,
        head: CuLogChainHead,
        recorded_at_unix_s: u64,
        bundle_digest: CuSha384Digest,
        audit_key: &CuHybridSigningKey,
        policy: CuVerificationPolicy,
    ) -> CuResult<Self> {
        if checkpoint_id == 0 || head.sequence == 0 {
            return Err(CuError::from(
                "repose-crypto: checkpoint_id and chain head sequence must be >= 1",
            ));
        }
        let digest =
            checkpoint_signing_digest(checkpoint_id, head, recorded_at_unix_s, bundle_digest);
        let signature = audit_key.sign_domain(LOG_CHECKPOINT_SCHEMA, digest.as_bytes(), policy)?;
        Ok(Self {
            schema: LOG_CHECKPOINT_SCHEMA.to_string(),
            checkpoint_id,
            head,
            recorded_at_unix_s,
            bundle_digest,
            verification_policy: policy,
            signature,
        })
    }

    /// Verifies the checkpoint signature and schema against `trust_store`.
    pub fn verify(
        &self,
        trust_store: &CuTrustStore,
        minimum_policy: CuVerificationPolicy,
        now_unix_s: Option<u64>,
    ) -> CuResult<()> {
        if self.schema != LOG_CHECKPOINT_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported log checkpoint schema",
            ));
        }
        if self.checkpoint_id == 0 || self.head.sequence == 0 {
            return Err(CuError::from(
                "repose-crypto: checkpoint_id and head sequence must be >= 1",
            ));
        }
        let floor = trust_store.minimum_verification.max(minimum_policy);
        if !self.verification_policy.satisfies_minimum(floor) {
            return Err(CuError::from(
                "repose-crypto: log checkpoint violates anti-downgrade policy",
            ));
        }
        let digest = checkpoint_signing_digest(
            self.checkpoint_id,
            self.head,
            self.recorded_at_unix_s,
            self.bundle_digest,
        );
        let trusted =
            trust_store.lookup_active_key(self.signature.key_id, CuKeyRole::Audit, now_unix_s)?;
        trusted.key.verify_domain(
            LOG_CHECKPOINT_SCHEMA,
            digest.as_bytes(),
            &self.signature,
            self.verification_policy,
        )
    }
}

fn checkpoint_signing_digest(
    checkpoint_id: u64,
    head: CuLogChainHead,
    recorded_at_unix_s: u64,
    bundle_digest: CuSha384Digest,
) -> CuSha384Digest {
    let mut h = CuSha384Hasher::with_domain(LOG_CHECKPOINT_SCHEMA.as_bytes());
    h.update_u64(checkpoint_id);
    h.update_u64(head.sequence);
    h.update(head.tip_digest.as_bytes());
    h.update_u64(recorded_at_unix_s);
    h.update(bundle_digest.as_bytes());
    h.finalize()
}

/// Authenticated replay keyframe binding raw frozen bytes to a signed [`CuKeyframeSeal`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuSignedKeyframe {
    /// Keyframe provenance and chain-head seal.
    pub seal: CuKeyframeSeal,
    /// Verification policy applied to the keyframe signature.
    pub verification_policy: CuVerificationPolicy,
    /// Hybrid signature from a [`CuKeyRole::Audit`] key over `seal.seal_digest()`.
    pub signature: CuHybridSignature,
}

impl CuSignedKeyframe {
    /// Signs a keyframe seal with `audit_key`.
    pub fn sign(
        seal: CuKeyframeSeal,
        audit_key: &CuHybridSigningKey,
        policy: CuVerificationPolicy,
    ) -> CuResult<Self> {
        let digest = seal.seal_digest();
        let signature =
            audit_key.sign_domain(KEYFRAME_SIGNATURE_DOMAIN, digest.as_bytes(), policy)?;
        Ok(Self {
            seal,
            verification_policy: policy,
            signature,
        })
    }

    /// Verifies both the audit signature and that `raw_keyframe_bytes` matches `seal.keyframe_digest`.
    pub fn verify_bytes(
        &self,
        raw_keyframe_bytes: &[u8],
        trust_store: &CuTrustStore,
        minimum_policy: CuVerificationPolicy,
        now_unix_s: Option<u64>,
    ) -> CuResult<()> {
        let floor = trust_store.minimum_verification.max(minimum_policy);
        if !self.verification_policy.satisfies_minimum(floor) {
            return Err(CuError::from(
                "repose-crypto: signed keyframe violates anti-downgrade policy",
            ));
        }
        let actual = CuSha384Digest::from_bytes(raw_keyframe_bytes);
        if !actual.ct_matches(&self.seal.keyframe_digest) {
            return Err(CuError::from(
                "repose-crypto: replay keyframe bytes do not match signed seal",
            ));
        }
        let digest = self.seal.seal_digest();
        let trusted =
            trust_store.lookup_active_key(self.signature.key_id, CuKeyRole::Audit, now_unix_s)?;
        trusted.key.verify_domain(
            KEYFRAME_SIGNATURE_DOMAIN,
            digest.as_bytes(),
            &self.signature,
            self.verification_policy,
        )
    }
}

/// Complete tamper-evident Copper black-box log archive manifest.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuLogArchive {
    /// Schema tag (`repose.log-archive.v1`).
    pub schema: String,
    /// Ordered sequence of signed log segment records (`sequence = 1..=N`).
    pub segments: Vec<CuLogSegmentRecord>,
    /// Signed keyframes captured during this archive, if any.
    #[serde(default)]
    pub keyframes: Vec<CuSignedKeyframe>,
}

impl CuLogArchive {
    /// Creates an empty log archive.
    pub fn new() -> Self {
        Self {
            schema: LOG_ARCHIVE_SCHEMA.to_string(),
            segments: Vec::new(),
            keyframes: Vec::new(),
        }
    }

    /// Verifies every segment's chain linkage, monotonic cycle/time ranges, and
    /// audit signatures, plus optional externally retained checkpoints (detecting
    /// truncation or whole-history replacement).
    ///
    /// Returns the verified final [`CuLogChainHead`].
    pub fn verify(
        &self,
        trust_store: &CuTrustStore,
        minimum_policy: CuVerificationPolicy,
        external_checkpoints: &[CuLogCheckpoint],
        now_unix_s: Option<u64>,
    ) -> CuResult<CuLogChainHead> {
        trust_store.validate()?;
        if self.schema != LOG_ARCHIVE_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported log archive schema",
            ));
        }
        let mut chain = CuLogHashChain::new();
        for seg in &self.segments {
            seg.verify(trust_store, minimum_policy, now_unix_s)?;
            let expected = chain.append(&seg.header)?;
            if !expected.ct_matches(&seg.chain_digest) {
                return Err(CuError::from(
                    "repose-crypto: log archive chain linkage mismatch",
                ));
            }
        }

        // Cross-check every externally retained checkpoint against the verified archive.
        for cp in external_checkpoints {
            cp.verify(trust_store, minimum_policy, now_unix_s)?;
            let idx = usize::try_from(cp.head.sequence)
                .ok()
                .and_then(|s| s.checked_sub(1))
                .ok_or_else(|| CuError::from("repose-crypto: checkpoint sequence out of range"))?;
            let matched = self.segments.get(idx).ok_or_else(|| {
                CuError::from(
                    "repose-crypto: log archive truncated before externally retained checkpoint",
                )
            })?;
            if !matched.chain_digest.ct_matches(&cp.head.tip_digest) {
                return Err(CuError::from(
                    "repose-crypto: log archive history diverges from externally retained checkpoint",
                ));
            }
            if !cp.bundle_digest.is_zero()
                && !matched.header.bundle_digest.ct_matches(&cp.bundle_digest)
            {
                return Err(CuError::from(
                    "repose-crypto: log checkpoint bundle_digest disagrees with archive segment",
                ));
            }
        }

        // Verify every embedded keyframe seal's signature and chain-head consistency.
        for kf in &self.keyframes {
            let floor = trust_store.minimum_verification.max(minimum_policy);
            if !kf.verification_policy.satisfies_minimum(floor) {
                return Err(CuError::from(
                    "repose-crypto: archive keyframe violates anti-downgrade policy",
                ));
            }
            let trusted =
                trust_store.lookup_active_key(kf.signature.key_id, CuKeyRole::Audit, now_unix_s)?;
            trusted.key.verify_domain(
                KEYFRAME_SIGNATURE_DOMAIN,
                kf.seal.seal_digest().as_bytes(),
                &kf.signature,
                kf.verification_policy,
            )?;
            if kf.seal.chain_head.sequence > 0 {
                let idx = usize::try_from(kf.seal.chain_head.sequence - 1)
                    .map_err(|_| CuError::from("repose-crypto: keyframe chain sequence invalid"))?;
                let seg = self.segments.get(idx).ok_or_else(|| {
                    CuError::from(
                        "repose-crypto: keyframe references segment missing from log archive",
                    )
                })?;
                if !seg.chain_digest.ct_matches(&kf.seal.chain_head.tip_digest) {
                    return Err(CuError::from(
                        "repose-crypto: keyframe chain_head digest does not match log archive",
                    ));
                }
            }
        }

        Ok(chain.head())
    }

    /// Loads a log archive from JSON.
    pub fn load_json(path: &Path) -> CuResult<Self> {
        let bytes = read_bounded_regular_file(path, 64 * 1024 * 1024)?;
        serde_json::from_slice(&bytes)
            .map_err(|e| CuError::new_with_cause("repose-crypto: invalid log archive JSON", e))
    }

    /// Writes the log archive as pretty-printed JSON.
    pub fn save_json(&self, path: &Path) -> CuResult<()> {
        let json = serde_json::to_string_pretty(self).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize log archive", e)
        })?;
        fs::write(path, json)
            .map_err(|e| CuError::new_with_cause("repose-crypto: failed to write log archive", e))
    }
}

impl Default for CuLogArchive {
    fn default() -> Self {
        Self::new()
    }
}

/// One software release artifact entry inside a [`CuReleaseManifest`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuReleaseArtifact {
    /// Artifact name or relative release path (for example `"repose-0.11.0-aarch64.tar.gz"`).
    pub name: String,
    /// Exact SHA-384 digest over the published artifact bytes.
    pub sha384: CuSha384Digest,
    /// Exact byte size of the artifact.
    pub size_bytes: u64,
}

/// Software release provenance payload designed to be wrapped in a
/// [`CuSignedEnvelope<CuReleaseManifest>`] using a [`CuKeyRole::Release`] key.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuReleaseManifest {
    /// Schema tag (`repose.release-manifest.v1`).
    pub schema: String,
    /// Semantic version string (for example `"0.11.0"`).
    pub version: String,
    /// Git commit SHA tagged for this release.
    pub git_commit: String,
    /// Unix timestamp (seconds) when the release manifest was produced.
    pub released_at_unix_s: u64,
    /// Published crates, binaries, or archives covered by this release.
    pub artifacts: Vec<CuReleaseArtifact>,
}

impl CuReleaseManifest {
    /// Signs this release manifest with a [`CuKeyRole::Release`] signing key.
    pub fn sign(
        &self,
        release_key: &CuHybridSigningKey,
        policy: CuVerificationPolicy,
    ) -> CuResult<CuSignedEnvelope<Self>> {
        if self.schema != RELEASE_MANIFEST_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported release manifest schema",
            ));
        }
        if self.version.trim().is_empty()
            || self.git_commit.trim().is_empty()
            || self.artifacts.is_empty()
        {
            return Err(CuError::from(
                "repose-crypto: release manifest requires version, git_commit, and artifacts",
            ));
        }
        CuSignedEnvelope::sign(RELEASE_MANIFEST_SCHEMA, self.clone(), release_key, policy)
    }

    /// Verifies a signed release manifest envelope against `trust_store`.
    pub fn verify_signed<'a>(
        envelope: &'a CuSignedEnvelope<Self>,
        trust_store: &CuTrustStore,
        minimum_policy: CuVerificationPolicy,
        now_unix_s: Option<u64>,
    ) -> CuResult<&'a Self> {
        let manifest = envelope.verify(
            RELEASE_MANIFEST_SCHEMA,
            CuKeyRole::Release,
            trust_store,
            minimum_policy,
            now_unix_s,
        )?;
        if manifest.schema != RELEASE_MANIFEST_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported release manifest schema",
            ));
        }
        Ok(manifest)
    }
}
