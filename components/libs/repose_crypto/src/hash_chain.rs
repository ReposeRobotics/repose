//! Allocation-free `no_std` SHA-384 hash-chain primitives for tamper-evident Copper logs and keyframes.

use crate::digest::CuSha384Digest;
use crate::digest::CuSha384Hasher;
use crate::identity::CuArtifactIdentity;
use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use serde::Deserialize;
use serde::Serialize;

const LOG_SEGMENT_DOMAIN: &[u8] = b"repose.log-segment.v1";
const KEYFRAME_SEAL_DOMAIN: &[u8] = b"repose.keyframe-seal.v1";

/// Running tip of a tamper-evident SHA-384 log hash chain.
///
/// Fits in 56 bytes, is `Copy`, and requires zero heap allocation so embedded
/// and real-time tasks can track or log chain heads directly in Copper payloads.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
pub struct CuLogChainHead {
    /// Sequence number of the last committed segment (`0` before the first segment).
    pub sequence: u64,
    /// SHA-384 chain digest of the last committed segment (`CuSha384Digest::ZERO` before segment 1).
    pub tip_digest: CuSha384Digest,
}

impl CuLogChainHead {
    /// Genesis head before any segment has been committed.
    pub const GENESIS: Self = Self {
        sequence: 0,
        tip_digest: CuSha384Digest::ZERO,
    };

    /// Constant-time equality against another chain head.
    pub fn ct_matches(&self, other: &Self) -> bool {
        self.sequence == other.sequence && self.tip_digest.ct_matches(&other.tip_digest)
    }
}

/// Fixed-size provenance and linkage header committed for every recorded Copper log segment.
///
/// Binds the raw segment payload to the previous segment's chain digest, the
/// active RON configuration, robot description, software build provenance,
/// deployment manifest, and optional policy model identity.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
pub struct CuLogSegmentHeader {
    /// Strict 1-based monotonic segment number (`1, 2, 3, ...`).
    pub sequence: u64,
    /// Chain digest of segment `sequence - 1` (`CuSha384Digest::ZERO` for segment `1`).
    pub prev_digest: CuSha384Digest,
    /// SHA-384 digest over the raw Copper log segment bytes.
    pub payload_digest: CuSha384Digest,
    /// SHA-384 digest of the active `copperconfig.ron`.
    pub config_digest: CuSha384Digest,
    /// Combined SHA-384 digest of the active robot description (URDF/SRDF).
    pub robot_description_digest: CuSha384Digest,
    /// SHA-384 digest of the active software build provenance record.
    pub build_digest: CuSha384Digest,
    /// SHA-384 digest of the active deployment `manifest.json` (`ZERO` when standalone).
    pub bundle_digest: CuSha384Digest,
    /// Verified policy model identity active during this segment, if any.
    pub model_identity: Option<CuArtifactIdentity>,
    /// Inclusive first cycle index covered by this segment.
    pub first_cycle: u64,
    /// Inclusive last cycle index covered by this segment.
    pub last_cycle: u64,
    /// Inclusive first cycle timestamp in nanoseconds.
    pub first_time_ns: u64,
    /// Inclusive last cycle timestamp in nanoseconds.
    pub last_time_ns: u64,
}

impl CuLogSegmentHeader {
    /// Validates internal range invariants (`sequence >= 1`, non-decreasing cycle/time bounds).
    pub fn validate(&self) -> CuResult<()> {
        if self.sequence == 0 {
            return Err(CuError::from(
                "repose-crypto: log segment sequence must be >= 1",
            ));
        }
        if self.sequence == 1 && !self.prev_digest.is_zero() {
            return Err(CuError::from(
                "repose-crypto: first log segment must have zero prev_digest",
            ));
        }
        if self.sequence > 1 && self.prev_digest.is_zero() {
            return Err(CuError::from(
                "repose-crypto: non-initial log segment must reference previous chain digest",
            ));
        }
        if self.last_cycle < self.first_cycle {
            return Err(CuError::from(
                "repose-crypto: log segment last_cycle < first_cycle",
            ));
        }
        if self.last_time_ns < self.first_time_ns {
            return Err(CuError::from(
                "repose-crypto: log segment last_time_ns < first_time_ns",
            ));
        }
        Ok(())
    }

    /// Computes the canonical domain-separated SHA-384 chain digest for this header.
    ///
    /// Runs in `no_std` with zero heap allocations.
    pub fn chain_digest(&self) -> CuSha384Digest {
        let mut h = CuSha384Hasher::with_domain(LOG_SEGMENT_DOMAIN);
        h.update_u64(self.sequence);
        h.update(self.prev_digest.as_bytes());
        h.update(self.payload_digest.as_bytes());
        h.update(self.config_digest.as_bytes());
        h.update(self.robot_description_digest.as_bytes());
        h.update(self.build_digest.as_bytes());
        h.update(self.bundle_digest.as_bytes());
        match self.model_identity {
            Some(id) => {
                h.update_u8(1);
                h.update(id.sha384.as_bytes());
                h.update_u8(id.verification.tag());
                match id.signer_key_id {
                    Some(key_id) => {
                        h.update_u8(1);
                        h.update(key_id.as_bytes());
                    }
                    None => h.update_u8(0),
                }
            }
            None => h.update_u8(0),
        }
        h.update_u64(self.first_cycle);
        h.update_u64(self.last_cycle);
        h.update_u64(self.first_time_ns);
        h.update_u64(self.last_time_ns);
        h.finalize()
    }
}

/// Stateful `no_std` SHA-384 hash-chain tracker enforcing strict linkage and monotonicity.
///
/// # Example
/// ```rust
/// use repose_crypto::{CuLogHashChain, CuLogSegmentHeader, CuSha384Digest};
///
/// let mut chain = CuLogHashChain::new();
/// let h1 = CuLogSegmentHeader {
///     sequence: 1,
///     prev_digest: chain.head().tip_digest,
///     payload_digest: CuSha384Digest::from_bytes(b"segment-1"),
///     first_cycle: 0,
///     last_cycle: 99,
///     first_time_ns: 0,
///     last_time_ns: 1_000_000_000,
///     ..CuLogSegmentHeader::default()
/// };
/// let d1 = chain.append(&h1)?;
/// assert_eq!(chain.head().sequence, 1);
/// assert_eq!(chain.head().tip_digest, d1);
/// # Ok::<(), cu29::CuError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CuLogHashChain {
    head: CuLogChainHead,
    last_cycle: Option<u64>,
    last_time_ns: Option<u64>,
}

impl CuLogHashChain {
    /// Creates a new hash chain starting at genesis (`sequence = 0`, zero digest).
    pub const fn new() -> Self {
        Self {
            head: CuLogChainHead::GENESIS,
            last_cycle: None,
            last_time_ns: None,
        }
    }

    /// Returns the current chain head (`sequence` and `tip_digest`).
    pub const fn head(&self) -> CuLogChainHead {
        self.head
    }

    /// Validates `header` against the current head and advances the chain.
    ///
    /// Rejects sequence gaps, mismatched `prev_digest`, overlapping/backwards
    /// cycles, and backwards timestamps.
    pub fn append(&mut self, header: &CuLogSegmentHeader) -> CuResult<CuSha384Digest> {
        header.validate()?;
        let expected_seq = self
            .head
            .sequence
            .checked_add(1)
            .ok_or_else(|| CuError::from("repose-crypto: log sequence overflow"))?;
        if header.sequence != expected_seq {
            return Err(CuError::from(
                "repose-crypto: non-contiguous log segment sequence",
            ));
        }
        if !header.prev_digest.ct_matches(&self.head.tip_digest) {
            return Err(CuError::from(
                "repose-crypto: log segment prev_digest mismatch",
            ));
        }
        if let Some(prev_cycle) = self.last_cycle
            && header.first_cycle <= prev_cycle
        {
            return Err(CuError::from(
                "repose-crypto: log segment cycle range is not strictly advancing",
            ));
        }
        if let Some(prev_time) = self.last_time_ns
            && header.first_time_ns < prev_time
        {
            return Err(CuError::from(
                "repose-crypto: log segment timestamp moved backwards",
            ));
        }
        let digest = header.chain_digest();
        self.head = CuLogChainHead {
            sequence: header.sequence,
            tip_digest: digest,
        };
        self.last_cycle = Some(header.last_cycle);
        self.last_time_ns = Some(header.last_time_ns);
        Ok(digest)
    }
}

/// Authenticated binding for a deterministic Copper replay keyframe.
///
/// Ties the raw keyframe bytes to the cycle, timestamp, log chain head,
/// configuration digest, and active policy model identity so tampered replay
/// checkpoints are detected before thawing task state.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
pub struct CuKeyframeSeal {
    /// SHA-384 digest over the raw frozen keyframe bytes.
    pub keyframe_digest: CuSha384Digest,
    /// Cycle index at which the keyframe was captured.
    pub cycle: u64,
    /// Timestamp in nanoseconds at which the keyframe was captured.
    pub time_ns: u64,
    /// Log chain head committed immediately before or at this keyframe.
    pub chain_head: CuLogChainHead,
    /// SHA-384 digest of the active `copperconfig.ron`.
    pub config_digest: CuSha384Digest,
    /// Active verified policy model identity, if a policy task is present.
    pub model_identity: Option<CuArtifactIdentity>,
}

impl CuKeyframeSeal {
    /// Computes the canonical domain-separated SHA-384 digest over this keyframe seal.
    pub fn seal_digest(&self) -> CuSha384Digest {
        let mut h = CuSha384Hasher::with_domain(KEYFRAME_SEAL_DOMAIN);
        h.update(self.keyframe_digest.as_bytes());
        h.update_u64(self.cycle);
        h.update_u64(self.time_ns);
        h.update_u64(self.chain_head.sequence);
        h.update(self.chain_head.tip_digest.as_bytes());
        h.update(self.config_digest.as_bytes());
        match self.model_identity {
            Some(id) => {
                h.update_u8(1);
                h.update(id.sha384.as_bytes());
                h.update_u8(id.verification.tag());
                match id.signer_key_id {
                    Some(key_id) => {
                        h.update_u8(1);
                        h.update(key_id.as_bytes());
                    }
                    None => h.update_u8(0),
                }
            }
            None => h.update_u8(0),
        }
        h.finalize()
    }
}
