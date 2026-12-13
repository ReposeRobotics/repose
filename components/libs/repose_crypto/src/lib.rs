//! Post-quantum hybrid cryptography, trust anchors, signed robot deployment bundles,
//! and tamper-evident Copper black-box hash chains for `copper-rs`.
//!
//! This crate splits cleanly between `no_std` real-time primitives and host `std`
//! verification/signing services:
//!
//! - **`no_std` (embedded & real-time safe, zero hot-path allocation):**
//!   - [`CuSha384Digest`] and [`CuSha384Hasher`] (constant-time matching, hex RON/JSON, raw bincode)
//!   - [`CuVerificationPolicy`], [`CuKeyId`], [`CuKeyRole`], and [`CuArtifactIdentity`]
//!   - [`CuLogChainHead`], [`CuLogSegmentHeader`], [`CuLogHashChain`], and [`CuKeyframeSeal`]
//! - **`std` (startup verification, offline signing, and forensic audit):**
//!   - Hybrid classical + post-quantum signatures (**Ed25519 + NIST FIPS 204 ML-DSA-65**):
//!     [`CuHybridVerifyingKey`], [`CuHybridSignature`], [`CuHybridSigningKey`], [`CuDetachedSignature`]
//!   - Independently provisioned root trust anchors, key rotation, revocation, anti-downgrade,
//!     and anti-rollback: [`CuTrustStore`], [`CuTrustedKey`], [`CuRevokedKey`],
//!     [`CuSignedTrustStore`], [`CuRollbackState`]
//!   - Signed robot deployment bundles (`manifest.json`, `manifest.ed25519`, `manifest.ml-dsa-65`,
//!     `copperconfig.ron`, `robot.urdf`, `robot.srdf`, `calibration.json`, `policy.onnx`,
//!     `build-provenance.json`): [`CuDeploymentManifest`], [`CuDeploymentBundleBuilder`],
//!     [`CuBundleVerifyParams`], [`CuVerifiedDeploymentBundle`], [`CuBuildProvenance`]
//!   - Tamper-evident Copper log archives, periodic external checkpoints, signed keyframes,
//!     and signed JSON envelopes for incident reports, scorecards, and release manifests:
//!     [`CuLogSegmentRecord`], [`CuLogCheckpoint`], [`CuSignedKeyframe`], [`CuLogArchive`],
//!     [`CuSignedEnvelope`], [`CuReleaseManifest`].
//!
//! # Cryptographic Baseline
//!
//! - Content integrity: **SHA-384** (`48` bytes / `96` hex chars)
//! - Classical signatures: **Ed25519** (`verify_strict`, RFC 8032)
//! - Post-quantum signatures: **ML-DSA-65** (NIST FIPS 204)
//!
//! Signing keys live offline outside the robot runtime whenever practical and are
//! zeroized on drop. Startup verification runs before deterministic control loops start.

#![cfg_attr(not(feature = "host"), no_std)]

mod digest;
mod hash_chain;
mod identity;

#[cfg(feature = "host")]
mod manifest;
#[cfg(feature = "host")]
mod signature;
#[cfg(feature = "host")]
mod trust_store;
#[cfg(feature = "host")]
mod verification;

pub use digest::CuSha384Digest;
pub use digest::CuSha384Hasher;
pub use digest::SHA384_LEN;
pub use hash_chain::CuKeyframeSeal;
pub use hash_chain::CuLogChainHead;
pub use hash_chain::CuLogHashChain;
pub use hash_chain::CuLogSegmentHeader;
pub use identity::CuArtifactIdentity;
pub use identity::CuKeyId;
pub use identity::CuKeyRole;
pub use identity::CuVerificationPolicy;
pub use identity::KEY_ID_LEN;

#[cfg(feature = "host")]
pub use manifest::BUILD_PROVENANCE_SCHEMA;
#[cfg(feature = "host")]
pub use manifest::CuBuildProvenance;
#[cfg(feature = "host")]
pub use manifest::CuBundleArtifact;
#[cfg(feature = "host")]
pub use manifest::CuBundleArtifactKind;
#[cfg(feature = "host")]
pub use manifest::CuBundleSealParams;
#[cfg(feature = "host")]
pub use manifest::CuBundleVerifyParams;
#[cfg(feature = "host")]
pub use manifest::CuDeploymentBundleBuilder;
#[cfg(feature = "host")]
pub use manifest::CuDeploymentManifest;
#[cfg(feature = "host")]
pub use manifest::CuManifestCosignatures;
#[cfg(feature = "host")]
pub use manifest::CuVerifiedDeploymentBundle;
#[cfg(feature = "host")]
pub use manifest::DEPLOYMENT_MANIFEST_SCHEMA;
#[cfg(feature = "host")]
pub use manifest::MANIFEST_COSIGS_FILE;
#[cfg(feature = "host")]
pub use manifest::MANIFEST_COSIGS_SCHEMA;
#[cfg(feature = "host")]
pub use manifest::MANIFEST_ED25519_FILE;
#[cfg(feature = "host")]
pub use manifest::MANIFEST_FILE;
#[cfg(feature = "host")]
pub use manifest::MANIFEST_ML_DSA_65_FILE;
#[cfg(feature = "host")]
pub use manifest::cosign_deployment_bundle;

#[cfg(feature = "host")]
pub use signature::CuDetachedSignature;
#[cfg(feature = "host")]
pub use signature::CuHybridSignature;
#[cfg(feature = "host")]
pub use signature::CuHybridSigningKey;
#[cfg(feature = "host")]
pub use signature::CuHybridVerifyingKey;
#[cfg(feature = "host")]
pub use signature::ED25519_PUBLIC_KEY_LEN;
#[cfg(feature = "host")]
pub use signature::ED25519_SIGNATURE_LEN;
#[cfg(feature = "host")]
pub use signature::ML_DSA_65_PUBLIC_KEY_LEN;
#[cfg(feature = "host")]
pub use signature::ML_DSA_65_SIGNATURE_LEN;
#[cfg(feature = "host")]
pub use signature::SIGNING_SEED_LEN;
#[cfg(feature = "host")]
pub use signature::decode_ed25519_signature_file;
#[cfg(feature = "host")]
pub use signature::decode_ml_dsa_65_signature_file;
#[cfg(feature = "host")]
pub use signature::verify_ed25519_hex;
#[cfg(feature = "host")]
pub use signature::verify_ml_dsa_65_hex;

#[cfg(feature = "host")]
pub use trust_store::CuRevokedKey;
#[cfg(feature = "host")]
pub use trust_store::CuRollbackState;
#[cfg(feature = "host")]
pub use trust_store::CuSignedTrustStore;
#[cfg(feature = "host")]
pub use trust_store::CuTrustStore;
#[cfg(feature = "host")]
pub use trust_store::CuTrustedKey;
#[cfg(feature = "host")]
pub use trust_store::ROLLBACK_STATE_SCHEMA;
#[cfg(feature = "host")]
pub use trust_store::TRUST_STORE_DOMAIN;
#[cfg(feature = "host")]
pub use trust_store::TRUST_STORE_SCHEMA;

#[cfg(feature = "host")]
pub use verification::CuLogArchive;
#[cfg(feature = "host")]
pub use verification::CuLogCheckpoint;
#[cfg(feature = "host")]
pub use verification::CuLogSegmentRecord;
#[cfg(feature = "host")]
pub use verification::CuReleaseArtifact;
#[cfg(feature = "host")]
pub use verification::CuReleaseManifest;
#[cfg(feature = "host")]
pub use verification::CuSignedEnvelope;
#[cfg(feature = "host")]
pub use verification::CuSignedKeyframe;
#[cfg(feature = "host")]
pub use verification::DEFAULT_MAX_ARTIFACT_BYTES;
#[cfg(feature = "host")]
pub use verification::KEYFRAME_SIGNATURE_DOMAIN;
#[cfg(feature = "host")]
pub use verification::LOG_ARCHIVE_SCHEMA;
#[cfg(feature = "host")]
pub use verification::LOG_CHECKPOINT_SCHEMA;
#[cfg(feature = "host")]
pub use verification::LOG_SEGMENT_SIGNATURE_DOMAIN;
#[cfg(feature = "host")]
pub use verification::RELEASE_MANIFEST_SCHEMA;
#[cfg(feature = "host")]
pub use verification::SIGNED_ENVELOPE_SCHEMA;
#[cfg(feature = "host")]
pub use verification::read_bounded_regular_file;
#[cfg(feature = "host")]
pub use verification::read_bounded_regular_file_no_symlink;
#[cfg(feature = "host")]
pub use verification::validate_byte_limit;

#[cfg(test)]
mod tests {
    use crate::CuArtifactIdentity;
    use crate::CuKeyId;
    use crate::CuKeyframeSeal;
    use crate::CuLogChainHead;
    use crate::CuLogHashChain;
    use crate::CuLogSegmentHeader;
    use crate::CuSha384Digest;
    use crate::CuSha384Hasher;
    use crate::CuVerificationPolicy;

    #[test]
    fn test_sha384_digest_and_domain_hasher_nostd() {
        let a = CuSha384Digest::from_bytes(b"repose-crypto");
        let b = CuSha384Digest::from_hex(&a.to_hex()).unwrap();
        assert!(a.ct_matches(&b));
        assert!(!a.is_zero());
        assert!(CuSha384Digest::ZERO.is_zero());
        assert!(CuSha384Digest::from_hex("deadbeef").is_err());

        let mut h1 = CuSha384Hasher::with_domain(b"domain-a");
        h1.update_len_prefixed(b"payload");
        let mut h2 = CuSha384Hasher::with_domain(b"domain-b");
        h2.update_len_prefixed(b"payload");
        assert!(!h1.finalize().ct_matches(&h2.finalize()));
    }

    #[test]
    fn test_policy_ordering_and_key_id_nostd() {
        assert!(
            CuVerificationPolicy::HybridRequired.satisfies_minimum(CuVerificationPolicy::Ed25519)
        );
        assert!(
            CuVerificationPolicy::HybridRequired.satisfies_minimum(CuVerificationPolicy::HashOnly)
        );
        assert!(
            !CuVerificationPolicy::Ed25519.satisfies_minimum(CuVerificationPolicy::HybridRequired)
        );
        assert!(!CuVerificationPolicy::HashOnly.satisfies_minimum(CuVerificationPolicy::Ed25519));

        let ed_only = CuKeyId::from_public_keys(&[1u8; 32], None);
        let hybrid = CuKeyId::from_public_keys(&[1u8; 32], Some(&[2u8; 64]));
        assert!(!ed_only.ct_matches(&hybrid));
        assert!(ed_only.ct_matches(&CuKeyId::from_hex(&ed_only.to_hex()).unwrap()));
    }

    #[test]
    fn test_log_hash_chain_and_keyframe_seal_nostd() {
        let mut chain = CuLogHashChain::new();
        assert_eq!(chain.head(), CuLogChainHead::GENESIS);

        let model_id = CuArtifactIdentity::new(
            CuSha384Digest::from_bytes(b"onnx"),
            CuVerificationPolicy::HybridRequired,
            Some(CuKeyId([0xaa; 16])),
        );
        let seg1 = CuLogSegmentHeader {
            sequence: 1,
            prev_digest: chain.head().tip_digest,
            payload_digest: CuSha384Digest::from_bytes(b"slab-1"),
            config_digest: CuSha384Digest::from_bytes(b"ron"),
            robot_description_digest: CuSha384Digest::from_bytes(b"urdf"),
            build_digest: CuSha384Digest::from_bytes(b"build"),
            bundle_digest: CuSha384Digest::from_bytes(b"manifest"),
            model_identity: Some(model_id),
            first_cycle: 0,
            last_cycle: 99,
            first_time_ns: 0,
            last_time_ns: 1_000_000,
        };
        let d1 = chain.append(&seg1).unwrap();
        assert_eq!(chain.head().sequence, 1);
        assert!(chain.head().tip_digest.ct_matches(&d1));

        // Reject broken prev_digest and non-contiguous sequence.
        let bad_prev = CuLogSegmentHeader {
            sequence: 2,
            prev_digest: CuSha384Digest::from_bytes(b"wrong"),
            first_cycle: 100,
            last_cycle: 199,
            first_time_ns: 1_000_000,
            last_time_ns: 2_000_000,
            ..seg1
        };
        assert!(chain.append(&bad_prev).is_err());

        let seg2 = CuLogSegmentHeader {
            sequence: 2,
            prev_digest: d1,
            payload_digest: CuSha384Digest::from_bytes(b"slab-2"),
            first_cycle: 100,
            last_cycle: 199,
            first_time_ns: 1_000_000,
            last_time_ns: 2_000_000,
            ..seg1
        };
        let d2 = chain.append(&seg2).unwrap();
        assert!(!d1.ct_matches(&d2));

        let seal = CuKeyframeSeal {
            keyframe_digest: CuSha384Digest::from_bytes(b"frozen-state"),
            cycle: 150,
            time_ns: 1_500_000,
            chain_head: chain.head(),
            config_digest: seg1.config_digest,
            model_identity: Some(model_id),
        };
        let mut tampered = seal;
        tampered.cycle = 151;
        assert!(!seal.seal_digest().ct_matches(&tampered.seal_digest()));
    }
}
