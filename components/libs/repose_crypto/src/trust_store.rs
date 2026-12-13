//! Independently provisioned trust anchors, key rotation, revocation, anti-downgrade, and anti-rollback.

use crate::identity::CuKeyId;
use crate::identity::CuKeyRole;
use crate::identity::CuVerificationPolicy;
use crate::signature::CuHybridSignature;
use crate::signature::CuHybridSigningKey;
use crate::signature::CuHybridVerifyingKey;
use crate::verification::read_bounded_regular_file;
use cu29::prelude::*;
use serde::Deserialize;
use serde::Serialize;
use std::collections::BTreeSet;
use std::fs;
use std::path::Path;

/// Schema version for serialized [`CuTrustStore`] documents.
pub const TRUST_STORE_SCHEMA: &str = "repose.trust-store.v1";
/// Domain separation tag for root signatures over a [`CuTrustStore`].
pub const TRUST_STORE_DOMAIN: &str = "repose.trust-store.v1";
/// Schema version for persisted [`CuRollbackState`] files.
pub const ROLLBACK_STATE_SCHEMA: &str = "repose.rollback-state.v1";

const fn default_quorum_threshold() -> u8 {
    1
}

/// One trusted public key entry inside a [`CuTrustStore`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuTrustedKey {
    /// Public key material and deterministic fingerprint.
    pub key: CuHybridVerifyingKey,
    /// Authorized role (root, deployment, audit, or release).
    pub role: CuKeyRole,
    /// Operator-facing label (for example `"fleet-deployment-2026-q4"`).
    pub label: String,
    /// Monotonic rotation generation (`>= 1`).
    pub generation: u64,
    /// Optional inclusive start of key validity window (Unix epoch seconds).
    #[serde(default)]
    pub not_before_unix_s: Option<u64>,
    /// Optional inclusive end of key validity window (Unix epoch seconds).
    #[serde(default)]
    pub not_after_unix_s: Option<u64>,
}

impl CuTrustedKey {
    /// Validates key encoding, non-empty label, generation, and validity window.
    pub fn validate(&self) -> CuResult<()> {
        self.key.validate()?;
        if self.label.trim().is_empty() {
            return Err(CuError::from(
                "repose-crypto: trusted key label must not be empty",
            ));
        }
        if self.generation == 0 {
            return Err(CuError::from(
                "repose-crypto: trusted key generation must be >= 1",
            ));
        }
        if let (Some(start), Some(end)) = (self.not_before_unix_s, self.not_after_unix_s)
            && end < start
        {
            return Err(CuError::from(
                "repose-crypto: trusted key not_after_unix_s < not_before_unix_s",
            ));
        }
        Ok(())
    }

    /// Checks whether this key is valid at `now_unix_s` (skipped when `None`).
    pub fn check_validity_window(&self, now_unix_s: Option<u64>) -> CuResult<()> {
        if let Some(now) = now_unix_s {
            if let Some(start) = self.not_before_unix_s
                && now < start
            {
                return Err(CuError::from("repose-crypto: signing key is not yet valid"));
            }
            if let Some(end) = self.not_after_unix_s
                && now > end
            {
                return Err(CuError::from("repose-crypto: signing key has expired"));
            }
        }
        Ok(())
    }
}

/// Revocation record permanently disabling a previously trusted key ID.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuRevokedKey {
    /// Fingerprint of the revoked key.
    pub key_id: CuKeyId,
    /// Trust-store version at which revocation took effect.
    pub revoked_at_version: u64,
    /// Human-readable reason for revocation.
    pub reason: String,
}

/// Independently provisioned trust store enforcing key roles, revocation,
/// minimum verification policy (anti-downgrade), and bundle version floors
/// (anti-rollback).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuTrustStore {
    /// Schema tag (`repose.trust-store.v1`).
    pub schema: String,
    /// Monotonic trust-store revision counter (`>= 1`).
    pub store_version: u64,
    /// Minimum verification policy enforced independently of application config.
    pub minimum_verification: CuVerificationPolicy,
    /// Minimum allowed deployment bundle anti-rollback version (`>= 1`).
    pub min_bundle_version: u64,
    /// Minimum number of distinct active root signatures required on a [`CuSignedTrustStore`] (default `1`).
    #[serde(default = "default_quorum_threshold")]
    pub root_threshold: u8,
    /// Minimum number of distinct active deployment signatures required on a deployment bundle (default `1`).
    #[serde(default = "default_quorum_threshold")]
    pub deployment_threshold: u8,
    /// Provisioned public keys across roles.
    pub keys: Vec<CuTrustedKey>,
    /// Revoked key identifiers (take precedence over `keys`).
    #[serde(default)]
    pub revoked: Vec<CuRevokedKey>,
}

impl CuTrustStore {
    // Verification only. Keep the original JSON field order, and destructure
    // exhaustively so future signed fields require a compatibility decision.
    fn pre_quorum_bytes(&self) -> CuResult<Vec<u8>> {
        #[derive(Serialize)]
        struct PreQuorum<'a> {
            schema: &'a str,
            store_version: u64,
            minimum_verification: CuVerificationPolicy,
            min_bundle_version: u64,
            keys: &'a [CuTrustedKey],
            revoked: &'a [CuRevokedKey],
        }
        let Self {
            schema,
            store_version,
            minimum_verification,
            min_bundle_version,
            root_threshold: _,
            deployment_threshold: _,
            keys,
            revoked,
        } = self;
        serde_json::to_vec(&PreQuorum {
            schema,
            store_version: *store_version,
            minimum_verification: *minimum_verification,
            min_bundle_version: *min_bundle_version,
            keys,
            revoked,
        })
        .map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to encode legacy trust store", e)
        })
    }

    /// Creates a new version-1 trust store anchored at `root_key`.
    pub fn new(
        root_key: CuHybridVerifyingKey,
        root_label: impl Into<String>,
        minimum_verification: CuVerificationPolicy,
        min_bundle_version: u64,
    ) -> CuResult<Self> {
        let store = Self {
            schema: TRUST_STORE_SCHEMA.to_string(),
            store_version: 1,
            minimum_verification,
            min_bundle_version,
            root_threshold: 1,
            deployment_threshold: 1,
            keys: vec![CuTrustedKey {
                key: root_key,
                role: CuKeyRole::Root,
                label: root_label.into(),
                generation: 1,
                not_before_unix_s: None,
                not_after_unix_s: None,
            }],
            revoked: Vec::new(),
        };
        store.validate()?;
        Ok(store)
    }

    /// Validates schema, counters, unique key IDs, active root anchor, and all keys.
    pub fn validate(&self) -> CuResult<()> {
        if self.schema != TRUST_STORE_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported trust store schema",
            ));
        }
        if self.store_version == 0 {
            return Err(CuError::from(
                "repose-crypto: trust store store_version must be >= 1",
            ));
        }
        if self.min_bundle_version == 0 {
            return Err(CuError::from(
                "repose-crypto: trust store min_bundle_version must be >= 1",
            ));
        }
        if self.root_threshold == 0 {
            return Err(CuError::from(
                "repose-crypto: trust store root_threshold must be >= 1",
            ));
        }
        if self.deployment_threshold == 0 {
            return Err(CuError::from(
                "repose-crypto: trust store deployment_threshold must be >= 1",
            ));
        }

        let mut seen_keys = BTreeSet::new();
        for entry in &self.keys {
            entry.validate()?;
            if !seen_keys.insert(entry.key.key_id) {
                return Err(CuError::from(
                    "repose-crypto: duplicate key_id in trust store",
                ));
            }
            if entry.role == CuKeyRole::Root && !entry.key.is_hybrid() {
                return Err(CuError::from(
                    "repose-crypto: root trust anchor must carry hybrid Ed25519 + ML-DSA-65 keys",
                ));
            }
        }

        let mut revoked_ids = BTreeSet::new();
        for rev in &self.revoked {
            if rev.revoked_at_version == 0 || rev.revoked_at_version > self.store_version {
                return Err(CuError::from(
                    "repose-crypto: invalid revoked_at_version in trust store",
                ));
            }
            if rev.reason.trim().is_empty() {
                return Err(CuError::from(
                    "repose-crypto: revoked key reason must not be empty",
                ));
            }
            if !revoked_ids.insert(rev.key_id) {
                return Err(CuError::from(
                    "repose-crypto: duplicate revoked key_id in trust store",
                ));
            }
        }

        let active_roots = self
            .keys
            .iter()
            .filter(|k| k.role == CuKeyRole::Root && !revoked_ids.contains(&k.key.key_id))
            .count();
        if active_roots < usize::from(self.root_threshold) {
            return Err(CuError::from(
                "repose-crypto: trust store has fewer active root keys than root_threshold",
            ));
        }
        let active_deployment = self
            .keys
            .iter()
            .filter(|k| k.role == CuKeyRole::Deployment && !revoked_ids.contains(&k.key.key_id))
            .count();
        if self.deployment_threshold > 1
            && active_deployment < usize::from(self.deployment_threshold)
        {
            return Err(CuError::from(
                "repose-crypto: trust store has fewer active deployment keys than deployment_threshold",
            ));
        }
        Ok(())
    }

    /// Sets the M-of-N quorum threshold for root signatures (`>= 1`, `<= active root keys`).
    pub fn set_root_threshold(&mut self, threshold: u8) -> CuResult<()> {
        let mut updated = self.clone();
        updated.root_threshold = threshold;
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    /// Sets the M-of-N quorum threshold for deployment bundle signatures (`>= 1`).
    pub fn set_deployment_threshold(&mut self, threshold: u8) -> CuResult<()> {
        let mut updated = self.clone();
        updated.deployment_threshold = threshold;
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    /// Adds a trusted key to the store (rejects duplicates and revoked keys).
    pub fn add_key(&mut self, entry: CuTrustedKey) -> CuResult<()> {
        entry.validate()?;
        if self.is_revoked(entry.key.key_id) {
            return Err(CuError::from(
                "repose-crypto: cannot add a previously revoked key_id",
            ));
        }
        if self
            .keys
            .iter()
            .any(|k| k.key.key_id.ct_matches(&entry.key.key_id))
        {
            return Err(CuError::from(
                "repose-crypto: key_id already exists in trust store",
            ));
        }
        if entry.role == CuKeyRole::Root && !entry.key.is_hybrid() {
            return Err(CuError::from(
                "repose-crypto: root trust anchor must carry hybrid Ed25519 + ML-DSA-65 keys",
            ));
        }
        self.keys.push(entry);
        Ok(())
    }

    /// Rotates a role key by incrementing `store_version`, adding `replacement`
    /// with strictly higher generation, and optionally revoking `retire_key_id`.
    pub fn rotate_key(
        &mut self,
        replacement: CuTrustedKey,
        retire_key_id: Option<CuKeyId>,
        revoke_reason: Option<String>,
    ) -> CuResult<()> {
        let next_version = self
            .store_version
            .checked_add(1)
            .ok_or_else(|| CuError::from("repose-crypto: trust store version overflow"))?;

        if let Some(old_id) = retire_key_id {
            let old_key = self
                .keys
                .iter()
                .find(|k| k.key.key_id.ct_matches(&old_id))
                .ok_or_else(|| CuError::from("repose-crypto: retired key_id not found"))?;
            if old_key.role != replacement.role {
                return Err(CuError::from(
                    "repose-crypto: rotation replacement role must match retired key role",
                ));
            }
            if replacement.generation <= old_key.generation {
                return Err(CuError::from(
                    "repose-crypto: rotation replacement must have strictly higher generation",
                ));
            }
        }

        let mut updated = self.clone();
        updated.store_version = next_version;
        updated.add_key(replacement)?;
        if let Some(old_id) = retire_key_id {
            let reason = revoke_reason.unwrap_or_else(|| "key rotated".to_string());
            if !updated.is_revoked(old_id) {
                updated.revoked.push(CuRevokedKey {
                    key_id: old_id,
                    revoked_at_version: next_version,
                    reason,
                });
            }
        }
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    /// Revokes `key_id`, incrementing `store_version` and ensuring at least one
    /// active root key remains.
    pub fn revoke_key(&mut self, key_id: CuKeyId, reason: impl Into<String>) -> CuResult<()> {
        let next_version = self
            .store_version
            .checked_add(1)
            .ok_or_else(|| CuError::from("repose-crypto: trust store version overflow"))?;
        if self.is_revoked(key_id) {
            return Err(CuError::from("repose-crypto: key_id is already revoked"));
        }
        let mut updated = self.clone();
        updated.store_version = next_version;
        updated.revoked.push(CuRevokedKey {
            key_id,
            revoked_at_version: next_version,
            reason: reason.into(),
        });
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    /// Returns `true` when `key_id` appears in the revocation list.
    pub fn is_revoked(&self, key_id: CuKeyId) -> bool {
        self.revoked.iter().any(|r| r.key_id.ct_matches(&key_id))
    }

    /// Enforces anti-downgrade: rejects any requested policy weaker than `self.minimum_verification`.
    pub fn enforce_policy(
        &self,
        requested: CuVerificationPolicy,
    ) -> CuResult<CuVerificationPolicy> {
        if !requested.satisfies_minimum(self.minimum_verification) {
            return Err(CuError::from(
                "repose-crypto: requested verification policy violates trust-store anti-downgrade minimum",
            ));
        }
        Ok(requested)
    }

    /// Enforces anti-rollback: rejects bundle versions below the trust store or persisted floor.
    pub fn enforce_bundle_version(
        &self,
        bundle_version: u64,
        persisted_floor: Option<u64>,
    ) -> CuResult<()> {
        let floor = self
            .min_bundle_version
            .max(persisted_floor.unwrap_or(self.min_bundle_version));
        if bundle_version < floor {
            return Err(CuError::from(
                "repose-crypto: bundle version rejected by anti-rollback policy",
            ));
        }
        Ok(())
    }

    /// Looks up an active, non-revoked, in-window key with `required_role`.
    pub fn lookup_active_key(
        &self,
        key_id: CuKeyId,
        required_role: CuKeyRole,
        now_unix_s: Option<u64>,
    ) -> CuResult<&CuTrustedKey> {
        if self.is_revoked(key_id) {
            return Err(CuError::from("repose-crypto: signing key has been revoked"));
        }
        let entry = self
            .keys
            .iter()
            .find(|k| k.key.key_id.ct_matches(&key_id))
            .ok_or_else(|| CuError::from("repose-crypto: unknown signing key_id"))?;
        if entry.role != required_role {
            return Err(CuError::from(
                "repose-crypto: signing key role is not authorized for this operation",
            ));
        }
        entry.check_validity_window(now_unix_s)?;
        Ok(entry)
    }

    /// Signs this trust store with an offline root signing key using [`CuVerificationPolicy::HybridRequired`].
    ///
    /// When `root_threshold > 1`, additional root holders can attach their co-signatures
    /// via [`CuSignedTrustStore::cosign_with_root`], or sign all at once with [`Self::sign_with_roots`].
    pub fn sign_with_root(
        &self,
        root_signing_key: &CuHybridSigningKey,
    ) -> CuResult<CuSignedTrustStore> {
        self.validate()?;
        let root_id = root_signing_key.key_id();
        let _ = self.lookup_active_key(root_id, CuKeyRole::Root, None)?;
        let payload = canonical_store_bytes(self)?;
        let signature = root_signing_key.sign_domain(
            TRUST_STORE_DOMAIN,
            &payload,
            CuVerificationPolicy::HybridRequired,
        )?;
        Ok(CuSignedTrustStore {
            store: self.clone(),
            root_signature: signature,
            additional_root_signatures: Vec::new(),
        })
    }

    /// Signs this trust store with an M-of-N quorum of distinct offline root signing keys.
    pub fn sign_with_roots(
        &self,
        root_signing_keys: &[&CuHybridSigningKey],
    ) -> CuResult<CuSignedTrustStore> {
        let Some((first, rest)) = root_signing_keys.split_first() else {
            return Err(CuError::from(
                "repose-crypto: at least one root signing key is required",
            ));
        };
        let mut signed = self.sign_with_root(first)?;
        for key in rest {
            signed.cosign_with_root(key)?;
        }
        if 1 + signed.additional_root_signatures.len() < usize::from(self.root_threshold) {
            return Err(CuError::from(
                "repose-crypto: fewer root signing keys provided than root_threshold",
            ));
        }
        Ok(signed)
    }

    /// Loads an unsigned trust store JSON file (for read-only provisioned local fixtures).
    pub fn load_json(path: &Path) -> CuResult<Self> {
        let bytes = read_bounded_regular_file(path, 2 * 1024 * 1024)?;
        let store: Self = serde_json::from_slice(&bytes)
            .map_err(|e| CuError::new_with_cause("repose-crypto: invalid trust store JSON", e))?;
        store.validate()?;
        Ok(store)
    }

    /// Writes the trust store as pretty-printed JSON.
    pub fn save_json(&self, path: &Path) -> CuResult<()> {
        self.validate()?;
        let json = serde_json::to_string_pretty(self).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize trust store", e)
        })?;
        fs::write(path, json)
            .map_err(|e| CuError::new_with_cause("repose-crypto: failed to write trust store", e))
    }
}

/// Root-signed trust store verified against independently provisioned root keys.
///
/// The robot runtime must pass pinned root [`CuHybridVerifyingKey`]s sourced
/// independently of the untrusted filesystem or application RON configuration.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuSignedTrustStore {
    /// Trust store body.
    pub store: CuTrustStore,
    /// Primary hybrid Ed25519 + ML-DSA-65 signature from an independently pinned root key.
    pub root_signature: CuHybridSignature,
    /// Optional additional root co-signatures for M-of-N quorum verification.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub additional_root_signatures: Vec<CuHybridSignature>,
}

impl CuSignedTrustStore {
    /// Appends a distinct offline root holder's hybrid co-signature to this trust store.
    ///
    /// Returns the total number of root signatures attached.
    pub fn cosign_with_root(&mut self, root_signing_key: &CuHybridSigningKey) -> CuResult<usize> {
        self.store.validate()?;
        let root_id = root_signing_key.key_id();
        let _ = self
            .store
            .lookup_active_key(root_id, CuKeyRole::Root, None)?;
        if self.root_signature.key_id.ct_matches(&root_id)
            || self
                .additional_root_signatures
                .iter()
                .any(|sig| sig.key_id.ct_matches(&root_id))
        {
            return Err(CuError::from(
                "repose-crypto: duplicate root signer on trust store",
            ));
        }
        let payload = canonical_store_bytes(&self.store)?;
        let sig = root_signing_key.sign_domain(
            TRUST_STORE_DOMAIN,
            &payload,
            CuVerificationPolicy::HybridRequired,
        )?;
        self.additional_root_signatures.push(sig);
        Ok(1 + self.additional_root_signatures.len())
    }

    /// Verifies the root hybrid signature(s) against `pinned_roots`, enforcing
    /// `store.root_threshold` and `min_store_version` (anti-rollback).
    pub fn verify_with_roots(
        &self,
        pinned_roots: &[CuHybridVerifyingKey],
        min_store_version: u64,
    ) -> CuResult<&CuTrustStore> {
        self.verify_with_roots_and_threshold(pinned_roots, min_store_version, 1)
    }

    /// Verifies the root hybrid signature(s) against `pinned_roots`, enforcing
    /// `max(store.root_threshold, min_root_threshold)` distinct valid pinned root
    /// signatures and `min_store_version` (anti-rollback).
    pub fn verify_with_roots_and_threshold(
        &self,
        pinned_roots: &[CuHybridVerifyingKey],
        min_store_version: u64,
        min_root_threshold: u8,
    ) -> CuResult<&CuTrustStore> {
        if pinned_roots.is_empty() {
            return Err(CuError::from(
                "repose-crypto: at least one pinned root trust anchor is required",
            ));
        }
        if min_root_threshold == 0 {
            return Err(CuError::from(
                "repose-crypto: min_root_threshold must be >= 1",
            ));
        }
        self.store.validate()?;
        if self.store.store_version < min_store_version {
            return Err(CuError::from(
                "repose-crypto: trust store version rejected by anti-rollback policy",
            ));
        }
        let required = usize::from(self.store.root_threshold.max(min_root_threshold));
        let payload = canonical_store_bytes(&self.store)?;

        let mut seen_signers = BTreeSet::new();
        for sig in
            core::iter::once(&self.root_signature).chain(self.additional_root_signatures.iter())
        {
            if !seen_signers.insert(sig.key_id) {
                return Err(CuError::from(
                    "repose-crypto: duplicate root signature key_id on trust store",
                ));
            }
            let signer = pinned_roots
                .iter()
                .find(|root| root.key_id.ct_matches(&sig.key_id))
                .ok_or_else(|| {
                    CuError::from(
                        "repose-crypto: trust store is not signed by a pinned root trust anchor",
                    )
                })?;
            if self.store.is_revoked(signer.key_id) {
                return Err(CuError::from(
                    "repose-crypto: trust store root signer is revoked",
                ));
            }
            let verify = |bytes: &[u8]| {
                signer.verify_domain(
                    TRUST_STORE_DOMAIN,
                    bytes,
                    sig,
                    CuVerificationPolicy::HybridRequired,
                )
            };
            if let Err(current_error) = verify(&payload) {
                // Pre-quorum v1 stores signed the same fields except the two implicit
                // thresholds. Never drop a non-default threshold from signed data.
                if self.store.root_threshold != 1 || self.store.deployment_threshold != 1 {
                    return Err(current_error);
                }
                let legacy = self.store.pre_quorum_bytes()?;
                verify(&legacy)?;
            }
        }
        if seen_signers.len() < required {
            return Err(CuError::from(
                "repose-crypto: trust store does not meet required root signature quorum",
            ));
        }
        Ok(&self.store)
    }

    /// Loads a signed trust store JSON file (does not verify until [`Self::verify_with_roots`]).
    pub fn load_json(path: &Path) -> CuResult<Self> {
        let bytes = read_bounded_regular_file(path, 2 * 1024 * 1024)?;
        serde_json::from_slice(&bytes).map_err(|e| {
            CuError::new_with_cause("repose-crypto: invalid signed trust store JSON", e)
        })
    }

    /// Saves the signed trust store as pretty-printed JSON.
    pub fn save_json(&self, path: &Path) -> CuResult<()> {
        let json = serde_json::to_string_pretty(self).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize signed trust store", e)
        })?;
        fs::write(path, json).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to write signed trust store", e)
        })
    }
}

/// Persisted monotonic high-water marks for anti-rollback enforcement across reboots.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuRollbackState {
    /// Schema tag (`repose.rollback-state.v1`).
    pub schema: String,
    /// Highest verified trust-store version observed on this robot.
    pub last_trust_store_version: u64,
    /// Highest verified deployment bundle version observed on this robot.
    pub last_bundle_version: u64,
}

impl Default for CuRollbackState {
    fn default() -> Self {
        Self {
            schema: ROLLBACK_STATE_SCHEMA.to_string(),
            last_trust_store_version: 1,
            last_bundle_version: 1,
        }
    }
}

impl CuRollbackState {
    /// Loads a persisted rollback state file, returning defaults if `path` does not exist.
    pub fn load_or_default(path: &Path) -> CuResult<Self> {
        if !path.exists() {
            return Ok(Self::default());
        }
        let bytes = read_bounded_regular_file(path, 64 * 1024)?;
        let state: Self = serde_json::from_slice(&bytes).map_err(|e| {
            CuError::new_with_cause("repose-crypto: invalid rollback state JSON", e)
        })?;
        if state.schema != ROLLBACK_STATE_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported rollback state schema",
            ));
        }
        Ok(state)
    }

    /// Rejects rollback of `store_version` and advances the high-water mark when newer.
    pub fn check_and_advance_store_version(&mut self, store_version: u64) -> CuResult<()> {
        if store_version < self.last_trust_store_version {
            return Err(CuError::from(
                "repose-crypto: trust store rollback detected against persisted high-water mark",
            ));
        }
        self.last_trust_store_version = store_version;
        Ok(())
    }

    /// Rejects rollback of `bundle_version` and advances the high-water mark when newer.
    pub fn check_and_advance_bundle_version(&mut self, bundle_version: u64) -> CuResult<()> {
        if bundle_version < self.last_bundle_version {
            return Err(CuError::from(
                "repose-crypto: deployment bundle rollback detected against persisted high-water mark",
            ));
        }
        self.last_bundle_version = bundle_version;
        Ok(())
    }

    /// Saves the rollback state atomically via sibling temp file + rename.
    pub fn save_atomic(&self, path: &Path) -> CuResult<()> {
        let json = serde_json::to_string_pretty(self).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize rollback state", e)
        })?;
        let tmp = path.with_extension("tmp");
        fs::write(&tmp, json).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to write rollback state temp file", e)
        })?;
        fs::rename(&tmp, path).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to commit rollback state file", e)
        })
    }
}

fn canonical_store_bytes(store: &CuTrustStore) -> CuResult<Vec<u8>> {
    serde_json::to_vec(store)
        .map_err(|e| CuError::new_with_cause("repose-crypto: failed to encode trust store", e))
}
