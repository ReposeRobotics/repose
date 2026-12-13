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
    /// Provisioned public keys across roles.
    pub keys: Vec<CuTrustedKey>,
    /// Revoked key identifiers (take precedence over `keys`).
    #[serde(default)]
    pub revoked: Vec<CuRevokedKey>,
}

impl CuTrustStore {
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

        let has_active_root = self
            .keys
            .iter()
            .any(|k| k.role == CuKeyRole::Root && !revoked_ids.contains(&k.key.key_id));
        if !has_active_root {
            return Err(CuError::from(
                "repose-crypto: trust store must retain at least one active root key",
            ));
        }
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
        })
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
    /// Hybrid Ed25519 + ML-DSA-65 signature from an independently pinned root key.
    pub root_signature: CuHybridSignature,
}

impl CuSignedTrustStore {
    /// Verifies the root hybrid signature against `pinned_roots` and enforces
    /// `min_store_version` (anti-rollback) before returning the validated store.
    pub fn verify_with_roots(
        &self,
        pinned_roots: &[CuHybridVerifyingKey],
        min_store_version: u64,
    ) -> CuResult<&CuTrustStore> {
        if pinned_roots.is_empty() {
            return Err(CuError::from(
                "repose-crypto: at least one pinned root trust anchor is required",
            ));
        }
        self.store.validate()?;
        if self.store.store_version < min_store_version {
            return Err(CuError::from(
                "repose-crypto: trust store version rejected by anti-rollback policy",
            ));
        }
        let signer = pinned_roots
            .iter()
            .find(|root| root.key_id.ct_matches(&self.root_signature.key_id))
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
        let payload = canonical_store_bytes(&self.store)?;
        signer.verify_domain(
            TRUST_STORE_DOMAIN,
            &payload,
            &self.root_signature,
            CuVerificationPolicy::HybridRequired,
        )?;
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
