//! Pure-Rust post-quantum hybrid cryptography (SHA-384, Ed25519 + NIST FIPS 204 ML-DSA-65),
//! root-signed trust stores, signed `deployment/` bundles, and tamper-evident audit archive
//! verification, wire-compatible with `repose-crypto`.

use ed25519_dalek::Signature as Ed25519Sig;
use ed25519_dalek::Signer as _;
use ed25519_dalek::SigningKey as Ed25519SigningKey;
use ed25519_dalek::VerifyingKey as Ed25519VerifyingKey;
use ml_dsa::EncodedSignature;
use ml_dsa::EncodedVerifyingKey;
use ml_dsa::Keypair as _;
use ml_dsa::MlDsa65;
use ml_dsa::Signature as MlDsaSignature;
use ml_dsa::SigningKey as MlDsaSigningKey;
use ml_dsa::Verifier as _;
use ml_dsa::VerifyingKey as MlDsaVerifyingKey;
use serde::Deserialize;
use serde::Serialize;
use sha2::Digest;
use sha2::Sha384;
use std::collections::BTreeSet;
use std::fmt;
use std::fs;
use std::fs::File;
use std::io;
use std::io::Read;
use std::path::Component;
use std::path::Path;
use subtle::ConstantTimeEq;
use zeroize::Zeroize;
use zeroize::ZeroizeOnDrop;

pub const SHA384_LEN: usize = 48;
pub const KEY_ID_LEN: usize = 16;
pub const ED25519_PUBLIC_KEY_LEN: usize = 32;
pub const ED25519_SIGNATURE_LEN: usize = 64;
pub const ML_DSA_65_SIGNATURE_LEN: usize = 3309;
pub const SIGNING_SEED_LEN: usize = 32;
pub const DEFAULT_MAX_ARTIFACT_BYTES: u64 = 256 * 1024 * 1024;

pub const SIGNING_KEY_FILE_SCHEMA: &str = "repose.signing-key.v1";
pub const TRUST_STORE_SCHEMA: &str = "repose.trust-store.v1";
pub const TRUST_STORE_DOMAIN: &str = "repose.trust-store.v1";
pub const DEPLOYMENT_MANIFEST_SCHEMA: &str = "repose.deployment-manifest.v1";
pub const BUILD_PROVENANCE_SCHEMA: &str = "repose.build-provenance.v1";
pub const MANIFEST_FILE: &str = "manifest.json";
pub const MANIFEST_ED25519_FILE: &str = "manifest.ed25519";
pub const MANIFEST_ML_DSA_65_FILE: &str = "manifest.ml-dsa-65";
pub const MANIFEST_COSIGS_FILE: &str = "manifest.sigs.json";
pub const MANIFEST_COSIGS_SCHEMA: &str = "repose.manifest-cosignatures.v1";
pub const LOG_SEGMENT_SIGNATURE_DOMAIN: &str = "repose.log-segment.v1";
pub const LOG_CHECKPOINT_SCHEMA: &str = "repose.log-checkpoint.v1";
pub const KEYFRAME_SIGNATURE_DOMAIN: &str = "repose.keyframe-seal.v1";
pub const LOG_ARCHIVE_SCHEMA: &str = "repose.log-archive.v1";

const KEY_ID_HYBRID_DOMAIN: &[u8] = b"repose.key-id.hybrid.v1";
const KEY_ID_ED25519_DOMAIN: &[u8] = b"repose.key-id.ed25519.v1";
const LOG_SEGMENT_DOMAIN: &[u8] = b"repose.log-segment.v1";
const KEYFRAME_SEAL_DOMAIN: &[u8] = b"repose.keyframe-seal.v1";

fn err(msg: impl Into<String>) -> io::Error {
    io::Error::other(msg.into())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Sha384Digest(#[serde(with = "hex::serde")] pub [u8; SHA384_LEN]);

impl Default for Sha384Digest {
    fn default() -> Self {
        Self([0; SHA384_LEN])
    }
}

impl Sha384Digest {
    pub fn from_bytes(bytes: &[u8]) -> Self {
        Self(Sha384::digest(bytes).into())
    }

    pub fn ct_matches(&self, other: &Self) -> bool {
        self.0.ct_eq(&other.0).into()
    }

    pub fn is_zero(&self) -> bool {
        self.0.ct_eq(&[0u8; SHA384_LEN]).into()
    }
}

impl fmt::Display for Sha384Digest {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for byte in self.0 {
            write!(f, "{byte:02x}")?;
        }
        Ok(())
    }
}

struct DomainHasher(Sha384);

impl DomainHasher {
    fn new(domain: &[u8]) -> Self {
        let mut h = Sha384::new();
        h.update(domain);
        h.update([0u8]);
        Self(h)
    }

    fn update(&mut self, bytes: &[u8]) {
        self.0.update(bytes);
    }

    fn update_len_prefixed(&mut self, bytes: &[u8]) {
        self.0.update((bytes.len() as u64).to_le_bytes());
        self.0.update(bytes);
    }

    fn update_u64(&mut self, value: u64) {
        self.0.update(value.to_le_bytes());
    }

    fn update_u8(&mut self, value: u8) {
        self.0.update([value]);
    }

    fn finalize(self) -> Sha384Digest {
        Sha384Digest(self.0.finalize().into())
    }
}

#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
#[serde(transparent)]
pub struct KeyId(#[serde(with = "hex::serde")] pub [u8; KEY_ID_LEN]);

impl KeyId {
    pub fn from_public_keys(ed25519_pub: &[u8], ml_dsa_65_pub: Option<&[u8]>) -> Self {
        let digest = match ml_dsa_65_pub {
            Some(pq) => {
                let mut h = DomainHasher::new(KEY_ID_HYBRID_DOMAIN);
                h.update_len_prefixed(ed25519_pub);
                h.update_len_prefixed(pq);
                h.finalize()
            }
            None => {
                let mut h = DomainHasher::new(KEY_ID_ED25519_DOMAIN);
                h.update_len_prefixed(ed25519_pub);
                h.finalize()
            }
        };
        let mut id = [0u8; KEY_ID_LEN];
        id.copy_from_slice(&digest.0[..KEY_ID_LEN]);
        Self(id)
    }

    pub fn from_hex(input: &str) -> io::Result<Self> {
        let mut out = [0u8; KEY_ID_LEN];
        hex::decode_to_slice(input.trim(), &mut out).map_err(|_| err("invalid key_id hex"))?;
        Ok(Self(out))
    }

    pub fn ct_matches(&self, other: &Self) -> bool {
        self.0.ct_eq(&other.0).into()
    }
}

impl fmt::Display for KeyId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for byte in self.0 {
            write!(f, "{byte:02x}")?;
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KeyRole {
    Root,
    Deployment,
    Audit,
    Release,
}

#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum VerificationPolicy {
    #[default]
    HashOnly,
    Ed25519,
    HybridRequired,
}

impl VerificationPolicy {
    pub const fn satisfies_minimum(self, minimum: Self) -> bool {
        self.tag() >= minimum.tag()
    }

    pub const fn tag(self) -> u8 {
        match self {
            Self::HashOnly => 0,
            Self::Ed25519 => 1,
            Self::HybridRequired => 2,
        }
    }
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ArtifactIdentity {
    pub sha384: Sha384Digest,
    pub verification: VerificationPolicy,
    #[serde(default)]
    pub signer_key_id: Option<KeyId>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HybridVerifyingKey {
    pub key_id: KeyId,
    pub ed25519_public_key: String,
    #[serde(default)]
    pub ml_dsa_65_public_key: Option<String>,
}

impl HybridVerifyingKey {
    pub const fn is_hybrid(&self) -> bool {
        self.ml_dsa_65_public_key.is_some()
    }

    pub fn validate(&self) -> io::Result<()> {
        let ed_bytes = decode_fixed_hex::<ED25519_PUBLIC_KEY_LEN>(
            &self.ed25519_public_key,
            "invalid Ed25519 public key hex",
        )?;
        let _ = Ed25519VerifyingKey::from_bytes(&ed_bytes)
            .map_err(|_| err("invalid Ed25519 public key"))?;
        let expected_id = match &self.ml_dsa_65_public_key {
            Some(pq_hex) => {
                let mut pq_bytes = EncodedVerifyingKey::<MlDsa65>::default();
                hex::decode_to_slice(pq_hex.trim(), &mut pq_bytes)
                    .map_err(|_| err("invalid ML-DSA-65 public key hex"))?;
                let _ = MlDsaVerifyingKey::<MlDsa65>::decode(&pq_bytes);
                KeyId::from_public_keys(&ed_bytes, Some(pq_bytes.as_slice()))
            }
            None => KeyId::from_public_keys(&ed_bytes, None),
        };
        if !self.key_id.ct_matches(&expected_id) {
            return Err(err("key_id does not match public key fingerprint"));
        }
        Ok(())
    }

    pub fn verify_raw(
        &self,
        bytes: &[u8],
        signature: &HybridSignature,
        policy: VerificationPolicy,
    ) -> io::Result<()> {
        self.validate()?;
        if !self.key_id.ct_matches(&signature.key_id) {
            return Err(err("signature key_id does not match verifying key"));
        }
        match policy {
            VerificationPolicy::HashOnly => {
                if signature.ed25519.is_some() || signature.ml_dsa_65.is_some() {
                    return Err(err("unexpected signature for hash_only policy"));
                }
                Ok(())
            }
            VerificationPolicy::Ed25519 => {
                let ed_sig = signature
                    .ed25519
                    .as_deref()
                    .ok_or_else(|| err("missing Ed25519 signature"))?;
                if signature.ml_dsa_65.is_some() {
                    return Err(err("unexpected ML-DSA-65 signature for ed25519 policy"));
                }
                verify_ed25519_hex(&self.ed25519_public_key, ed_sig, bytes)
            }
            VerificationPolicy::HybridRequired => {
                let ed_sig = signature
                    .ed25519
                    .as_deref()
                    .ok_or_else(|| err("missing Ed25519 signature for hybrid_required"))?;
                let pq_sig = signature
                    .ml_dsa_65
                    .as_deref()
                    .ok_or_else(|| err("missing ML-DSA-65 signature for hybrid_required"))?;
                let pq_pub = self
                    .ml_dsa_65_public_key
                    .as_deref()
                    .ok_or_else(|| err("verifying key lacks ML-DSA-65 material"))?;
                verify_ed25519_hex(&self.ed25519_public_key, ed_sig, bytes)?;
                verify_ml_dsa_65_hex(pq_pub, pq_sig, bytes)
            }
        }
    }

    pub fn verify_domain(
        &self,
        domain: &str,
        data: &[u8],
        signature: &HybridSignature,
        policy: VerificationPolicy,
    ) -> io::Result<()> {
        self.verify_raw(&domain_frame(domain, data), signature, policy)
    }

    pub fn load_json(path: &Path) -> io::Result<Self> {
        let bytes = read_bounded_regular_file(path, 64 * 1024)?;
        let key: Self = serde_json::from_slice(&bytes)
            .map_err(|e| err(format!("invalid verifying key JSON: {e}")))?;
        key.validate()?;
        Ok(key)
    }

    pub fn save_json(&self, path: &Path) -> io::Result<()> {
        self.validate()?;
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let json = serde_json::to_string_pretty(self)
            .map_err(|e| err(format!("failed to serialize verifying key: {e}")))?;
        fs::write(path, json)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HybridSignature {
    pub key_id: KeyId,
    #[serde(default)]
    pub ed25519: Option<String>,
    #[serde(default)]
    pub ml_dsa_65: Option<String>,
}

#[derive(Zeroize, ZeroizeOnDrop)]
pub struct HybridSigningKey {
    ed25519_seed: [u8; SIGNING_SEED_LEN],
    ml_dsa_65_seed: [u8; SIGNING_SEED_LEN],
}

#[derive(Serialize, Deserialize, Zeroize, ZeroizeOnDrop)]
#[serde(deny_unknown_fields)]
struct SigningKeyFile {
    schema: String,
    #[zeroize(skip)]
    key_id: KeyId,
    ed25519_seed_hex: String,
    ml_dsa_65_seed_hex: String,
}

impl HybridSigningKey {
    pub fn generate() -> io::Result<Self> {
        let mut ed_seed = [0u8; SIGNING_SEED_LEN];
        let mut pq_seed = [0u8; SIGNING_SEED_LEN];
        getrandom::fill(&mut ed_seed).map_err(|_| err("OS CSPRNG failed for Ed25519 keygen"))?;
        getrandom::fill(&mut pq_seed).map_err(|_| err("OS CSPRNG failed for ML-DSA-65 keygen"))?;
        Ok(Self {
            ed25519_seed: ed_seed,
            ml_dsa_65_seed: pq_seed,
        })
    }

    pub const fn from_seeds(
        ed25519_seed: [u8; SIGNING_SEED_LEN],
        ml_dsa_65_seed: [u8; SIGNING_SEED_LEN],
    ) -> Self {
        Self {
            ed25519_seed,
            ml_dsa_65_seed,
        }
    }

    pub fn verifying_key(&self) -> HybridVerifyingKey {
        let ed = Ed25519SigningKey::from_bytes(&self.ed25519_seed);
        let pq = MlDsaSigningKey::<MlDsa65>::from_seed(&self.ml_dsa_65_seed.into());
        let ed_pub = ed.verifying_key().to_bytes();
        let pq_pub = pq.verifying_key().encode();
        let key_id = KeyId::from_public_keys(&ed_pub, Some(pq_pub.as_slice()));
        HybridVerifyingKey {
            key_id,
            ed25519_public_key: hex::encode(ed_pub),
            ml_dsa_65_public_key: Some(hex::encode(pq_pub)),
        }
    }

    pub fn key_id(&self) -> KeyId {
        self.verifying_key().key_id
    }

    pub fn sign_raw(
        &self,
        bytes: &[u8],
        policy: VerificationPolicy,
    ) -> io::Result<HybridSignature> {
        let key_id = self.key_id();
        match policy {
            VerificationPolicy::HashOnly => Err(err("cannot sign under hash_only policy")),
            VerificationPolicy::Ed25519 => Ok(HybridSignature {
                key_id,
                ed25519: Some(hex::encode(self.sign_raw_ed25519_bytes(bytes))),
                ml_dsa_65: None,
            }),
            VerificationPolicy::HybridRequired => Ok(HybridSignature {
                key_id,
                ed25519: Some(hex::encode(self.sign_raw_ed25519_bytes(bytes))),
                ml_dsa_65: Some(hex::encode(self.sign_raw_ml_dsa_65_bytes(bytes))),
            }),
        }
    }

    pub fn sign_domain(
        &self,
        domain: &str,
        data: &[u8],
        policy: VerificationPolicy,
    ) -> io::Result<HybridSignature> {
        self.sign_raw(&domain_frame(domain, data), policy)
    }

    pub fn sign_raw_ed25519_bytes(&self, bytes: &[u8]) -> [u8; ED25519_SIGNATURE_LEN] {
        let ed = Ed25519SigningKey::from_bytes(&self.ed25519_seed);
        ed.sign(bytes).to_bytes()
    }

    pub fn sign_raw_ml_dsa_65_bytes(&self, bytes: &[u8]) -> Vec<u8> {
        let pq = MlDsaSigningKey::<MlDsa65>::from_seed(&self.ml_dsa_65_seed.into());
        pq.sign(bytes).encode().to_vec()
    }

    pub fn load_json(path: &Path) -> io::Result<Self> {
        let bytes = read_bounded_regular_file(path, 64 * 1024)?;
        let file: SigningKeyFile = serde_json::from_slice(&bytes)
            .map_err(|e| err(format!("invalid signing key JSON: {e}")))?;
        if file.schema != SIGNING_KEY_FILE_SCHEMA {
            return Err(err("unsupported signing key file schema"));
        }
        let ed_seed =
            decode_fixed_hex::<SIGNING_SEED_LEN>(&file.ed25519_seed_hex, "invalid Ed25519 seed")?;
        let pq_seed = decode_fixed_hex::<SIGNING_SEED_LEN>(
            &file.ml_dsa_65_seed_hex,
            "invalid ML-DSA-65 seed",
        )?;
        let key = Self::from_seeds(ed_seed, pq_seed);
        if !key.key_id().ct_matches(&file.key_id) {
            return Err(err("signing key file key_id mismatch"));
        }
        Ok(key)
    }

    pub fn save_json(&self, path: &Path) -> io::Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let file = SigningKeyFile {
            schema: SIGNING_KEY_FILE_SCHEMA.to_string(),
            key_id: self.key_id(),
            ed25519_seed_hex: hex::encode(self.ed25519_seed),
            ml_dsa_65_seed_hex: hex::encode(self.ml_dsa_65_seed),
        };
        let mut json = serde_json::to_string_pretty(&file)
            .map_err(|e| err(format!("failed to serialize signing key: {e}")))?;
        write_secret_file(path, json.as_bytes())?;
        json.zeroize();
        Ok(())
    }
}

#[cfg(unix)]
fn write_secret_file(path: &Path, bytes: &[u8]) -> io::Result<()> {
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    let mut file = fs::OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .mode(0o600)
        .open(path)?;
    file.write_all(bytes)
}

#[cfg(not(unix))]
fn write_secret_file(path: &Path, bytes: &[u8]) -> io::Result<()> {
    fs::write(path, bytes)
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrustedKey {
    pub key: HybridVerifyingKey,
    pub role: KeyRole,
    pub label: String,
    pub generation: u64,
    #[serde(default)]
    pub not_before_unix_s: Option<u64>,
    #[serde(default)]
    pub not_after_unix_s: Option<u64>,
}

impl TrustedKey {
    pub fn validate(&self) -> io::Result<()> {
        self.key.validate()?;
        if self.label.trim().is_empty() {
            return Err(err("trusted key label must not be empty"));
        }
        if self.generation == 0 {
            return Err(err("trusted key generation must be >= 1"));
        }
        if let (Some(start), Some(end)) = (self.not_before_unix_s, self.not_after_unix_s)
            && end < start
        {
            return Err(err("trusted key not_after_unix_s < not_before_unix_s"));
        }
        Ok(())
    }

    pub fn check_validity_window(&self, now_unix_s: Option<u64>) -> io::Result<()> {
        if let Some(now) = now_unix_s {
            if let Some(start) = self.not_before_unix_s
                && now < start
            {
                return Err(err("signing key is not yet valid"));
            }
            if let Some(end) = self.not_after_unix_s
                && now > end
            {
                return Err(err("signing key has expired"));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RevokedKey {
    pub key_id: KeyId,
    pub revoked_at_version: u64,
    pub reason: String,
}

const fn default_quorum_threshold() -> u8 {
    1
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrustStore {
    pub schema: String,
    pub store_version: u64,
    pub minimum_verification: VerificationPolicy,
    pub min_bundle_version: u64,
    #[serde(default = "default_quorum_threshold")]
    pub root_threshold: u8,
    #[serde(default = "default_quorum_threshold")]
    pub deployment_threshold: u8,
    pub keys: Vec<TrustedKey>,
    #[serde(default)]
    pub revoked: Vec<RevokedKey>,
}

impl TrustStore {
    // Verification only. Keep the original JSON field order, and destructure
    // exhaustively so future signed fields require a compatibility decision.
    fn pre_quorum_bytes(&self) -> io::Result<Vec<u8>> {
        #[derive(Serialize)]
        struct PreQuorum<'a> {
            schema: &'a str,
            store_version: u64,
            minimum_verification: VerificationPolicy,
            min_bundle_version: u64,
            keys: &'a [TrustedKey],
            revoked: &'a [RevokedKey],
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
        .map_err(|e| err(format!("failed to encode legacy trust store: {e}")))
    }

    pub fn new(
        root_key: HybridVerifyingKey,
        root_label: impl Into<String>,
        minimum_verification: VerificationPolicy,
        min_bundle_version: u64,
    ) -> io::Result<Self> {
        let store = Self {
            schema: TRUST_STORE_SCHEMA.to_string(),
            store_version: 1,
            minimum_verification,
            min_bundle_version,
            root_threshold: 1,
            deployment_threshold: 1,
            keys: vec![TrustedKey {
                key: root_key,
                role: KeyRole::Root,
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

    pub fn validate(&self) -> io::Result<()> {
        if self.schema != TRUST_STORE_SCHEMA {
            return Err(err("unsupported trust store schema"));
        }
        if self.store_version == 0 || self.min_bundle_version == 0 {
            return Err(err("trust store versions must be >= 1"));
        }
        if self.root_threshold == 0 || self.deployment_threshold == 0 {
            return Err(err("trust store quorum thresholds must be >= 1"));
        }
        let mut seen = BTreeSet::new();
        for entry in &self.keys {
            entry.validate()?;
            if !seen.insert(entry.key.key_id) {
                return Err(err("duplicate key_id in trust store"));
            }
            if entry.role == KeyRole::Root && !entry.key.is_hybrid() {
                return Err(err("root trust anchor must carry hybrid keys"));
            }
        }
        let mut revoked_ids = BTreeSet::new();
        for rev in &self.revoked {
            if rev.revoked_at_version == 0 || rev.revoked_at_version > self.store_version {
                return Err(err("invalid revoked_at_version in trust store"));
            }
            if rev.reason.trim().is_empty() || !revoked_ids.insert(rev.key_id) {
                return Err(err("invalid or duplicate revocation entry"));
            }
        }
        let active_roots = self
            .keys
            .iter()
            .filter(|k| k.role == KeyRole::Root && !revoked_ids.contains(&k.key.key_id))
            .count();
        if active_roots < usize::from(self.root_threshold) {
            return Err(err(
                "trust store has fewer active root keys than root_threshold",
            ));
        }
        let active_deploy = self
            .keys
            .iter()
            .filter(|k| k.role == KeyRole::Deployment && !revoked_ids.contains(&k.key.key_id))
            .count();
        if self.deployment_threshold > 1 && active_deploy < usize::from(self.deployment_threshold) {
            return Err(err(
                "trust store has fewer active deployment keys than deployment_threshold",
            ));
        }
        Ok(())
    }

    pub fn set_root_threshold(&mut self, threshold: u8) -> io::Result<()> {
        let mut updated = self.clone();
        updated.root_threshold = threshold;
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    pub fn set_deployment_threshold(&mut self, threshold: u8) -> io::Result<()> {
        let mut updated = self.clone();
        updated.deployment_threshold = threshold;
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    pub fn is_revoked(&self, key_id: KeyId) -> bool {
        self.revoked.iter().any(|r| r.key_id.ct_matches(&key_id))
    }

    pub fn add_key(&mut self, entry: TrustedKey) -> io::Result<()> {
        entry.validate()?;
        if self.is_revoked(entry.key.key_id) {
            return Err(err("cannot add a previously revoked key_id"));
        }
        if self
            .keys
            .iter()
            .any(|k| k.key.key_id.ct_matches(&entry.key.key_id))
        {
            return Err(err("key_id already exists in trust store"));
        }
        self.keys.push(entry);
        Ok(())
    }

    pub fn rotate_key(
        &mut self,
        replacement: TrustedKey,
        retire_key_id: Option<KeyId>,
        revoke_reason: Option<String>,
    ) -> io::Result<()> {
        let next_version = self
            .store_version
            .checked_add(1)
            .ok_or_else(|| err("trust store version overflow"))?;
        if let Some(old_id) = retire_key_id {
            let old = self
                .keys
                .iter()
                .find(|k| k.key.key_id.ct_matches(&old_id))
                .ok_or_else(|| err("retired key_id not found"))?;
            if old.role != replacement.role || replacement.generation <= old.generation {
                return Err(err(
                    "rotation replacement must match role and have strictly higher generation",
                ));
            }
        }
        let mut updated = self.clone();
        updated.store_version = next_version;
        updated.add_key(replacement)?;
        if let Some(old_id) = retire_key_id
            && !updated.is_revoked(old_id)
        {
            updated.revoked.push(RevokedKey {
                key_id: old_id,
                revoked_at_version: next_version,
                reason: revoke_reason.unwrap_or_else(|| "key rotated".to_string()),
            });
        }
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    pub fn revoke_key(&mut self, key_id: KeyId, reason: impl Into<String>) -> io::Result<()> {
        let next_version = self
            .store_version
            .checked_add(1)
            .ok_or_else(|| err("trust store version overflow"))?;
        if self.is_revoked(key_id) {
            return Err(err("key_id is already revoked"));
        }
        let mut updated = self.clone();
        updated.store_version = next_version;
        updated.revoked.push(RevokedKey {
            key_id,
            revoked_at_version: next_version,
            reason: reason.into(),
        });
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    pub fn enforce_policy(&self, requested: VerificationPolicy) -> io::Result<VerificationPolicy> {
        if !requested.satisfies_minimum(self.minimum_verification) {
            return Err(err(
                "requested verification policy violates trust-store anti-downgrade minimum",
            ));
        }
        Ok(requested)
    }

    pub fn enforce_bundle_version(&self, bundle_version: u64, local_floor: u64) -> io::Result<()> {
        if bundle_version < self.min_bundle_version.max(local_floor) {
            return Err(err("bundle version rejected by anti-rollback policy"));
        }
        Ok(())
    }

    pub fn lookup_active_key(
        &self,
        key_id: KeyId,
        required_role: KeyRole,
        now_unix_s: Option<u64>,
    ) -> io::Result<&TrustedKey> {
        if self.is_revoked(key_id) {
            return Err(err("signing key has been revoked"));
        }
        let entry = self
            .keys
            .iter()
            .find(|k| k.key.key_id.ct_matches(&key_id))
            .ok_or_else(|| err("unknown signing key_id"))?;
        if entry.role != required_role {
            return Err(err("signing key role is not authorized for this operation"));
        }
        entry.check_validity_window(now_unix_s)?;
        Ok(entry)
    }

    pub fn sign_with_root(&self, root_sk: &HybridSigningKey) -> io::Result<SignedTrustStore> {
        self.validate()?;
        let _ = self.lookup_active_key(root_sk.key_id(), KeyRole::Root, None)?;
        let payload = serde_json::to_vec(self)
            .map_err(|e| err(format!("failed to encode trust store: {e}")))?;
        let root_signature = root_sk.sign_domain(
            TRUST_STORE_DOMAIN,
            &payload,
            VerificationPolicy::HybridRequired,
        )?;
        Ok(SignedTrustStore {
            store: self.clone(),
            root_signature,
            additional_root_signatures: Vec::new(),
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedTrustStore {
    pub store: TrustStore,
    pub root_signature: HybridSignature,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub additional_root_signatures: Vec<HybridSignature>,
}

impl SignedTrustStore {
    pub fn cosign_with_root(&mut self, root_sk: &HybridSigningKey) -> io::Result<usize> {
        self.store.validate()?;
        let root_id = root_sk.key_id();
        let _ = self.store.lookup_active_key(root_id, KeyRole::Root, None)?;
        if self.root_signature.key_id.ct_matches(&root_id)
            || self
                .additional_root_signatures
                .iter()
                .any(|sig| sig.key_id.ct_matches(&root_id))
        {
            return Err(err("duplicate root signer on trust store"));
        }
        let payload = serde_json::to_vec(&self.store)
            .map_err(|e| err(format!("failed to encode trust store: {e}")))?;
        let sig = root_sk.sign_domain(
            TRUST_STORE_DOMAIN,
            &payload,
            VerificationPolicy::HybridRequired,
        )?;
        self.additional_root_signatures.push(sig);
        Ok(1 + self.additional_root_signatures.len())
    }

    pub fn verify_with_roots(
        &self,
        pinned_roots: &[HybridVerifyingKey],
        min_store_version: u64,
    ) -> io::Result<&TrustStore> {
        self.verify_with_roots_and_threshold(pinned_roots, min_store_version, 1)
    }

    pub fn verify_with_roots_and_threshold(
        &self,
        pinned_roots: &[HybridVerifyingKey],
        min_store_version: u64,
        min_root_threshold: u8,
    ) -> io::Result<&TrustStore> {
        if pinned_roots.is_empty() {
            return Err(err("at least one pinned root trust anchor is required"));
        }
        if min_root_threshold == 0 {
            return Err(err("min_root_threshold must be >= 1"));
        }
        self.store.validate()?;
        if self.store.store_version < min_store_version {
            return Err(err("trust store version rejected by anti-rollback policy"));
        }
        let required = usize::from(self.store.root_threshold.max(min_root_threshold));
        let payload = serde_json::to_vec(&self.store)
            .map_err(|e| err(format!("failed to encode trust store: {e}")))?;

        let mut seen = BTreeSet::new();
        for sig in
            std::iter::once(&self.root_signature).chain(self.additional_root_signatures.iter())
        {
            if !seen.insert(sig.key_id) {
                return Err(err("duplicate root signature key_id on trust store"));
            }
            let signer = pinned_roots
                .iter()
                .find(|r| r.key_id.ct_matches(&sig.key_id))
                .ok_or_else(|| err("trust store is not signed by a pinned root trust anchor"))?;
            if self.store.is_revoked(signer.key_id) {
                return Err(err("trust store root signer is revoked"));
            }
            let verify = |bytes: &[u8]| {
                signer.verify_domain(
                    TRUST_STORE_DOMAIN,
                    bytes,
                    sig,
                    VerificationPolicy::HybridRequired,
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
        if seen.len() < required {
            return Err(err(
                "trust store does not meet required root signature quorum",
            ));
        }
        Ok(&self.store)
    }

    pub fn load_json(path: &Path) -> io::Result<Self> {
        let bytes = read_bounded_regular_file(path, 2 * 1024 * 1024)?;
        serde_json::from_slice(&bytes)
            .map_err(|e| err(format!("invalid signed trust store JSON: {e}")))
    }

    pub fn save_json(&self, path: &Path) -> io::Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let json = serde_json::to_string_pretty(self)
            .map_err(|e| err(format!("failed to serialize signed trust store: {e}")))?;
        fs::write(path, json)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BundleArtifactKind {
    CopperConfig,
    RobotUrdf,
    RobotSrdf,
    Calibration,
    PolicyOnnx,
    BuildProvenance,
    Custom,
}

impl BundleArtifactKind {
    pub fn infer_from_path(rel_path: &str) -> Self {
        let lower = rel_path.to_ascii_lowercase();
        if lower == "copperconfig.ron" || lower.ends_with(".ron") {
            Self::CopperConfig
        } else if lower.ends_with(".urdf") {
            Self::RobotUrdf
        } else if lower.ends_with(".srdf") {
            Self::RobotSrdf
        } else if lower == "calibration.json" || lower.ends_with("/calibration.json") {
            Self::Calibration
        } else if lower.ends_with(".onnx") {
            Self::PolicyOnnx
        } else if lower == "build-provenance.json" || lower.ends_with("/build-provenance.json") {
            Self::BuildProvenance
        } else {
            Self::Custom
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BundleArtifact {
    pub kind: BundleArtifactKind,
    pub path: String,
    pub sha384: Sha384Digest,
    pub size_bytes: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BuildProvenance {
    pub schema: String,
    pub app_name: String,
    pub app_version: String,
    pub repose_version: String,
    pub git_commit: String,
    pub git_dirty: bool,
    pub target_triple: String,
    pub rustc_version: String,
    #[serde(default)]
    pub binary_sha384: Option<Sha384Digest>,
    pub built_at_unix_s: u64,
}

impl BuildProvenance {
    pub fn validate(&self) -> io::Result<()> {
        if self.schema != BUILD_PROVENANCE_SCHEMA {
            return Err(err("unsupported build provenance schema"));
        }
        if self.app_name.trim().is_empty()
            || self.app_version.trim().is_empty()
            || self.repose_version.trim().is_empty()
            || self.git_commit.trim().is_empty()
        {
            return Err(err(
                "build provenance requires app_name, app_version, repose_version, and git_commit",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DeploymentManifest {
    pub schema: String,
    pub bundle_id: String,
    pub bundle_version: u64,
    pub created_at_unix_s: u64,
    pub signer_key_id: KeyId,
    pub verification_policy: VerificationPolicy,
    pub robot_name: String,
    pub artifacts: Vec<BundleArtifact>,
}

impl DeploymentManifest {
    pub fn validate(&self) -> io::Result<()> {
        if self.schema != DEPLOYMENT_MANIFEST_SCHEMA {
            return Err(err("unsupported deployment manifest schema"));
        }
        if self.bundle_id.trim().is_empty()
            || self.robot_name.trim().is_empty()
            || self.bundle_version == 0
        {
            return Err(err("invalid bundle_id, robot_name, or bundle_version"));
        }
        if self.verification_policy == VerificationPolicy::HashOnly {
            return Err(err(
                "signed deployment manifest requires ed25519 or hybrid_required policy",
            ));
        }
        if self.artifacts.is_empty() {
            return Err(err("deployment manifest must list at least one artifact"));
        }
        let mut seen = BTreeSet::new();
        let mut has_ron = false;
        for a in &self.artifacts {
            validate_bundle_rel_path(&a.path)?;
            if !seen.insert(a.path.as_str()) {
                return Err(err("duplicate artifact path in manifest"));
            }
            if a.kind == BundleArtifactKind::CopperConfig {
                has_ron = true;
            }
        }
        if !has_ron {
            return Err(err(
                "deployment manifest must include a copper_config artifact (e.g. copperconfig.ron)",
            ));
        }
        Ok(())
    }
}

pub struct SealBundleOptions {
    pub bundle_id: String,
    pub bundle_version: u64,
    pub robot_name: String,
    pub created_at_unix_s: u64,
    pub policy: VerificationPolicy,
    pub max_artifact_bytes: u64,
}

pub fn seal_deployment_directory(
    dir: &Path,
    signing_key: &HybridSigningKey,
    opts: &SealBundleOptions,
) -> io::Result<DeploymentManifest> {
    if opts.policy == VerificationPolicy::HashOnly {
        return Err(err(
            "deployment bundles must be signed with ed25519 or hybrid_required",
        ));
    }
    let mut rel_paths = Vec::new();
    collect_bundle_files(dir, dir, &mut rel_paths)?;
    rel_paths.sort();

    let mut artifacts = Vec::new();
    for rel in rel_paths {
        if is_manifest_meta_file(&rel) {
            continue;
        }
        validate_bundle_rel_path(&rel)?;
        let bytes = read_bounded_regular_file_no_symlink(&dir.join(&rel), opts.max_artifact_bytes)?;
        artifacts.push(BundleArtifact {
            kind: BundleArtifactKind::infer_from_path(&rel),
            path: rel,
            sha384: Sha384Digest::from_bytes(&bytes),
            size_bytes: bytes.len() as u64,
        });
    }

    let manifest = DeploymentManifest {
        schema: DEPLOYMENT_MANIFEST_SCHEMA.to_string(),
        bundle_id: opts.bundle_id.clone(),
        bundle_version: opts.bundle_version,
        created_at_unix_s: opts.created_at_unix_s,
        signer_key_id: signing_key.key_id(),
        verification_policy: opts.policy,
        robot_name: opts.robot_name.clone(),
        artifacts,
    };
    manifest.validate()?;
    let manifest_json = serde_json::to_string_pretty(&manifest)
        .map_err(|e| err(format!("failed to serialize manifest.json: {e}")))?;
    let manifest_bytes = manifest_json.as_bytes();
    fs::write(dir.join(MANIFEST_FILE), manifest_bytes)?;
    fs::write(
        dir.join(MANIFEST_ED25519_FILE),
        signing_key.sign_raw_ed25519_bytes(manifest_bytes),
    )?;
    let pq_path = dir.join(MANIFEST_ML_DSA_65_FILE);
    match manifest.verification_policy {
        VerificationPolicy::HybridRequired => {
            fs::write(
                pq_path,
                signing_key.sign_raw_ml_dsa_65_bytes(manifest_bytes),
            )?;
        }
        VerificationPolicy::Ed25519 => {
            if pq_path.exists() {
                let _ = fs::remove_file(pq_path);
            }
        }
        VerificationPolicy::HashOnly => unreachable!(),
    }
    let cosigs_path = dir.join(MANIFEST_COSIGS_FILE);
    if cosigs_path.exists() {
        let _ = fs::remove_file(cosigs_path);
    }
    Ok(manifest)
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ManifestCosignatures {
    pub schema: String,
    pub manifest_sha384: Sha384Digest,
    pub signatures: Vec<HybridSignature>,
}

pub fn cosign_deployment_directory(
    dir: &Path,
    signing_key: &HybridSigningKey,
) -> io::Result<usize> {
    let manifest_bytes =
        read_bounded_regular_file_no_symlink(&dir.join(MANIFEST_FILE), 4 * 1024 * 1024)?;
    let manifest_sha384 = Sha384Digest::from_bytes(&manifest_bytes);
    let manifest: DeploymentManifest = serde_json::from_slice(&manifest_bytes)
        .map_err(|e| err(format!("invalid manifest.json: {e}")))?;
    manifest.validate()?;

    let key_id = signing_key.key_id();
    if manifest.signer_key_id.ct_matches(&key_id) {
        return Err(err(
            "cosigner key_id is already the primary manifest signer",
        ));
    }

    let cosigs_path = dir.join(MANIFEST_COSIGS_FILE);
    let mut cosigs = if cosigs_path.exists() {
        let bytes = read_bounded_regular_file_no_symlink(&cosigs_path, 4 * 1024 * 1024)?;
        let existing: ManifestCosignatures = serde_json::from_slice(&bytes)
            .map_err(|e| err(format!("invalid manifest.sigs.json: {e}")))?;
        if existing.schema != MANIFEST_COSIGS_SCHEMA {
            return Err(err("unsupported manifest.sigs.json schema"));
        }
        if !existing.manifest_sha384.ct_matches(&manifest_sha384) {
            return Err(err(
                "manifest.sigs.json digest does not match current manifest.json",
            ));
        }
        if existing
            .signatures
            .iter()
            .any(|s| s.key_id.ct_matches(&key_id))
        {
            return Err(err("duplicate cosigner key_id in manifest.sigs.json"));
        }
        existing
    } else {
        ManifestCosignatures {
            schema: MANIFEST_COSIGS_SCHEMA.to_string(),
            manifest_sha384,
            signatures: Vec::new(),
        }
    };

    let sig = signing_key.sign_raw(&manifest_bytes, manifest.verification_policy)?;
    cosigs.signatures.push(sig);
    let json = serde_json::to_string_pretty(&cosigs)
        .map_err(|e| err(format!("failed to serialize manifest.sigs.json: {e}")))?;
    fs::write(&cosigs_path, json)?;
    Ok(1 + cosigs.signatures.len())
}

pub struct VerifyBundleOptions {
    pub min_bundle_version: u64,
    pub min_deployment_signatures: u8,
    pub now_unix_s: Option<u64>,
    pub allow_extra_files: bool,
    pub max_artifact_bytes: u64,
}

pub fn verify_deployment_directory(
    dir: &Path,
    trust_store: &TrustStore,
    opts: &VerifyBundleOptions,
) -> io::Result<(DeploymentManifest, Sha384Digest, usize)> {
    trust_store.validate()?;
    if opts.min_deployment_signatures == 0 {
        return Err(err("min_deployment_signatures must be >= 1"));
    }
    let manifest_bytes =
        read_bounded_regular_file_no_symlink(&dir.join(MANIFEST_FILE), 4 * 1024 * 1024)?;
    let manifest_digest = Sha384Digest::from_bytes(&manifest_bytes);
    let manifest: DeploymentManifest = serde_json::from_slice(&manifest_bytes)
        .map_err(|e| err(format!("invalid manifest.json: {e}")))?;
    manifest.validate()?;

    trust_store.enforce_policy(manifest.verification_policy)?;
    trust_store.enforce_bundle_version(manifest.bundle_version, opts.min_bundle_version)?;
    let trusted = trust_store.lookup_active_key(
        manifest.signer_key_id,
        KeyRole::Deployment,
        opts.now_unix_s,
    )?;

    let ed_path = dir.join(MANIFEST_ED25519_FILE);
    let pq_path = dir.join(MANIFEST_ML_DSA_65_FILE);
    let ed_sig = if ed_path.exists() {
        let raw = read_bounded_regular_file_no_symlink(&ed_path, 4096)?;
        Some(hex::encode(decode_ed25519_signature_file(&raw)?))
    } else {
        None
    };
    let pq_sig = if pq_path.exists() {
        let raw = read_bounded_regular_file_no_symlink(&pq_path, 16 * 1024)?;
        Some(hex::encode(decode_ml_dsa_65_signature_file(&raw)?))
    } else {
        None
    };
    let sig = HybridSignature {
        key_id: manifest.signer_key_id,
        ed25519: ed_sig,
        ml_dsa_65: pq_sig,
    };
    trusted
        .key
        .verify_raw(&manifest_bytes, &sig, manifest.verification_policy)?;

    let mut seen_signers = BTreeSet::new();
    seen_signers.insert(manifest.signer_key_id);
    let cosigs_path = dir.join(MANIFEST_COSIGS_FILE);
    if cosigs_path.exists() {
        let bytes = read_bounded_regular_file_no_symlink(&cosigs_path, 4 * 1024 * 1024)?;
        let cosigs: ManifestCosignatures = serde_json::from_slice(&bytes)
            .map_err(|e| err(format!("invalid manifest.sigs.json: {e}")))?;
        if cosigs.schema != MANIFEST_COSIGS_SCHEMA {
            return Err(err("unsupported manifest.sigs.json schema"));
        }
        if !cosigs.manifest_sha384.ct_matches(&manifest_digest) {
            return Err(err("manifest.sigs.json digest mismatch"));
        }
        for csig in &cosigs.signatures {
            if !seen_signers.insert(csig.key_id) {
                return Err(err("duplicate deployment signer in manifest.sigs.json"));
            }
            let cosigner =
                trust_store.lookup_active_key(csig.key_id, KeyRole::Deployment, opts.now_unix_s)?;
            cosigner
                .key
                .verify_raw(&manifest_bytes, csig, manifest.verification_policy)?;
        }
    }
    let required_sigs = usize::from(
        trust_store
            .deployment_threshold
            .max(opts.min_deployment_signatures),
    );
    if seen_signers.len() < required_sigs {
        return Err(err(
            "deployment bundle does not meet required signer quorum",
        ));
    }

    let mut declared = BTreeSet::new();
    for artifact in &manifest.artifacts {
        declared.insert(artifact.path.clone());
        let bytes = read_bounded_regular_file_no_symlink(
            &dir.join(&artifact.path),
            opts.max_artifact_bytes,
        )?;
        if bytes.len() as u64 != artifact.size_bytes {
            return Err(err(format!(
                "bundle artifact '{}' size mismatch",
                artifact.path
            )));
        }
        if !Sha384Digest::from_bytes(&bytes).ct_matches(&artifact.sha384) {
            return Err(err(format!(
                "bundle artifact '{}' SHA-384 mismatch",
                artifact.path
            )));
        }
        if artifact.kind == BundleArtifactKind::BuildProvenance {
            let prov: BuildProvenance = serde_json::from_slice(&bytes)
                .map_err(|e| err(format!("invalid build-provenance.json: {e}")))?;
            prov.validate()?;
        }
    }

    if !opts.allow_extra_files {
        let mut on_disk = Vec::new();
        collect_bundle_files(dir, dir, &mut on_disk)?;
        for rel in on_disk {
            if rel == MANIFEST_FILE
                || rel == MANIFEST_ED25519_FILE
                || rel == MANIFEST_COSIGS_FILE
                || (rel == MANIFEST_ML_DSA_65_FILE
                    && manifest.verification_policy == VerificationPolicy::HybridRequired)
            {
                continue;
            }
            if !declared.contains(&rel) {
                return Err(err(format!(
                    "unauthenticated extra file '{rel}' inside deployment bundle"
                )));
            }
        }
    }

    Ok((manifest, manifest_digest, seen_signers.len()))
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LogChainHead {
    pub sequence: u64,
    pub tip_digest: Sha384Digest,
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LogSegmentHeader {
    pub sequence: u64,
    pub prev_digest: Sha384Digest,
    pub payload_digest: Sha384Digest,
    pub config_digest: Sha384Digest,
    pub robot_description_digest: Sha384Digest,
    pub build_digest: Sha384Digest,
    pub bundle_digest: Sha384Digest,
    pub model_identity: Option<ArtifactIdentity>,
    pub first_cycle: u64,
    pub last_cycle: u64,
    pub first_time_ns: u64,
    pub last_time_ns: u64,
}

impl LogSegmentHeader {
    pub fn validate(&self) -> io::Result<()> {
        if self.sequence == 0 {
            return Err(err("log segment sequence must be >= 1"));
        }
        if self.sequence == 1 && !self.prev_digest.is_zero() {
            return Err(err("first log segment must have zero prev_digest"));
        }
        if self.sequence > 1 && self.prev_digest.is_zero() {
            return Err(err(
                "non-initial log segment must reference previous digest",
            ));
        }
        if self.last_cycle < self.first_cycle || self.last_time_ns < self.first_time_ns {
            return Err(err("invalid log segment cycle or timestamp range"));
        }
        Ok(())
    }

    pub fn chain_digest(&self) -> Sha384Digest {
        let mut h = DomainHasher::new(LOG_SEGMENT_DOMAIN);
        h.update_u64(self.sequence);
        h.update(&self.prev_digest.0);
        h.update(&self.payload_digest.0);
        h.update(&self.config_digest.0);
        h.update(&self.robot_description_digest.0);
        h.update(&self.build_digest.0);
        h.update(&self.bundle_digest.0);
        match self.model_identity {
            Some(id) => {
                h.update_u8(1);
                h.update(&id.sha384.0);
                h.update_u8(id.verification.tag());
                match id.signer_key_id {
                    Some(k) => {
                        h.update_u8(1);
                        h.update(&k.0);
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

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LogSegmentRecord {
    pub header: LogSegmentHeader,
    pub chain_digest: Sha384Digest,
    pub verification_policy: VerificationPolicy,
    pub signature: HybridSignature,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LogCheckpoint {
    pub schema: String,
    pub checkpoint_id: u64,
    pub head: LogChainHead,
    pub recorded_at_unix_s: u64,
    pub bundle_digest: Sha384Digest,
    pub verification_policy: VerificationPolicy,
    pub signature: HybridSignature,
}

impl LogCheckpoint {
    pub fn verify(&self, trust_store: &TrustStore, now_unix_s: Option<u64>) -> io::Result<()> {
        if self.schema != LOG_CHECKPOINT_SCHEMA
            || self.checkpoint_id == 0
            || self.head.sequence == 0
        {
            return Err(err("invalid log checkpoint header"));
        }
        trust_store.enforce_policy(self.verification_policy)?;
        let mut h = DomainHasher::new(LOG_CHECKPOINT_SCHEMA.as_bytes());
        h.update_u64(self.checkpoint_id);
        h.update_u64(self.head.sequence);
        h.update(&self.head.tip_digest.0);
        h.update_u64(self.recorded_at_unix_s);
        h.update(&self.bundle_digest.0);
        let digest = h.finalize();
        let trusted =
            trust_store.lookup_active_key(self.signature.key_id, KeyRole::Audit, now_unix_s)?;
        trusted.key.verify_domain(
            LOG_CHECKPOINT_SCHEMA,
            &digest.0,
            &self.signature,
            self.verification_policy,
        )
    }
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct KeyframeSeal {
    pub keyframe_digest: Sha384Digest,
    pub cycle: u64,
    pub time_ns: u64,
    pub chain_head: LogChainHead,
    pub config_digest: Sha384Digest,
    pub model_identity: Option<ArtifactIdentity>,
}

impl KeyframeSeal {
    pub fn seal_digest(&self) -> Sha384Digest {
        let mut h = DomainHasher::new(KEYFRAME_SEAL_DOMAIN);
        h.update(&self.keyframe_digest.0);
        h.update_u64(self.cycle);
        h.update_u64(self.time_ns);
        h.update_u64(self.chain_head.sequence);
        h.update(&self.chain_head.tip_digest.0);
        h.update(&self.config_digest.0);
        match self.model_identity {
            Some(id) => {
                h.update_u8(1);
                h.update(&id.sha384.0);
                h.update_u8(id.verification.tag());
                match id.signer_key_id {
                    Some(k) => {
                        h.update_u8(1);
                        h.update(&k.0);
                    }
                    None => h.update_u8(0),
                }
            }
            None => h.update_u8(0),
        }
        h.finalize()
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedKeyframe {
    pub seal: KeyframeSeal,
    pub verification_policy: VerificationPolicy,
    pub signature: HybridSignature,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LogArchive {
    pub schema: String,
    pub segments: Vec<LogSegmentRecord>,
    #[serde(default)]
    pub keyframes: Vec<SignedKeyframe>,
}

impl LogArchive {
    pub fn verify(
        &self,
        trust_store: &TrustStore,
        checkpoints: &[LogCheckpoint],
        now_unix_s: Option<u64>,
    ) -> io::Result<LogChainHead> {
        trust_store.validate()?;
        if self.schema != LOG_ARCHIVE_SCHEMA {
            return Err(err("unsupported log archive schema"));
        }
        let mut head = LogChainHead::default();
        let mut last_cycle: Option<u64> = None;
        let mut last_time_ns: Option<u64> = None;
        for seg in &self.segments {
            seg.header.validate()?;
            trust_store.enforce_policy(seg.verification_policy)?;
            let expected_seq = head
                .sequence
                .checked_add(1)
                .ok_or_else(|| err("log sequence overflow"))?;
            if seg.header.sequence != expected_seq
                || !seg.header.prev_digest.ct_matches(&head.tip_digest)
            {
                return Err(err("log archive hash chain broken"));
            }
            if last_cycle.is_some_and(|c| seg.header.first_cycle <= c)
                || last_time_ns.is_some_and(|t| seg.header.first_time_ns < t)
            {
                return Err(err("log archive cycle or timestamp moved backwards"));
            }
            let expected_digest = seg.header.chain_digest();
            if !expected_digest.ct_matches(&seg.chain_digest) {
                return Err(err("log segment chain_digest mismatch"));
            }
            let trusted =
                trust_store.lookup_active_key(seg.signature.key_id, KeyRole::Audit, now_unix_s)?;
            trusted.key.verify_domain(
                LOG_SEGMENT_SIGNATURE_DOMAIN,
                &seg.chain_digest.0,
                &seg.signature,
                seg.verification_policy,
            )?;
            head = LogChainHead {
                sequence: seg.header.sequence,
                tip_digest: expected_digest,
            };
            last_cycle = Some(seg.header.last_cycle);
            last_time_ns = Some(seg.header.last_time_ns);
        }

        for cp in checkpoints {
            cp.verify(trust_store, now_unix_s)?;
            let idx = usize::try_from(cp.head.sequence)
                .ok()
                .and_then(|s| s.checked_sub(1))
                .ok_or_else(|| err("checkpoint sequence out of range"))?;
            let matched = self
                .segments
                .get(idx)
                .ok_or_else(|| err("log archive truncated before external checkpoint"))?;
            if !matched.chain_digest.ct_matches(&cp.head.tip_digest) {
                return Err(err("log archive diverges from external checkpoint"));
            }
            if !cp.bundle_digest.is_zero()
                && !matched.header.bundle_digest.ct_matches(&cp.bundle_digest)
            {
                return Err(err("log checkpoint bundle_digest disagrees with archive"));
            }
        }

        for kf in &self.keyframes {
            trust_store.enforce_policy(kf.verification_policy)?;
            let trusted =
                trust_store.lookup_active_key(kf.signature.key_id, KeyRole::Audit, now_unix_s)?;
            trusted.key.verify_domain(
                KEYFRAME_SIGNATURE_DOMAIN,
                &kf.seal.seal_digest().0,
                &kf.signature,
                kf.verification_policy,
            )?;
            if kf.seal.chain_head.sequence > 0 {
                let idx = usize::try_from(kf.seal.chain_head.sequence - 1)
                    .map_err(|_| err("keyframe chain sequence invalid"))?;
                let seg = self
                    .segments
                    .get(idx)
                    .ok_or_else(|| err("keyframe references missing segment"))?;
                if !seg.chain_digest.ct_matches(&kf.seal.chain_head.tip_digest) {
                    return Err(err("keyframe chain_head digest mismatch"));
                }
            }
        }

        Ok(head)
    }
}

pub fn decode_ed25519_signature_file(raw: &[u8]) -> io::Result<[u8; ED25519_SIGNATURE_LEN]> {
    if raw.len() == ED25519_SIGNATURE_LEN {
        let mut out = [0u8; ED25519_SIGNATURE_LEN];
        out.copy_from_slice(raw);
        return Ok(out);
    }
    let text = std::str::from_utf8(raw).map_err(|_| err("invalid Ed25519 signature file"))?;
    decode_fixed_hex::<ED25519_SIGNATURE_LEN>(text, "invalid Ed25519 signature hex")
}

pub fn decode_ml_dsa_65_signature_file(raw: &[u8]) -> io::Result<Vec<u8>> {
    if raw.len() == ML_DSA_65_SIGNATURE_LEN {
        return Ok(raw.to_vec());
    }
    let text = std::str::from_utf8(raw).map_err(|_| err("invalid ML-DSA-65 signature file"))?;
    let mut out = vec![0u8; ML_DSA_65_SIGNATURE_LEN];
    hex::decode_to_slice(text.trim(), &mut out)
        .map_err(|_| err("invalid ML-DSA-65 signature hex"))?;
    Ok(out)
}

pub fn read_bounded_regular_file(path: &Path, limit: u64) -> io::Result<Vec<u8>> {
    let check = |meta: fs::Metadata| {
        if !meta.is_file() || meta.len() > limit {
            return Err(err(format!(
                "{}: expected regular file within {limit} bytes",
                path.display()
            )));
        }
        Ok(())
    };
    check(path.metadata()?)?;
    read_handle_bounded(path, limit, check)
}

pub fn read_bounded_regular_file_no_symlink(path: &Path, limit: u64) -> io::Result<Vec<u8>> {
    let sym = fs::symlink_metadata(path)?;
    if sym.file_type().is_symlink() {
        return Err(err(format!(
            "{}: symbolic links are rejected",
            path.display()
        )));
    }
    if !sym.is_file() || sym.len() > limit {
        return Err(err(format!(
            "{}: expected regular file within {limit} bytes",
            path.display()
        )));
    }
    read_handle_bounded(path, limit, |meta| {
        if !meta.is_file() || meta.len() > limit {
            return Err(err("expected regular file within byte limit"));
        }
        Ok(())
    })
}

fn read_handle_bounded(
    path: &Path,
    limit: u64,
    check: impl Fn(fs::Metadata) -> io::Result<()>,
) -> io::Result<Vec<u8>> {
    let file = File::open(path)?;
    check(file.metadata()?)?;
    let mut bytes = Vec::new();
    file.take(limit + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > limit {
        return Err(err(format!(
            "{}: file exceeded {limit} bytes",
            path.display()
        )));
    }
    Ok(bytes)
}

fn verify_ed25519_hex(pub_hex: &str, sig_hex: &str, bytes: &[u8]) -> io::Result<()> {
    let key = decode_fixed_hex::<ED25519_PUBLIC_KEY_LEN>(pub_hex, "invalid Ed25519 public key")?;
    let sig = decode_fixed_hex::<ED25519_SIGNATURE_LEN>(sig_hex, "invalid Ed25519 signature")?;
    Ed25519VerifyingKey::from_bytes(&key)
        .and_then(|vk| vk.verify_strict(bytes, &Ed25519Sig::from_bytes(&sig)))
        .map_err(|_| err("Ed25519 signature verification failed"))
}

fn verify_ml_dsa_65_hex(pub_hex: &str, sig_hex: &str, bytes: &[u8]) -> io::Result<()> {
    let mut key = EncodedVerifyingKey::<MlDsa65>::default();
    let mut sig = EncodedSignature::<MlDsa65>::default();
    hex::decode_to_slice(pub_hex.trim(), &mut key)
        .map_err(|_| err("invalid ML-DSA-65 public key hex"))?;
    hex::decode_to_slice(sig_hex.trim(), &mut sig)
        .map_err(|_| err("invalid ML-DSA-65 signature hex"))?;
    let signature = MlDsaSignature::<MlDsa65>::decode(&sig)
        .ok_or_else(|| err("invalid ML-DSA-65 signature encoding"))?;
    MlDsaVerifyingKey::<MlDsa65>::decode(&key)
        .verify(bytes, &signature)
        .map_err(|_| err("ML-DSA-65 signature verification failed"))
}

fn domain_frame(domain: &str, data: &[u8]) -> Vec<u8> {
    let mut framed = Vec::with_capacity(domain.len() + 1 + data.len());
    framed.extend_from_slice(domain.as_bytes());
    framed.push(0);
    framed.extend_from_slice(data);
    framed
}

fn decode_fixed_hex<const LEN: usize>(input: &str, msg: &str) -> io::Result<[u8; LEN]> {
    let mut out = [0u8; LEN];
    hex::decode_to_slice(input.trim(), &mut out).map_err(|_| err(msg))?;
    Ok(out)
}

fn is_manifest_meta_file(rel: &str) -> bool {
    matches!(
        rel,
        MANIFEST_FILE | MANIFEST_ED25519_FILE | MANIFEST_ML_DSA_65_FILE | MANIFEST_COSIGS_FILE
    )
}

fn validate_bundle_rel_path(rel_path: &str) -> io::Result<()> {
    if rel_path.is_empty()
        || rel_path.contains('\0')
        || rel_path.contains('\\')
        || rel_path.starts_with('/')
        || rel_path.ends_with('/')
        || is_manifest_meta_file(rel_path)
    {
        return Err(err(format!("invalid bundle artifact path '{rel_path}'")));
    }
    let mut saw_normal = false;
    for c in Path::new(rel_path).components() {
        match c {
            Component::Normal(_) => saw_normal = true,
            _ => return Err(err(format!("unsafe bundle artifact path '{rel_path}'"))),
        }
    }
    if !saw_normal {
        return Err(err("empty artifact path"));
    }
    Ok(())
}

fn collect_bundle_files(root: &Path, current: &Path, out: &mut Vec<String>) -> io::Result<()> {
    for entry in fs::read_dir(current)? {
        let entry = entry?;
        let path = entry.path();
        let meta = fs::symlink_metadata(&path)?;
        if meta.file_type().is_symlink() {
            return Err(err("symlinks are forbidden inside deployment bundles"));
        }
        if meta.is_dir() {
            collect_bundle_files(root, &path, out)?;
        } else if meta.is_file() {
            let rel = path
                .strip_prefix(root)
                .map_err(|_| err("bundle entry escaped root directory"))?;
            let rel_str = rel
                .to_str()
                .ok_or_else(|| err("non-UTF-8 filename inside deployment bundle"))?;
            out.push(rel_str.replace('\\', "/"));
        } else {
            return Err(err("non-regular file forbidden inside deployment bundle"));
        }
    }
    Ok(())
}

#[cfg(test)]
mod compatibility_tests {
    use super::*;

    #[test]
    fn verify_pre_quorum_and_explicit_v1_signatures() {
        let sk = HybridSigningKey::from_seeds([1; 32], [2; 32]);
        let roots = [sk.verifying_key()];
        let store = TrustStore::new(
            sk.verifying_key(),
            "root",
            VerificationPolicy::HybridRequired,
            1,
        )
        .unwrap();
        let mut signed = store.sign_with_root(&sk).unwrap();
        let current = serde_json::to_string(&store).unwrap();
        let fields = r#""root_threshold":1,"deployment_threshold":1,"#;
        assert!(current.contains(fields));
        signed.verify_with_roots(&roots, 1).unwrap();
        let old = current.replacen(fields, "", 1);
        signed.root_signature = sk
            .sign_domain(
                TRUST_STORE_DOMAIN,
                old.as_bytes(),
                VerificationPolicy::HybridRequired,
            )
            .unwrap();
        let wire = serde_json::to_string(&signed)
            .unwrap()
            .replacen(fields, "", 1);
        let mut decoded: SignedTrustStore = serde_json::from_str(&wire).unwrap();
        decoded.verify_with_roots(&roots, 1).unwrap();
        assert!(
            decoded
                .verify_with_roots_and_threshold(&roots, 1, 2)
                .is_err()
        );
        decoded.store.store_version += 1;
        assert!(decoded.verify_with_roots(&roots, 1).is_err());
    }
}
