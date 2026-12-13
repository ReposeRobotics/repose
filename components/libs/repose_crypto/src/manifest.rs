//! Signed robot deployment bundles binding RON config, URDF/SRDF, calibration, ONNX policy, and build provenance.

use crate::digest::CuSha384Digest;
use crate::digest::CuSha384Hasher;
use crate::identity::CuArtifactIdentity;
use crate::identity::CuKeyId;
use crate::identity::CuKeyRole;
use crate::identity::CuVerificationPolicy;
use crate::signature::CuHybridSignature;
use crate::signature::CuHybridSigningKey;
use crate::signature::decode_ed25519_signature_file;
use crate::signature::decode_ml_dsa_65_signature_file;
use crate::trust_store::CuTrustStore;
use crate::verification::DEFAULT_MAX_ARTIFACT_BYTES;
use crate::verification::read_bounded_regular_file_no_symlink;
use crate::verification::validate_byte_limit;
use cu29::prelude::*;
use serde::Deserialize;
use serde::Serialize;
use std::collections::BTreeMap;
use std::collections::BTreeSet;
use std::fs;
use std::path::Component;
use std::path::Path;
use std::path::PathBuf;

/// Schema tag for [`CuDeploymentManifest`] (`manifest.json`).
pub const DEPLOYMENT_MANIFEST_SCHEMA: &str = "repose.deployment-manifest.v1";
/// Schema tag for [`CuBuildProvenance`] (`build-provenance.json`).
pub const BUILD_PROVENANCE_SCHEMA: &str = "repose.build-provenance.v1";
/// Canonical manifest filename inside a deployment bundle directory.
pub const MANIFEST_FILE: &str = "manifest.json";
/// Detached Ed25519 signature filename over `manifest.json`.
pub const MANIFEST_ED25519_FILE: &str = "manifest.ed25519";
/// Detached ML-DSA-65 signature filename over `manifest.json`.
pub const MANIFEST_ML_DSA_65_FILE: &str = "manifest.ml-dsa-65";
/// Optional co-signature sidecar filename over `manifest.json` for M-of-N deployment quorums.
pub const MANIFEST_COSIGS_FILE: &str = "manifest.sigs.json";
/// Schema tag for [`CuManifestCosignatures`] (`manifest.sigs.json`).
pub const MANIFEST_COSIGS_SCHEMA: &str = "repose.manifest-cosignatures.v1";

const ROBOT_DESC_DOMAIN: &[u8] = b"repose.robot-description.v1";

/// Optional co-signature sidecar (`manifest.sigs.json`) holding additional distinct
/// [`CuKeyRole::Deployment`] hybrid signatures over the exact `manifest.json` bytes.
///
/// Absent for default single-signer (`1`-of-`1`) bundles.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuManifestCosignatures {
    /// Schema tag (`repose.manifest-cosignatures.v1`).
    pub schema: String,
    /// Exact SHA-384 digest of `manifest.json` that every co-signature covers.
    pub manifest_sha384: CuSha384Digest,
    /// Distinct deployment co-signatures over the raw `manifest.json` bytes.
    pub signatures: Vec<CuHybridSignature>,
}

/// Appends a distinct [`CuKeyRole::Deployment`] co-signature over `dir/manifest.json`
/// into `dir/manifest.sigs.json` for M-of-N quorum verification.
///
/// Rejects duplicate signers (including the primary `manifest.signer_key_id`) and
/// returns the total number of distinct signatures now attached (`1 + cosigs.len()`).
pub fn cosign_deployment_bundle(dir: &Path, signing_key: &CuHybridSigningKey) -> CuResult<usize> {
    let manifest_bytes =
        read_bounded_regular_file_no_symlink(&dir.join(MANIFEST_FILE), 4 * 1024 * 1024)?;
    let manifest_sha384 = CuSha384Digest::from_bytes(&manifest_bytes);
    let manifest: CuDeploymentManifest = serde_json::from_slice(&manifest_bytes)
        .map_err(|e| CuError::new_with_cause("repose-crypto: invalid manifest.json", e))?;
    manifest.validate()?;

    let key_id = signing_key.key_id();
    if manifest.signer_key_id.ct_matches(&key_id) {
        return Err(CuError::from(
            "repose-crypto: cosigner key_id is already the primary manifest signer",
        ));
    }

    let cosigs_path = dir.join(MANIFEST_COSIGS_FILE);
    let mut cosigs = if cosigs_path.exists() {
        let bytes = read_bounded_regular_file_no_symlink(&cosigs_path, 4 * 1024 * 1024)?;
        let existing: CuManifestCosignatures = serde_json::from_slice(&bytes)
            .map_err(|e| CuError::new_with_cause("repose-crypto: invalid manifest.sigs.json", e))?;
        if existing.schema != MANIFEST_COSIGS_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported manifest.sigs.json schema",
            ));
        }
        if !existing.manifest_sha384.ct_matches(&manifest_sha384) {
            return Err(CuError::from(
                "repose-crypto: manifest.sigs.json digest does not match current manifest.json",
            ));
        }
        if existing
            .signatures
            .iter()
            .any(|s| s.key_id.ct_matches(&key_id))
        {
            return Err(CuError::from(
                "repose-crypto: duplicate cosigner key_id in manifest.sigs.json",
            ));
        }
        existing
    } else {
        CuManifestCosignatures {
            schema: MANIFEST_COSIGS_SCHEMA.to_string(),
            manifest_sha384,
            signatures: Vec::new(),
        }
    };

    let sig = signing_key.sign_raw(&manifest_bytes, manifest.verification_policy)?;
    cosigs.signatures.push(sig);
    let json = serde_json::to_string_pretty(&cosigs).map_err(|e| {
        CuError::new_with_cause("repose-crypto: failed to serialize manifest.sigs.json", e)
    })?;
    fs::write(&cosigs_path, json).map_err(|e| {
        CuError::new_with_cause("repose-crypto: failed to write manifest.sigs.json", e)
    })?;
    Ok(1 + cosigs.signatures.len())
}

/// Role of an artifact covered by a [`CuDeploymentManifest`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Reflect)]
#[serde(rename_all = "snake_case")]
pub enum CuBundleArtifactKind {
    /// Copper RON application graph configuration (`copperconfig.ron`).
    CopperConfig,
    /// URDF robot kinematic/collision/inertial description (`robot.urdf`).
    RobotUrdf,
    /// SRDF semantic groups, named states, and collision exclusions (`robot.srdf`).
    RobotSrdf,
    /// Sensor, hand-eye, or joint-offset calibration data (`calibration.json`).
    Calibration,
    /// Self-contained ONNX policy checkpoint (`policy.onnx`).
    PolicyOnnx,
    /// Software build provenance record (`build-provenance.json`).
    BuildProvenance,
    /// Additional robot-specific artifact covered by the bundle signature.
    Custom,
}

impl CuBundleArtifactKind {
    /// Infers a standard artifact kind from a well-known relative path.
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

/// One authenticated file entry inside a [`CuDeploymentManifest`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuBundleArtifact {
    /// Semantic role of this file in the robot deployment.
    pub kind: CuBundleArtifactKind,
    /// Relative POSIX path inside the deployment directory (no `..` or absolute paths).
    pub path: String,
    /// Exact SHA-384 digest over the file bytes.
    pub sha384: CuSha384Digest,
    /// Exact byte length of the file.
    pub size_bytes: u64,
}

/// Authenticated software build provenance (`build-provenance.json`) shipped inside a deployment bundle.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuBuildProvenance {
    /// Schema tag (`repose.build-provenance.v1`).
    pub schema: String,
    /// Application or binary crate name.
    pub app_name: String,
    /// Application semantic version.
    pub app_version: String,
    /// Repose workspace version compiled into the binary.
    pub repose_version: String,
    /// Full Git commit SHA built from.
    pub git_commit: String,
    /// Whether the build workspace had uncommitted edits.
    pub git_dirty: bool,
    /// Target triple (for example `"aarch64-unknown-linux-gnu"`).
    pub target_triple: String,
    /// Rust compiler version string.
    pub rustc_version: String,
    /// Optional SHA-384 digest of the compiled robot executable.
    #[serde(default)]
    pub binary_sha384: Option<CuSha384Digest>,
    /// Build timestamp in Unix epoch seconds.
    pub built_at_unix_s: u64,
}

impl CuBuildProvenance {
    /// Validates required provenance fields and schema tag.
    pub fn validate(&self) -> CuResult<()> {
        if self.schema != BUILD_PROVENANCE_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported build provenance schema",
            ));
        }
        if self.app_name.trim().is_empty()
            || self.app_version.trim().is_empty()
            || self.repose_version.trim().is_empty()
            || self.git_commit.trim().is_empty()
        {
            return Err(CuError::from(
                "repose-crypto: build provenance requires app_name, app_version, repose_version, and git_commit",
            ));
        }
        Ok(())
    }

    /// Serializes the build provenance as canonical pretty JSON.
    pub fn to_json_pretty(&self) -> CuResult<String> {
        self.validate()?;
        serde_json::to_string_pretty(self).map_err(|e| {
            CuError::new_with_cause("repose-crypto: failed to serialize build provenance", e)
        })
    }
}

/// Complete deployment manifest (`manifest.json`) binding every runtime artifact
/// into one versioned, signed robot configuration.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuDeploymentManifest {
    /// Schema tag (`repose.deployment-manifest.v1`).
    pub schema: String,
    /// Logical identifier for this deployment configuration.
    pub bundle_id: String,
    /// Monotonic anti-rollback deployment version (`>= 1`).
    pub bundle_version: u64,
    /// Creation timestamp in Unix epoch seconds.
    pub created_at_unix_s: u64,
    /// Trusted [`CuKeyRole::Deployment`] key identifier that signed `manifest.json`.
    pub signer_key_id: CuKeyId,
    /// Signature verification policy required for this manifest.
    pub verification_policy: CuVerificationPolicy,
    /// Target robot platform or cell identifier.
    pub robot_name: String,
    /// Deterministic, path-sorted list of all files authenticated by this manifest.
    pub artifacts: Vec<CuBundleArtifact>,
}

impl CuDeploymentManifest {
    /// Validates manifest schema, version, policy, unique safe relative paths,
    /// and presence of a `CopperConfig` artifact.
    pub fn validate(&self) -> CuResult<()> {
        if self.schema != DEPLOYMENT_MANIFEST_SCHEMA {
            return Err(CuError::from(
                "repose-crypto: unsupported deployment manifest schema",
            ));
        }
        if self.bundle_id.trim().is_empty() {
            return Err(CuError::from(
                "repose-crypto: deployment manifest bundle_id must not be empty",
            ));
        }
        if self.robot_name.trim().is_empty() {
            return Err(CuError::from(
                "repose-crypto: deployment manifest robot_name must not be empty",
            ));
        }
        if self.bundle_version == 0 {
            return Err(CuError::from(
                "repose-crypto: deployment manifest bundle_version must be >= 1",
            ));
        }
        if self.verification_policy == CuVerificationPolicy::HashOnly {
            return Err(CuError::from(
                "repose-crypto: signed deployment manifest requires ed25519 or hybrid_required policy",
            ));
        }
        if self.artifacts.is_empty() {
            return Err(CuError::from(
                "repose-crypto: deployment manifest must list at least one artifact",
            ));
        }

        let mut seen_paths = BTreeSet::new();
        let mut has_copper_config = false;
        for artifact in &self.artifacts {
            validate_bundle_rel_path(&artifact.path)?;
            if !seen_paths.insert(artifact.path.as_str()) {
                return Err(CuError::from(
                    "repose-crypto: duplicate artifact path in deployment manifest",
                ));
            }
            if artifact.kind == CuBundleArtifactKind::CopperConfig {
                has_copper_config = true;
            }
        }
        if !has_copper_config {
            return Err(CuError::from(
                "repose-crypto: deployment manifest must include a copper_config artifact",
            ));
        }
        Ok(())
    }

    /// Finds the first artifact matching `kind`.
    pub fn artifact_of_kind(&self, kind: CuBundleArtifactKind) -> Option<&CuBundleArtifact> {
        self.artifacts.iter().find(|a| a.kind == kind)
    }

    /// Finds an artifact by exact relative path.
    pub fn artifact_by_path(&self, rel_path: &str) -> Option<&CuBundleArtifact> {
        self.artifacts.iter().find(|a| a.path == rel_path)
    }
}

/// Parameters for sealing an existing deployment directory with
/// [`CuDeploymentBundleBuilder::seal_existing_directory`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(default, deny_unknown_fields)]
pub struct CuBundleSealParams {
    /// Logical identifier for this deployment configuration (required).
    pub bundle_id: String,
    /// Monotonic anti-rollback deployment version (`>= 1`).
    pub bundle_version: u64,
    /// Target robot platform or cell identifier (required).
    pub robot_name: String,
    /// Creation timestamp in Unix epoch seconds.
    pub created_at_unix_s: u64,
    /// Signature policy applied to `manifest.json` (defaults to `hybrid_required`).
    pub verification_policy: CuVerificationPolicy,
    /// Maximum regular file size per artifact (default 256 MiB).
    pub max_artifact_bytes: u64,
}

impl Default for CuBundleSealParams {
    fn default() -> Self {
        Self {
            bundle_id: String::new(),
            bundle_version: 1,
            robot_name: String::new(),
            created_at_unix_s: 0,
            verification_policy: CuVerificationPolicy::HybridRequired,
            max_artifact_bytes: DEFAULT_MAX_ARTIFACT_BYTES,
        }
    }
}

impl CuBundleSealParams {
    /// Validates bundle metadata, policy, and artifact size bounds.
    pub fn validate(&self) -> CuResult<()> {
        validate_byte_limit(self.max_artifact_bytes)?;
        if self.bundle_id.trim().is_empty() {
            return Err(CuError::from("repose-crypto: bundle_id must not be empty"));
        }
        if self.robot_name.trim().is_empty() {
            return Err(CuError::from("repose-crypto: robot_name must not be empty"));
        }
        if self.bundle_version == 0 {
            return Err(CuError::from("repose-crypto: bundle_version must be >= 1"));
        }
        if self.verification_policy == CuVerificationPolicy::HashOnly {
            return Err(CuError::from(
                "repose-crypto: deployment bundles must be signed with ed25519 or hybrid_required",
            ));
        }
        Ok(())
    }
}

/// Parameters controlling startup verification of a signed robot deployment bundle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Reflect)]
#[serde(default, deny_unknown_fields)]
pub struct CuBundleVerifyParams {
    /// Minimum verification policy required locally (combined with trust store floor).
    pub minimum_verification: CuVerificationPolicy,
    /// Local anti-rollback bundle version floor (combined with trust store floor).
    pub min_bundle_version: u64,
    /// Minimum distinct active `Deployment` signatures required (default `1`; combined with trust store `deployment_threshold`).
    pub min_deployment_signatures: u8,
    /// Maximum allowed regular file size per artifact (default 256 MiB).
    pub max_artifact_bytes: u64,
    /// Optional current Unix timestamp (seconds) for checking key validity windows.
    pub now_unix_s: Option<u64>,
    /// Whether unauthenticated extra files are permitted inside the bundle directory (default `false`).
    pub allow_extra_files: bool,
}

impl Default for CuBundleVerifyParams {
    fn default() -> Self {
        Self {
            minimum_verification: CuVerificationPolicy::HybridRequired,
            min_bundle_version: 1,
            min_deployment_signatures: 1,
            max_artifact_bytes: DEFAULT_MAX_ARTIFACT_BYTES,
            now_unix_s: None,
            allow_extra_files: false,
        }
    }
}

impl CuBundleVerifyParams {
    /// Validates verification limits and floors.
    pub fn validate(&self) -> CuResult<()> {
        validate_byte_limit(self.max_artifact_bytes)?;
        if self.min_bundle_version == 0 {
            return Err(CuError::from(
                "repose-crypto: bundle verification min_bundle_version must be >= 1",
            ));
        }
        if self.min_deployment_signatures == 0 {
            return Err(CuError::from(
                "repose-crypto: bundle verification min_deployment_signatures must be >= 1",
            ));
        }
        Ok(())
    }
}

/// Builder that assembles and hybrid-signs a complete `deployment/` directory.
///
/// Writes `manifest.json`, `manifest.ed25519`, and (for [`CuVerificationPolicy::HybridRequired`])
/// `manifest.ml-dsa-65` alongside all bundle artifacts.
#[derive(Debug, Clone)]
pub struct CuDeploymentBundleBuilder {
    bundle_id: String,
    bundle_version: u64,
    created_at_unix_s: u64,
    robot_name: String,
    files: BTreeMap<String, (CuBundleArtifactKind, Vec<u8>)>,
}

impl CuDeploymentBundleBuilder {
    /// Starts a new deployment bundle builder.
    pub fn new(
        bundle_id: impl Into<String>,
        bundle_version: u64,
        robot_name: impl Into<String>,
        created_at_unix_s: u64,
    ) -> CuResult<Self> {
        let bundle_id = bundle_id.into();
        let robot_name = robot_name.into();
        if bundle_id.trim().is_empty() || robot_name.trim().is_empty() || bundle_version == 0 {
            return Err(CuError::from(
                "repose-crypto: invalid bundle_id, robot_name, or bundle_version",
            ));
        }
        Ok(Self {
            bundle_id,
            bundle_version,
            created_at_unix_s,
            robot_name,
            files: BTreeMap::new(),
        })
    }

    /// Adds `copperconfig.ron` bytes to the bundle.
    pub fn with_copper_config(self, bytes: impl Into<Vec<u8>>) -> CuResult<Self> {
        self.with_artifact(
            CuBundleArtifactKind::CopperConfig,
            "copperconfig.ron",
            bytes,
        )
    }

    /// Adds `robot.urdf` bytes to the bundle.
    pub fn with_robot_urdf(self, bytes: impl Into<Vec<u8>>) -> CuResult<Self> {
        self.with_artifact(CuBundleArtifactKind::RobotUrdf, "robot.urdf", bytes)
    }

    /// Adds `robot.srdf` bytes to the bundle.
    pub fn with_robot_srdf(self, bytes: impl Into<Vec<u8>>) -> CuResult<Self> {
        self.with_artifact(CuBundleArtifactKind::RobotSrdf, "robot.srdf", bytes)
    }

    /// Adds `calibration.json` bytes to the bundle.
    pub fn with_calibration(self, bytes: impl Into<Vec<u8>>) -> CuResult<Self> {
        self.with_artifact(CuBundleArtifactKind::Calibration, "calibration.json", bytes)
    }

    /// Adds `policy.onnx` bytes to the bundle.
    pub fn with_policy_onnx(self, bytes: impl Into<Vec<u8>>) -> CuResult<Self> {
        self.with_artifact(CuBundleArtifactKind::PolicyOnnx, "policy.onnx", bytes)
    }

    /// Adds a validated [`CuBuildProvenance`] serialized as `build-provenance.json`.
    pub fn with_build_provenance(self, provenance: &CuBuildProvenance) -> CuResult<Self> {
        let json = provenance.to_json_pretty()?;
        self.with_artifact(
            CuBundleArtifactKind::BuildProvenance,
            "build-provenance.json",
            json.into_bytes(),
        )
    }

    /// Adds an arbitrary artifact at relative `path` inside the bundle.
    pub fn with_artifact(
        mut self,
        kind: CuBundleArtifactKind,
        rel_path: impl Into<String>,
        bytes: impl Into<Vec<u8>>,
    ) -> CuResult<Self> {
        let path = rel_path.into();
        validate_bundle_rel_path(&path)?;
        if self.files.contains_key(&path) {
            return Err(CuError::from(
                "repose-crypto: duplicate artifact path in bundle builder",
            ));
        }
        self.files.insert(path, (kind, bytes.into()));
        Ok(self)
    }

    /// Writes every artifact, `manifest.json`, and detached signature file(s) to `dir`.
    pub fn write_and_sign(
        self,
        dir: &Path,
        signing_key: &CuHybridSigningKey,
        policy: CuVerificationPolicy,
    ) -> CuResult<CuDeploymentManifest> {
        if policy == CuVerificationPolicy::HashOnly {
            return Err(CuError::from(
                "repose-crypto: deployment bundles must be signed with ed25519 or hybrid_required",
            ));
        }
        fs::create_dir_all(dir).map_err(|e| {
            CuError::new_with_cause("repose-crypto: cannot create bundle directory", e)
        })?;

        let mut artifacts = Vec::with_capacity(self.files.len());
        for (rel_path, (kind, bytes)) in &self.files {
            let full_path = dir.join(rel_path);
            if let Some(parent) = full_path.parent() {
                fs::create_dir_all(parent).map_err(|e| {
                    CuError::new_with_cause("repose-crypto: cannot create artifact parent dir", e)
                })?;
            }
            fs::write(&full_path, bytes).map_err(|e| {
                CuError::new_with_cause("repose-crypto: failed to write bundle artifact", e)
            })?;
            artifacts.push(CuBundleArtifact {
                kind: *kind,
                path: rel_path.clone(),
                sha384: CuSha384Digest::from_bytes(bytes),
                size_bytes: bytes.len() as u64,
            });
        }

        let manifest = CuDeploymentManifest {
            schema: DEPLOYMENT_MANIFEST_SCHEMA.to_string(),
            bundle_id: self.bundle_id,
            bundle_version: self.bundle_version,
            created_at_unix_s: self.created_at_unix_s,
            signer_key_id: signing_key.key_id(),
            verification_policy: policy,
            robot_name: self.robot_name,
            artifacts,
        };
        write_signed_manifest(dir, &manifest, signing_key)?;
        Ok(manifest)
    }

    /// Scans an existing `dir` of regular files, classifies standard robot artifacts,
    /// and writes signed `manifest.json`, `manifest.ed25519`, and `manifest.ml-dsa-65`.
    pub fn seal_existing_directory(
        dir: &Path,
        signing_key: &CuHybridSigningKey,
        params: &CuBundleSealParams,
    ) -> CuResult<CuDeploymentManifest> {
        params.validate()?;
        let mut rel_paths = Vec::new();
        collect_bundle_files(dir, dir, &mut rel_paths)?;
        rel_paths.sort();

        let mut artifacts = Vec::new();
        for rel in rel_paths {
            if is_manifest_meta_file(&rel) {
                continue;
            }
            validate_bundle_rel_path(&rel)?;
            let bytes =
                read_bounded_regular_file_no_symlink(&dir.join(&rel), params.max_artifact_bytes)?;
            let kind = CuBundleArtifactKind::infer_from_path(&rel);
            artifacts.push(CuBundleArtifact {
                kind,
                path: rel,
                sha384: CuSha384Digest::from_bytes(&bytes),
                size_bytes: bytes.len() as u64,
            });
        }

        let manifest = CuDeploymentManifest {
            schema: DEPLOYMENT_MANIFEST_SCHEMA.to_string(),
            bundle_id: params.bundle_id.clone(),
            bundle_version: params.bundle_version,
            created_at_unix_s: params.created_at_unix_s,
            signer_key_id: signing_key.key_id(),
            verification_policy: params.verification_policy,
            robot_name: params.robot_name.clone(),
            artifacts,
        };
        write_signed_manifest(dir, &manifest, signing_key)?;
        Ok(manifest)
    }
}

/// Verified robot deployment bundle returned after full startup authentication.
#[derive(Debug, Clone)]
pub struct CuVerifiedDeploymentBundle {
    root_dir: PathBuf,
    manifest_digest: CuSha384Digest,
    manifest: CuDeploymentManifest,
    verified_signers: Vec<CuKeyId>,
    max_artifact_bytes: u64,
}

impl CuVerifiedDeploymentBundle {
    /// Verifies a complete deployment bundle directory against `trust_store` and `params`.
    ///
    /// Checks manifest signature(s) under the trust store's anti-downgrade floor,
    /// enforces anti-rollback bundle versioning, rejects revoked/expired/wrong-role
    /// keys, verifies every listed artifact's exact byte size and SHA-384 digest,
    /// rejects symlinks and path traversal, and (by default) rejects extra
    /// unauthenticated files inside `dir`.
    pub fn verify(
        dir: &Path,
        trust_store: &CuTrustStore,
        params: CuBundleVerifyParams,
    ) -> CuResult<Self> {
        params.validate()?;
        trust_store.validate()?;

        let manifest_path = dir.join(MANIFEST_FILE);
        let manifest_bytes = read_bounded_regular_file_no_symlink(&manifest_path, 4 * 1024 * 1024)?;
        let manifest_digest = CuSha384Digest::from_bytes(&manifest_bytes);
        let manifest: CuDeploymentManifest = serde_json::from_slice(&manifest_bytes)
            .map_err(|e| CuError::new_with_cause("repose-crypto: invalid manifest.json", e))?;
        manifest.validate()?;

        // Anti-downgrade: enforce both trust-store floor and caller floor.
        let required_floor = trust_store
            .minimum_verification
            .max(params.minimum_verification);
        if !manifest
            .verification_policy
            .satisfies_minimum(required_floor)
        {
            return Err(CuError::from(
                "repose-crypto: bundle verification_policy violates anti-downgrade minimum",
            ));
        }

        // Anti-rollback: enforce both trust-store and caller version floors.
        trust_store
            .enforce_bundle_version(manifest.bundle_version, Some(params.min_bundle_version))?;

        // Authorize signer key from trust store (must have Deployment role and be active).
        let trusted = trust_store.lookup_active_key(
            manifest.signer_key_id,
            CuKeyRole::Deployment,
            params.now_unix_s,
        )?;

        // Load detached signature file(s) and enforce strict presence/absence.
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

        let hybrid_sig = CuHybridSignature {
            key_id: manifest.signer_key_id,
            ed25519: ed_sig,
            ml_dsa_65: pq_sig,
        };
        trusted
            .key
            .verify_raw(&manifest_bytes, &hybrid_sig, manifest.verification_policy)?;

        // Track distinct verified deployment signers and verify optional manifest.sigs.json cosignatures.
        let mut verified_signers = vec![manifest.signer_key_id];
        let mut seen_signers = BTreeSet::new();
        seen_signers.insert(manifest.signer_key_id);

        let cosigs_path = dir.join(MANIFEST_COSIGS_FILE);
        if cosigs_path.exists() {
            let cosigs_bytes = read_bounded_regular_file_no_symlink(&cosigs_path, 4 * 1024 * 1024)?;
            let cosigs: CuManifestCosignatures =
                serde_json::from_slice(&cosigs_bytes).map_err(|e| {
                    CuError::new_with_cause("repose-crypto: invalid manifest.sigs.json", e)
                })?;
            if cosigs.schema != MANIFEST_COSIGS_SCHEMA {
                return Err(CuError::from(
                    "repose-crypto: unsupported manifest.sigs.json schema",
                ));
            }
            if !cosigs.manifest_sha384.ct_matches(&manifest_digest) {
                return Err(CuError::from(
                    "repose-crypto: manifest.sigs.json digest mismatch",
                ));
            }
            for sig in &cosigs.signatures {
                if !seen_signers.insert(sig.key_id) {
                    return Err(CuError::from(
                        "repose-crypto: duplicate deployment signer in manifest.sigs.json",
                    ));
                }
                let cosigner = trust_store.lookup_active_key(
                    sig.key_id,
                    CuKeyRole::Deployment,
                    params.now_unix_s,
                )?;
                cosigner
                    .key
                    .verify_raw(&manifest_bytes, sig, manifest.verification_policy)?;
                verified_signers.push(sig.key_id);
            }
        }

        let required_sigs = usize::from(
            trust_store
                .deployment_threshold
                .max(params.min_deployment_signatures),
        );
        if verified_signers.len() < required_sigs {
            return Err(CuError::from(
                "repose-crypto: deployment bundle does not meet required signer quorum",
            ));
        }

        // Verify every declared artifact.
        let mut declared_paths = BTreeSet::new();
        for artifact in &manifest.artifacts {
            declared_paths.insert(artifact.path.clone());
            let artifact_path = dir.join(&artifact.path);
            let bytes =
                read_bounded_regular_file_no_symlink(&artifact_path, params.max_artifact_bytes)?;
            if bytes.len() as u64 != artifact.size_bytes {
                return Err(CuError::from(format!(
                    "repose-crypto: bundle artifact '{}' size mismatch",
                    artifact.path
                )));
            }
            let actual = CuSha384Digest::from_bytes(&bytes);
            if !actual.ct_matches(&artifact.sha384) {
                return Err(CuError::from(format!(
                    "repose-crypto: bundle artifact '{}' SHA-384 mismatch",
                    artifact.path
                )));
            }
            if artifact.kind == CuBundleArtifactKind::BuildProvenance {
                let prov: CuBuildProvenance = serde_json::from_slice(&bytes).map_err(|e| {
                    CuError::new_with_cause(
                        "repose-crypto: invalid build-provenance.json in bundle",
                        e,
                    )
                })?;
                prov.validate()?;
            }
        }

        // Strict mode: reject unauthenticated files or symlinks inside the bundle directory.
        if !params.allow_extra_files {
            let mut on_disk = Vec::new();
            collect_bundle_files(dir, dir, &mut on_disk)?;
            for rel in on_disk {
                if rel == MANIFEST_FILE
                    || rel == MANIFEST_ED25519_FILE
                    || rel == MANIFEST_COSIGS_FILE
                    || (rel == MANIFEST_ML_DSA_65_FILE
                        && manifest.verification_policy == CuVerificationPolicy::HybridRequired)
                {
                    continue;
                }
                if !declared_paths.contains(&rel) {
                    return Err(CuError::from(format!(
                        "repose-crypto: unauthenticated extra file '{rel}' inside deployment bundle"
                    )));
                }
            }
        }

        Ok(Self {
            root_dir: dir.to_path_buf(),
            manifest_digest,
            manifest,
            verified_signers,
            max_artifact_bytes: params.max_artifact_bytes,
        })
    }

    /// Returns all distinct trusted `Deployment` key IDs that validly signed `manifest.json`.
    pub fn verified_signers(&self) -> &[CuKeyId] {
        &self.verified_signers
    }

    /// Root directory of the verified bundle.
    pub fn root_dir(&self) -> &Path {
        &self.root_dir
    }

    /// SHA-384 digest over the signed `manifest.json` bytes.
    pub const fn manifest_digest(&self) -> CuSha384Digest {
        self.manifest_digest
    }

    /// Verified [`CuDeploymentManifest`].
    pub const fn manifest(&self) -> &CuDeploymentManifest {
        &self.manifest
    }

    /// Returns the verified path and SHA-384 digest for an artifact of `kind`, if present.
    pub fn artifact_path_and_digest(
        &self,
        kind: CuBundleArtifactKind,
    ) -> Option<(PathBuf, CuSha384Digest)> {
        self.manifest
            .artifact_of_kind(kind)
            .map(|a| (self.root_dir.join(&a.path), a.sha384))
    }

    /// Returns the verified `copperconfig.ron` path and SHA-384 digest.
    pub fn copper_config(&self) -> CuResult<(PathBuf, CuSha384Digest)> {
        self.artifact_path_and_digest(CuBundleArtifactKind::CopperConfig)
            .ok_or_else(|| {
                CuError::from("repose-crypto: bundle missing required copper_config artifact")
            })
    }

    /// Returns the verified ONNX policy [`CuArtifactIdentity`], if a policy is part of the bundle.
    pub fn policy_identity(&self) -> Option<CuArtifactIdentity> {
        self.manifest
            .artifact_of_kind(CuBundleArtifactKind::PolicyOnnx)
            .map(|a| {
                CuArtifactIdentity::new(
                    a.sha384,
                    self.manifest.verification_policy,
                    Some(self.manifest.signer_key_id),
                )
            })
    }

    /// Computes a combined SHA-384 digest covering all URDF and SRDF artifacts in the bundle.
    ///
    /// Returns [`CuSha384Digest::ZERO`] when the bundle contains neither URDF nor SRDF.
    pub fn robot_description_digest(&self) -> CuSha384Digest {
        let urdf = self
            .manifest
            .artifact_of_kind(CuBundleArtifactKind::RobotUrdf);
        let srdf = self
            .manifest
            .artifact_of_kind(CuBundleArtifactKind::RobotSrdf);
        if urdf.is_none() && srdf.is_none() {
            return CuSha384Digest::ZERO;
        }
        let mut h = CuSha384Hasher::with_domain(ROBOT_DESC_DOMAIN);
        match urdf {
            Some(a) => {
                h.update_u8(1);
                h.update(a.sha384.as_bytes());
            }
            None => h.update_u8(0),
        }
        match srdf {
            Some(a) => {
                h.update_u8(1);
                h.update(a.sha384.as_bytes());
            }
            None => h.update_u8(0),
        }
        h.finalize()
    }

    /// Reads an artifact of `kind` from disk and re-verifies its exact size and SHA-384
    /// against the signed manifest (eliminating TOCTOU between verification and parsing).
    pub fn read_verified_artifact(&self, kind: CuBundleArtifactKind) -> CuResult<Vec<u8>> {
        let artifact = self.manifest.artifact_of_kind(kind).ok_or_else(|| {
            CuError::from(format!(
                "repose-crypto: bundle does not contain artifact of kind {kind:?}"
            ))
        })?;
        self.read_verified_path(&artifact.path)
    }

    /// Reads an artifact at `rel_path` from disk and re-verifies its exact size and SHA-384.
    pub fn read_verified_path(&self, rel_path: &str) -> CuResult<Vec<u8>> {
        let artifact = self.manifest.artifact_by_path(rel_path).ok_or_else(|| {
            CuError::from(format!(
                "repose-crypto: path '{rel_path}' is not declared in verified bundle"
            ))
        })?;
        let full_path = self.root_dir.join(&artifact.path);
        let bytes = read_bounded_regular_file_no_symlink(&full_path, self.max_artifact_bytes)?;
        if bytes.len() as u64 != artifact.size_bytes {
            return Err(CuError::from(format!(
                "repose-crypto: artifact '{}' changed size after bundle verification",
                artifact.path
            )));
        }
        let actual = CuSha384Digest::from_bytes(&bytes);
        if !actual.ct_matches(&artifact.sha384) {
            return Err(CuError::from(format!(
                "repose-crypto: artifact '{}' changed digest after bundle verification",
                artifact.path
            )));
        }
        Ok(bytes)
    }

    /// Reads and parses the bundle's verified `build-provenance.json`, if present.
    pub fn read_build_provenance(&self) -> CuResult<Option<CuBuildProvenance>> {
        if self
            .manifest
            .artifact_of_kind(CuBundleArtifactKind::BuildProvenance)
            .is_none()
        {
            return Ok(None);
        }
        let bytes = self.read_verified_artifact(CuBundleArtifactKind::BuildProvenance)?;
        let prov: CuBuildProvenance = serde_json::from_slice(&bytes).map_err(|e| {
            CuError::new_with_cause("repose-crypto: invalid build-provenance.json", e)
        })?;
        prov.validate()?;
        Ok(Some(prov))
    }
}

fn write_signed_manifest(
    dir: &Path,
    manifest: &CuDeploymentManifest,
    signing_key: &CuHybridSigningKey,
) -> CuResult<()> {
    manifest.validate()?;
    let manifest_json = serde_json::to_string_pretty(manifest).map_err(|e| {
        CuError::new_with_cause("repose-crypto: failed to serialize manifest.json", e)
    })?;
    let manifest_bytes = manifest_json.as_bytes();
    fs::write(dir.join(MANIFEST_FILE), manifest_bytes)
        .map_err(|e| CuError::new_with_cause("repose-crypto: failed to write manifest.json", e))?;

    let ed_sig = signing_key.sign_raw_ed25519_bytes(manifest_bytes);
    fs::write(dir.join(MANIFEST_ED25519_FILE), ed_sig).map_err(|e| {
        CuError::new_with_cause("repose-crypto: failed to write manifest.ed25519", e)
    })?;

    let pq_path = dir.join(MANIFEST_ML_DSA_65_FILE);
    match manifest.verification_policy {
        CuVerificationPolicy::HybridRequired => {
            let pq_sig = signing_key.sign_raw_ml_dsa_65_bytes(manifest_bytes);
            fs::write(pq_path, pq_sig).map_err(|e| {
                CuError::new_with_cause("repose-crypto: failed to write manifest.ml-dsa-65", e)
            })?;
        }
        CuVerificationPolicy::Ed25519 => {
            if pq_path.exists() {
                let _ = fs::remove_file(pq_path);
            }
        }
        CuVerificationPolicy::HashOnly => {
            return Err(CuError::from(
                "repose-crypto: deployment manifest cannot use hash_only policy",
            ));
        }
    }
    // Clear any stale co-signatures from a prior manifest revision.
    let cosigs_path = dir.join(MANIFEST_COSIGS_FILE);
    if cosigs_path.exists() {
        let _ = fs::remove_file(cosigs_path);
    }
    Ok(())
}

fn is_manifest_meta_file(rel: &str) -> bool {
    matches!(
        rel,
        MANIFEST_FILE | MANIFEST_ED25519_FILE | MANIFEST_ML_DSA_65_FILE | MANIFEST_COSIGS_FILE
    )
}

fn validate_bundle_rel_path(rel_path: &str) -> CuResult<()> {
    if rel_path.is_empty()
        || rel_path.contains('\0')
        || rel_path.contains('\\')
        || rel_path.starts_with('/')
        || rel_path.ends_with('/')
    {
        return Err(CuError::from(
            "repose-crypto: invalid relative artifact path in manifest",
        ));
    }
    if is_manifest_meta_file(rel_path) {
        return Err(CuError::from(
            "repose-crypto: manifest and detached signature files cannot appear in artifacts list",
        ));
    }
    let path = Path::new(rel_path);
    let mut saw_normal = false;
    for component in path.components() {
        match component {
            Component::Normal(_) => saw_normal = true,
            _ => {
                return Err(CuError::from(
                    "repose-crypto: artifact path must not contain traversal or root components",
                ));
            }
        }
    }
    if !saw_normal {
        return Err(CuError::from(
            "repose-crypto: artifact path must contain at least one path segment",
        ));
    }
    Ok(())
}

fn collect_bundle_files(root: &Path, current: &Path, out: &mut Vec<String>) -> CuResult<()> {
    let entries = fs::read_dir(current)
        .map_err(|e| CuError::new_with_cause("repose-crypto: cannot read bundle directory", e))?;
    for entry in entries {
        let entry = entry.map_err(|e| {
            CuError::new_with_cause("repose-crypto: cannot read bundle directory entry", e)
        })?;
        let path = entry.path();
        let meta = fs::symlink_metadata(&path).map_err(|e| {
            CuError::new_with_cause("repose-crypto: cannot inspect bundle entry metadata", e)
        })?;
        if meta.file_type().is_symlink() {
            return Err(CuError::from(
                "repose-crypto: symlinks are forbidden inside deployment bundles",
            ));
        }
        if meta.is_dir() {
            collect_bundle_files(root, &path, out)?;
        } else if meta.is_file() {
            let rel = path.strip_prefix(root).map_err(|_| {
                CuError::from("repose-crypto: bundle entry escaped bundle root directory")
            })?;
            let rel_str = rel
                .to_str()
                .ok_or_else(|| CuError::from("repose-crypto: non-UTF-8 filename inside bundle"))?;
            out.push(rel_str.replace('\\', "/"));
        } else {
            return Err(CuError::from(
                "repose-crypto: special non-regular file forbidden inside deployment bundle",
            ));
        }
    }
    Ok(())
}
