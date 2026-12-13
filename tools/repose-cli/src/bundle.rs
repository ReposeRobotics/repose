//! CLI workflows for post-quantum keys, root-signed trust stores, signed `deployment/`
//! bundles, detached file signatures, and tamper-evident audit archive verification.

use crate::crypto::BUILD_PROVENANCE_SCHEMA;
use crate::crypto::BuildProvenance;
use crate::crypto::DEFAULT_MAX_ARTIFACT_BYTES;
use crate::crypto::DeploymentManifest;
use crate::crypto::HybridSignature;
use crate::crypto::HybridSigningKey;
use crate::crypto::HybridVerifyingKey;
use crate::crypto::KeyId;
use crate::crypto::KeyRole;
use crate::crypto::LogArchive;
use crate::crypto::LogCheckpoint;
use crate::crypto::MANIFEST_FILE;
use crate::crypto::SealBundleOptions;
use crate::crypto::SignedTrustStore;
use crate::crypto::TrustStore;
use crate::crypto::TrustedKey;
use crate::crypto::VerificationPolicy;
use crate::crypto::VerifyBundleOptions;
use crate::crypto::cosign_deployment_directory;
use crate::crypto::decode_ed25519_signature_file;
use crate::crypto::decode_ml_dsa_65_signature_file;
use crate::crypto::read_bounded_regular_file;
use crate::crypto::seal_deployment_directory;
use crate::crypto::verify_deployment_directory;
use std::fs;
use std::io;
use std::path::Path;
use std::path::PathBuf;
use std::process::Command;
use std::time::SystemTime;
use std::time::UNIX_EPOCH;

pub const DEFAULT_KEYS_DIR: &str = ".repose/keys";
pub const DEFAULT_TRUST_DIR: &str = "trust";
pub const DEFAULT_BUNDLE_DIR: &str = "deployment";
pub const DEFAULT_TRUST_STORE: &str = "trust/trust-store.signed.json";
pub const DEFAULT_ROOT_PUB: &str = "trust/root.pub.json";
pub const DEFAULT_DEPLOY_KEY: &str = ".repose/keys/deploy.key.json";

const BUNDLE_USAGE: &str = "\
Usage: repose bundle <subcommand> [options]

Subcommands:
  init    Initialize .repose/keys/, trust/, and a signed deployment/ bundle for a project
  sign    Seal and hybrid-sign a deployment/ bundle (defaults to ./deployment)
  cosign  Append a co-signature to deployment/manifest.sigs.json (optional M-of-N quorum)
  verify  Verify a signed deployment/ bundle (defaults to ./deployment + ./trust/)";

const TRUST_USAGE: &str = "\
Usage: repose trust <subcommand> [options]

Subcommands:
  init    Create and root-sign a new trust store (optional --root-threshold / --deployment-threshold)
  cosign  Append an offline root co-signature to a signed trust store (optional M-of-N quorum)
  rotate  Rotate/revoke keys or update quorum thresholds in a signed trust store
  verify  Verify a signed trust store against pinned root public key(s)";

const VERIFY_USAGE: &str = "\
Usage: repose verify <target> [options]

Targets:
  bundle  Verify a signed deployment/ bundle (alias for `repose bundle verify`)
  trust   Verify a root-signed trust store (alias for `repose trust verify`)
  file    Verify detached Ed25519 + ML-DSA-65 signature(s) over a file
  audit   Verify a tamper-evident Copper log archive and optional checkpoints";

fn err(msg: impl Into<String>) -> io::Error {
    io::Error::other(msg.into())
}

/// Summary returned after initializing a project's trust store and signed deployment bundle.
pub struct ProjectBundleSummary {
    pub bundle_id: String,
    pub bundle_version: u64,
    pub artifact_count: usize,
    pub deploy_key_id: KeyId,
}

/// Initializes `.repose/keys/`, `trust/`, and a hybrid-signed `deployment/` bundle
/// inside `project_dir`, adding `.repose/keys/` to `.gitignore`.
///
/// Called by default from `repose new` and directly via `repose bundle init`.
pub fn init_project_bundle(
    project_dir: &Path,
    robot_name: &str,
) -> io::Result<ProjectBundleSummary> {
    let keys_dir = project_dir.join(DEFAULT_KEYS_DIR);
    let trust_dir = project_dir.join(DEFAULT_TRUST_DIR);
    let bundle_dir = project_dir.join(DEFAULT_BUNDLE_DIR);

    ensure_gitignore_entry(project_dir, ".repose/keys/")?;

    let root_key_path = keys_dir.join("root.key.json");
    let deploy_key_path = keys_dir.join("deploy.key.json");
    let audit_key_path = keys_dir.join("audit.key.json");
    if root_key_path.exists() || deploy_key_path.exists() {
        return Err(err(format!(
            "{} already contains signing keys; use `repose bundle sign` to re-seal or remove them first",
            keys_dir.display()
        )));
    }

    let root_sk = HybridSigningKey::generate()?;
    let deploy_sk = HybridSigningKey::generate()?;
    let audit_sk = HybridSigningKey::generate()?;

    root_sk.save_json(&root_key_path)?;
    deploy_sk.save_json(&deploy_key_path)?;
    audit_sk.save_json(&audit_key_path)?;

    let root_vk = root_sk.verifying_key();
    let deploy_vk = deploy_sk.verifying_key();
    let audit_vk = audit_sk.verifying_key();

    root_vk.save_json(&trust_dir.join("root.pub.json"))?;
    deploy_vk.save_json(&trust_dir.join("deploy.pub.json"))?;
    audit_vk.save_json(&trust_dir.join("audit.pub.json"))?;

    let mut store = TrustStore::new(
        root_vk.clone(),
        "offline-root",
        VerificationPolicy::HybridRequired,
        1,
    )?;
    store.add_key(TrustedKey {
        key: deploy_vk,
        role: KeyRole::Deployment,
        label: "deploy-v1".to_string(),
        generation: 1,
        not_before_unix_s: None,
        not_after_unix_s: None,
    })?;
    store.add_key(TrustedKey {
        key: audit_vk,
        role: KeyRole::Audit,
        label: "audit-v1".to_string(),
        generation: 1,
        not_before_unix_s: None,
        not_after_unix_s: None,
    })?;
    let signed_store = store.sign_with_root(&root_sk)?;
    signed_store.save_json(&trust_dir.join("trust-store.signed.json"))?;

    let app_name = read_cargo_package_name(project_dir).unwrap_or_else(|| {
        project_dir
            .file_name()
            .and_then(|n| n.to_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("repose_robot")
            .to_string()
    });
    sync_project_into_bundle(project_dir, &bundle_dir, &app_name)?;

    let manifest = seal_deployment_directory(
        &bundle_dir,
        &deploy_sk,
        &SealBundleOptions {
            bundle_id: app_name,
            bundle_version: 1,
            robot_name: robot_name.to_string(),
            created_at_unix_s: current_unix_s(),
            policy: VerificationPolicy::HybridRequired,
            max_artifact_bytes: DEFAULT_MAX_ARTIFACT_BYTES,
        },
    )?;

    // Self-verify immediately so `repose new` / `repose bundle init` never leaves an invalid bundle.
    let verified_store = signed_store.verify_with_roots(&[root_vk], 1)?;
    let _ = verify_deployment_directory(
        &bundle_dir,
        verified_store,
        &VerifyBundleOptions {
            min_bundle_version: 1,
            min_deployment_signatures: 1,
            now_unix_s: None,
            allow_extra_files: false,
            max_artifact_bytes: DEFAULT_MAX_ARTIFACT_BYTES,
        },
    )?;

    Ok(ProjectBundleSummary {
        bundle_id: manifest.bundle_id,
        bundle_version: manifest.bundle_version,
        artifact_count: manifest.artifacts.len(),
        deploy_key_id: deploy_sk.key_id(),
    })
}

pub fn run_keygen(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose keygen --out-key <secret.json> --out-pub <pub.json>\n\n\
             Generates an offline hybrid Ed25519 + ML-DSA-65 (NIST FIPS 204) keypair."
        );
        return Ok(());
    }
    let mut out_key: Option<String> = None;
    let mut out_pub: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--out-key" => out_key = Some(next_val(args, &mut i, "--out-key")?),
            "--out-pub" => out_pub = Some(next_val(args, &mut i, "--out-pub")?),
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let out_key = out_key.ok_or_else(|| err("missing --out-key"))?;
    let out_pub = out_pub.ok_or_else(|| err("missing --out-pub"))?;

    let signing = HybridSigningKey::generate()?;
    let verifying = signing.verifying_key();
    signing.save_json(Path::new(&out_key))?;
    verifying.save_json(Path::new(&out_pub))?;
    println!("key_id={}", verifying.key_id);
    Ok(())
}

pub fn run_bundle(args: &[String]) -> io::Result<()> {
    match args.first().map(String::as_str) {
        Some("-h" | "--help") | None => {
            println!("{BUNDLE_USAGE}");
            Ok(())
        }
        Some("init") => cmd_bundle_init(&args[1..]),
        Some("sign") => cmd_bundle_sign(&args[1..]),
        Some("cosign") => cmd_bundle_cosign(&args[1..]),
        Some("verify") => cmd_bundle_verify(&args[1..]),
        Some(other) => Err(err(format!(
            "unknown bundle subcommand '{other}'\n\n{BUNDLE_USAGE}"
        ))),
    }
}

pub fn run_trust(args: &[String]) -> io::Result<()> {
    match args.first().map(String::as_str) {
        Some("-h" | "--help") | None => {
            println!("{TRUST_USAGE}");
            Ok(())
        }
        Some("init") => cmd_trust_init(&args[1..]),
        Some("cosign") => cmd_trust_cosign(&args[1..]),
        Some("rotate") => cmd_trust_rotate(&args[1..]),
        Some("verify") => cmd_trust_verify(&args[1..]),
        Some(other) => Err(err(format!(
            "unknown trust subcommand '{other}'\n\n{TRUST_USAGE}"
        ))),
    }
}

pub fn run_sign(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose sign --file <path> --key <key.json> --out-ed25519 <sig> [--out-mldsa65 <sig>]"
        );
        return Ok(());
    }
    let mut file_path: Option<String> = None;
    let mut key_path: Option<String> = None;
    let mut out_ed: Option<String> = None;
    let mut out_pq: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--file" => file_path = Some(next_val(args, &mut i, "--file")?),
            "--key" => key_path = Some(next_val(args, &mut i, "--key")?),
            "--out-ed25519" => out_ed = Some(next_val(args, &mut i, "--out-ed25519")?),
            "--out-mldsa65" => out_pq = Some(next_val(args, &mut i, "--out-mldsa65")?),
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let file_path = file_path.ok_or_else(|| err("missing --file"))?;
    let key_path = key_path.ok_or_else(|| err("missing --key"))?;
    let out_ed = out_ed.ok_or_else(|| err("missing --out-ed25519"))?;

    let bytes = read_bounded_regular_file(Path::new(&file_path), DEFAULT_MAX_ARTIFACT_BYTES)?;
    let key = HybridSigningKey::load_json(Path::new(&key_path))?;
    fs::write(&out_ed, key.sign_raw_ed25519_bytes(&bytes))?;
    if let Some(pq_path) = out_pq {
        fs::write(&pq_path, key.sign_raw_ml_dsa_65_bytes(&bytes))?;
    }
    println!("signed key_id={}", key.key_id());
    Ok(())
}

pub fn run_verify(args: &[String]) -> io::Result<()> {
    match args.first().map(String::as_str) {
        Some("-h" | "--help") | None => {
            println!("{VERIFY_USAGE}");
            Ok(())
        }
        Some("bundle") => cmd_bundle_verify(&args[1..]),
        Some("trust") => cmd_trust_verify(&args[1..]),
        Some("file") => cmd_verify_file(&args[1..]),
        Some("audit") => cmd_verify_audit(&args[1..]),
        Some(other) => Err(err(format!(
            "unknown verify target '{other}'\n\n{VERIFY_USAGE}"
        ))),
    }
}

fn cmd_bundle_init(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose bundle init [--project <dir>] [--robot <name>]\n\n\
             Initializes .repose/keys/, trust/, and a hybrid-signed deployment/ bundle."
        );
        return Ok(());
    }
    let mut project = String::from(".");
    let mut robot = String::from("repose_robot");
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--project" => project = next_val(args, &mut i, "--project")?,
            "--robot" => robot = next_val(args, &mut i, "--robot")?,
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let summary = init_project_bundle(Path::new(&project), &robot)?;
    println!(
        "initialized bundle_id={} bundle_version={} artifacts={} deploy_key_id={}",
        summary.bundle_id, summary.bundle_version, summary.artifact_count, summary.deploy_key_id
    );
    Ok(())
}

fn cmd_bundle_sign(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose bundle sign [--dir <deployment>] [--key <.repose/keys/deploy.key.json>] \
             [--bundle-id <id>] [--bundle-version <n> | --bump] [--robot <name>] \
             [--from-project <dir>] [--created-at <unix_s>] [--policy <hybrid_required|ed25519>]"
        );
        return Ok(());
    }
    let mut dir = String::from(DEFAULT_BUNDLE_DIR);
    let mut key_path = String::from(DEFAULT_DEPLOY_KEY);
    let mut bundle_id: Option<String> = None;
    let mut bundle_version: Option<u64> = None;
    let mut bump = false;
    let mut robot_name: Option<String> = None;
    let mut from_project: Option<String> = None;
    let mut created_at: Option<u64> = None;
    let mut policy = VerificationPolicy::HybridRequired;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = next_val(args, &mut i, "--dir")?,
            "--key" => key_path = next_val(args, &mut i, "--key")?,
            "--bundle-id" => bundle_id = Some(next_val(args, &mut i, "--bundle-id")?),
            "--bundle-version" => {
                bundle_version = Some(parse_u64(
                    &next_val(args, &mut i, "--bundle-version")?,
                    "bundle-version",
                )?);
            }
            "--bump" => bump = true,
            "--robot" => robot_name = Some(next_val(args, &mut i, "--robot")?),
            "--from-project" => from_project = Some(next_val(args, &mut i, "--from-project")?),
            "--created-at" => {
                created_at = Some(parse_u64(
                    &next_val(args, &mut i, "--created-at")?,
                    "created-at",
                )?);
            }
            "--policy" => policy = parse_policy(&next_val(args, &mut i, "--policy")?)?,
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let bundle_dir = Path::new(&dir);
    let existing = load_existing_manifest(bundle_dir);

    let resolved_bundle_id = bundle_id
        .or_else(|| existing.as_ref().map(|m| m.bundle_id.clone()))
        .or_else(|| {
            from_project
                .as_deref()
                .and_then(|p| read_cargo_package_name(Path::new(p)))
        })
        .or_else(|| read_cargo_package_name(Path::new(".")))
        .unwrap_or_else(|| "repose-deployment".to_string());

    let resolved_robot = robot_name
        .or_else(|| existing.as_ref().map(|m| m.robot_name.clone()))
        .unwrap_or_else(|| "repose_robot".to_string());

    let resolved_version = match (bundle_version, bump, existing.as_ref()) {
        (Some(v), false, _) => v,
        (Some(_), true, _) => return Err(err("use either --bundle-version or --bump, not both")),
        (None, true, Some(prev)) => prev
            .bundle_version
            .checked_add(1)
            .ok_or_else(|| err("bundle_version overflow"))?,
        (None, true, None) => 1,
        (None, false, Some(prev)) => prev.bundle_version,
        (None, false, None) => 1,
    };

    if let Some(proj) = from_project {
        sync_project_into_bundle(Path::new(&proj), bundle_dir, &resolved_bundle_id)?;
    }

    let key = HybridSigningKey::load_json(Path::new(&key_path))?;
    let manifest = seal_deployment_directory(
        bundle_dir,
        &key,
        &SealBundleOptions {
            bundle_id: resolved_bundle_id,
            bundle_version: resolved_version,
            robot_name: resolved_robot,
            created_at_unix_s: created_at.unwrap_or_else(current_unix_s),
            policy,
            max_artifact_bytes: DEFAULT_MAX_ARTIFACT_BYTES,
        },
    )?;
    println!(
        "signed bundle_id={} bundle_version={} artifacts={} signer={}",
        manifest.bundle_id,
        manifest.bundle_version,
        manifest.artifacts.len(),
        manifest.signer_key_id
    );
    Ok(())
}

fn cmd_bundle_cosign(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose bundle cosign [--dir <deployment>] --key <cosigner.key.json>\n\n\
             Appends a distinct deployment co-signature over manifest.json into manifest.sigs.json."
        );
        return Ok(());
    }
    let mut dir = String::from(DEFAULT_BUNDLE_DIR);
    let mut key_path: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = next_val(args, &mut i, "--dir")?,
            "--key" => key_path = Some(next_val(args, &mut i, "--key")?),
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let key_path = key_path.ok_or_else(|| err("missing --key"))?;
    let key = HybridSigningKey::load_json(Path::new(&key_path))?;
    let total = cosign_deployment_directory(Path::new(&dir), &key)?;
    println!(
        "cosigned dir={dir} signer={} total_sigs={total}",
        key.key_id()
    );
    Ok(())
}

fn cmd_bundle_verify(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose bundle verify [--dir <deployment>] [--store <trust/trust-store.signed.json>] \
             [--root-pub <trust/root.pub.json>]... [--min-bundle-version <n>] [--min-store-version <n>] \
             [--min-signatures <m>] [--min-root-threshold <m>] [--now <unix_s>] [--allow-extra-files]"
        );
        return Ok(());
    }
    let mut dir = String::from(DEFAULT_BUNDLE_DIR);
    let mut store_path = String::from(DEFAULT_TRUST_STORE);
    let mut root_pub_paths: Vec<String> = Vec::new();
    let mut min_bundle_version = 1u64;
    let mut min_store_version = 1u64;
    let mut min_signatures = 1u8;
    let mut min_root_threshold = 1u8;
    let mut now_unix_s: Option<u64> = None;
    let mut allow_extra_files = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = next_val(args, &mut i, "--dir")?,
            "--store" => store_path = next_val(args, &mut i, "--store")?,
            "--root-pub" => root_pub_paths.push(next_val(args, &mut i, "--root-pub")?),
            "--min-bundle-version" => {
                min_bundle_version = parse_u64(
                    &next_val(args, &mut i, "--min-bundle-version")?,
                    "min-bundle-version",
                )?;
            }
            "--min-store-version" => {
                min_store_version = parse_u64(
                    &next_val(args, &mut i, "--min-store-version")?,
                    "min-store-version",
                )?;
            }
            "--min-signatures" => {
                min_signatures = parse_u8(
                    &next_val(args, &mut i, "--min-signatures")?,
                    "min-signatures",
                )?;
            }
            "--min-root-threshold" => {
                min_root_threshold = parse_u8(
                    &next_val(args, &mut i, "--min-root-threshold")?,
                    "min-root-threshold",
                )?;
            }
            "--now" => now_unix_s = Some(parse_u64(&next_val(args, &mut i, "--now")?, "now")?),
            "--allow-extra-files" => allow_extra_files = true,
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let root_pubs = load_root_pubs_or_default(&root_pub_paths)?;
    let signed_store = SignedTrustStore::load_json(Path::new(&store_path))?;
    let trust_store = signed_store.verify_with_roots_and_threshold(
        &root_pubs,
        min_store_version,
        min_root_threshold,
    )?;

    let (manifest, digest, signers) = verify_deployment_directory(
        Path::new(&dir),
        trust_store,
        &VerifyBundleOptions {
            min_bundle_version,
            min_deployment_signatures: min_signatures,
            now_unix_s,
            allow_extra_files,
            max_artifact_bytes: DEFAULT_MAX_ARTIFACT_BYTES,
        },
    )?;
    println!(
        "verified bundle_id={} bundle_version={} signers={} manifest_sha384={} artifacts={}",
        manifest.bundle_id,
        manifest.bundle_version,
        signers,
        digest,
        manifest.artifacts.len()
    );
    Ok(())
}

fn cmd_trust_init(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose trust init --root-key <root1.key.json> [--root-cosign-key <root2.key.json>]... \
             [--root-label <label>] [--min-policy <hybrid_required|ed25519|hash_only>] \
             [--min-bundle-version <n>] [--root-threshold <m>] [--deployment-threshold <m>] \
             [--add-key <pub.json> <role> <label>]... [--out <trust/trust-store.signed.json>]"
        );
        return Ok(());
    }
    let mut root_key_path: Option<String> = None;
    let mut root_cosign_paths: Vec<String> = Vec::new();
    let mut root_label = String::from("offline-root");
    let mut min_policy = VerificationPolicy::HybridRequired;
    let mut min_bundle_version = 1u64;
    let mut root_threshold = 1u8;
    let mut deployment_threshold = 1u8;
    let mut out_path = String::from(DEFAULT_TRUST_STORE);
    let mut additions: Vec<(String, KeyRole, String)> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--root-key" => root_key_path = Some(next_val(args, &mut i, "--root-key")?),
            "--root-cosign-key" => {
                root_cosign_paths.push(next_val(args, &mut i, "--root-cosign-key")?);
            }
            "--root-label" => root_label = next_val(args, &mut i, "--root-label")?,
            "--min-policy" => min_policy = parse_policy(&next_val(args, &mut i, "--min-policy")?)?,
            "--min-bundle-version" => {
                min_bundle_version = parse_u64(
                    &next_val(args, &mut i, "--min-bundle-version")?,
                    "min-bundle-version",
                )?;
            }
            "--root-threshold" => {
                root_threshold = parse_u8(
                    &next_val(args, &mut i, "--root-threshold")?,
                    "root-threshold",
                )?;
            }
            "--deployment-threshold" => {
                deployment_threshold = parse_u8(
                    &next_val(args, &mut i, "--deployment-threshold")?,
                    "deployment-threshold",
                )?;
            }
            "--add-key" => {
                let pub_path = next_val(args, &mut i, "--add-key <pub>")?;
                let role = parse_role(&next_val(args, &mut i, "--add-key <role>")?)?;
                let label = next_val(args, &mut i, "--add-key <label>")?;
                additions.push((pub_path, role, label));
            }
            "--out" => out_path = next_val(args, &mut i, "--out")?,
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let root_key_path = root_key_path.ok_or_else(|| err("missing --root-key"))?;
    let root_sk = HybridSigningKey::load_json(Path::new(&root_key_path))?;
    let mut store = TrustStore::new(
        root_sk.verifying_key(),
        root_label,
        min_policy,
        min_bundle_version,
    )?;
    for (pub_path, role, label) in additions {
        let vk = HybridVerifyingKey::load_json(Path::new(&pub_path))?;
        store.add_key(TrustedKey {
            key: vk,
            role,
            label,
            generation: 1,
            not_before_unix_s: None,
            not_after_unix_s: None,
        })?;
    }
    store.set_root_threshold(root_threshold)?;
    store.set_deployment_threshold(deployment_threshold)?;

    let mut signed = store.sign_with_root(&root_sk)?;
    for cosign_path in root_cosign_paths {
        let sk = HybridSigningKey::load_json(Path::new(&cosign_path))?;
        signed.cosign_with_root(&sk)?;
    }
    signed.save_json(Path::new(&out_path))?;
    println!(
        "store_version={} root_threshold={} deployment_threshold={} root_sigs={} keys={}",
        signed.store.store_version,
        signed.store.root_threshold,
        signed.store.deployment_threshold,
        1 + signed.additional_root_signatures.len(),
        signed.store.keys.len()
    );
    Ok(())
}

fn cmd_trust_cosign(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose trust cosign [--store <trust/trust-store.signed.json>] --root-key <root2.key.json> [--out <path>]"
        );
        return Ok(());
    }
    let mut store_path = String::from(DEFAULT_TRUST_STORE);
    let mut root_key_path: Option<String> = None;
    let mut out_path: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--store" => store_path = next_val(args, &mut i, "--store")?,
            "--root-key" => root_key_path = Some(next_val(args, &mut i, "--root-key")?),
            "--out" => out_path = Some(next_val(args, &mut i, "--out")?),
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let root_key_path = root_key_path.ok_or_else(|| err("missing --root-key"))?;
    let out_path = out_path.unwrap_or_else(|| store_path.clone());

    let mut signed = SignedTrustStore::load_json(Path::new(&store_path))?;
    let root_sk = HybridSigningKey::load_json(Path::new(&root_key_path))?;
    let total = signed.cosign_with_root(&root_sk)?;
    signed.save_json(Path::new(&out_path))?;
    println!(
        "cosigned store_version={} root_sigs={total}/{}",
        signed.store.store_version, signed.store.root_threshold
    );
    Ok(())
}

fn cmd_trust_rotate(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose trust rotate [--store <trust/trust-store.signed.json>] --root-key <root1.key.json> \
             [--root-cosign-key <root2.key.json>]... [--root-pub <trust/root.pub.json>]... \
             [--add-key <pub.json> --role <role> --label <label> [--generation <n>]] \
             [--revoke <key_id> [--reason <text>]] [--root-threshold <m>] [--deployment-threshold <m>] [--out <path>]"
        );
        return Ok(());
    }
    let mut store_path = String::from(DEFAULT_TRUST_STORE);
    let mut root_key_path: Option<String> = None;
    let mut root_cosign_paths: Vec<String> = Vec::new();
    let mut root_pub_paths: Vec<String> = Vec::new();
    let mut add_key_path: Option<String> = None;
    let mut role: Option<KeyRole> = None;
    let mut label: Option<String> = None;
    let mut generation = 2u64;
    let mut revoke_id: Option<KeyId> = None;
    let mut revoke_reason: Option<String> = None;
    let mut root_threshold: Option<u8> = None;
    let mut deployment_threshold: Option<u8> = None;
    let mut out_path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--store" => store_path = next_val(args, &mut i, "--store")?,
            "--root-key" => root_key_path = Some(next_val(args, &mut i, "--root-key")?),
            "--root-cosign-key" => {
                root_cosign_paths.push(next_val(args, &mut i, "--root-cosign-key")?);
            }
            "--root-pub" => root_pub_paths.push(next_val(args, &mut i, "--root-pub")?),
            "--add-key" => add_key_path = Some(next_val(args, &mut i, "--add-key")?),
            "--role" => role = Some(parse_role(&next_val(args, &mut i, "--role")?)?),
            "--label" => label = Some(next_val(args, &mut i, "--label")?),
            "--generation" => {
                generation = parse_u64(&next_val(args, &mut i, "--generation")?, "generation")?;
            }
            "--revoke" => revoke_id = Some(KeyId::from_hex(&next_val(args, &mut i, "--revoke")?)?),
            "--reason" => revoke_reason = Some(next_val(args, &mut i, "--reason")?),
            "--root-threshold" => {
                root_threshold = Some(parse_u8(
                    &next_val(args, &mut i, "--root-threshold")?,
                    "root-threshold",
                )?);
            }
            "--deployment-threshold" => {
                deployment_threshold = Some(parse_u8(
                    &next_val(args, &mut i, "--deployment-threshold")?,
                    "deployment-threshold",
                )?);
            }
            "--out" => out_path = Some(next_val(args, &mut i, "--out")?),
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let root_key_path = root_key_path.ok_or_else(|| err("missing --root-key"))?;
    let out_path = out_path.unwrap_or_else(|| store_path.clone());
    let root_pubs = load_root_pubs_or_default(&root_pub_paths)?;

    let signed_in = SignedTrustStore::load_json(Path::new(&store_path))?;
    let mut store = signed_in.verify_with_roots(&root_pubs, 1)?.clone();

    if let Some(add_pub) = add_key_path {
        let vk = HybridVerifyingKey::load_json(Path::new(&add_pub))?;
        let role = role.ok_or_else(|| err("missing --role for --add-key"))?;
        let label = label.ok_or_else(|| err("missing --label for --add-key"))?;
        store.rotate_key(
            TrustedKey {
                key: vk,
                role,
                label,
                generation,
                not_before_unix_s: None,
                not_after_unix_s: None,
            },
            revoke_id,
            revoke_reason,
        )?;
    } else if let Some(old_id) = revoke_id {
        let reason = revoke_reason.unwrap_or_else(|| "revoked by operator".to_string());
        store.revoke_key(old_id, reason)?;
    } else if root_threshold.is_none() && deployment_threshold.is_none() {
        return Err(err(
            "provide --add-key, --revoke, --root-threshold, or --deployment-threshold",
        ));
    } else {
        store.store_version = store
            .store_version
            .checked_add(1)
            .ok_or_else(|| err("trust store version overflow"))?;
    }

    if let Some(t) = root_threshold {
        store.set_root_threshold(t)?;
    }
    if let Some(t) = deployment_threshold {
        store.set_deployment_threshold(t)?;
    }

    let root_sk = HybridSigningKey::load_json(Path::new(&root_key_path))?;
    let mut signed_out = store.sign_with_root(&root_sk)?;
    for cosign_path in root_cosign_paths {
        let sk = HybridSigningKey::load_json(Path::new(&cosign_path))?;
        signed_out.cosign_with_root(&sk)?;
    }
    signed_out.save_json(Path::new(&out_path))?;
    println!(
        "store_version={} root_threshold={} deployment_threshold={} root_sigs={} keys={} revoked={}",
        signed_out.store.store_version,
        signed_out.store.root_threshold,
        signed_out.store.deployment_threshold,
        1 + signed_out.additional_root_signatures.len(),
        signed_out.store.keys.len(),
        signed_out.store.revoked.len()
    );
    Ok(())
}

fn cmd_trust_verify(args: &[String]) -> io::Result<()> {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!(
            "Usage: repose trust verify [--store <trust/trust-store.signed.json>] \
             [--root-pub <trust/root.pub.json>]... [--min-version <n>] [--min-root-threshold <m>]"
        );
        return Ok(());
    }
    let mut store_path = String::from(DEFAULT_TRUST_STORE);
    let mut root_pub_paths: Vec<String> = Vec::new();
    let mut min_version = 1u64;
    let mut min_root_threshold = 1u8;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--store" => store_path = next_val(args, &mut i, "--store")?,
            "--root-pub" => root_pub_paths.push(next_val(args, &mut i, "--root-pub")?),
            "--min-version" => {
                min_version = parse_u64(&next_val(args, &mut i, "--min-version")?, "min-version")?;
            }
            "--min-root-threshold" => {
                min_root_threshold = parse_u8(
                    &next_val(args, &mut i, "--min-root-threshold")?,
                    "min-root-threshold",
                )?;
            }
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let root_pubs = load_root_pubs_or_default(&root_pub_paths)?;
    let signed = SignedTrustStore::load_json(Path::new(&store_path))?;
    let store =
        signed.verify_with_roots_and_threshold(&root_pubs, min_version, min_root_threshold)?;
    println!(
        "verified store_version={} min_bundle_version={} root_threshold={} deployment_threshold={} keys={} revoked={}",
        store.store_version,
        store.min_bundle_version,
        store.root_threshold,
        store.deployment_threshold,
        store.keys.len(),
        store.revoked.len()
    );
    Ok(())
}

fn cmd_verify_file(args: &[String]) -> io::Result<()> {
    let mut file_path: Option<String> = None;
    let mut store_path = String::from(DEFAULT_TRUST_STORE);
    let mut root_pub_paths: Vec<String> = Vec::new();
    let mut key_id: Option<KeyId> = None;
    let mut role = KeyRole::Deployment;
    let mut ed_path: Option<String> = None;
    let mut pq_path: Option<String> = None;
    let mut policy = VerificationPolicy::HybridRequired;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--file" => file_path = Some(next_val(args, &mut i, "--file")?),
            "--store" => store_path = next_val(args, &mut i, "--store")?,
            "--root-pub" => root_pub_paths.push(next_val(args, &mut i, "--root-pub")?),
            "--key-id" => key_id = Some(KeyId::from_hex(&next_val(args, &mut i, "--key-id")?)?),
            "--role" => role = parse_role(&next_val(args, &mut i, "--role")?)?,
            "--ed25519" => ed_path = Some(next_val(args, &mut i, "--ed25519")?),
            "--mldsa65" => pq_path = Some(next_val(args, &mut i, "--mldsa65")?),
            "--policy" => policy = parse_policy(&next_val(args, &mut i, "--policy")?)?,
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let file_path = file_path.ok_or_else(|| err("missing --file"))?;
    let key_id = key_id.ok_or_else(|| err("missing --key-id"))?;
    let ed_path = ed_path.ok_or_else(|| err("missing --ed25519"))?;

    let root_pubs = load_root_pubs_or_default(&root_pub_paths)?;
    let signed_store = SignedTrustStore::load_json(Path::new(&store_path))?;
    let trust_store = signed_store.verify_with_roots(&root_pubs, 1)?;
    trust_store.enforce_policy(policy)?;
    let trusted = trust_store.lookup_active_key(key_id, role, None)?;

    let bytes = read_bounded_regular_file(Path::new(&file_path), DEFAULT_MAX_ARTIFACT_BYTES)?;
    let ed_hex = hex::encode(decode_ed25519_signature_file(&read_bounded_regular_file(
        Path::new(&ed_path),
        4096,
    )?)?);
    let pq_hex = match pq_path {
        Some(path) => Some(hex::encode(decode_ml_dsa_65_signature_file(
            &read_bounded_regular_file(Path::new(&path), 16 * 1024)?,
        )?)),
        None => None,
    };
    let sig = HybridSignature {
        key_id,
        ed25519: Some(ed_hex),
        ml_dsa_65: pq_hex,
    };
    trusted.key.verify_raw(&bytes, &sig, policy)?;
    println!("verified file={file_path} key_id={key_id}");
    Ok(())
}

fn cmd_verify_audit(args: &[String]) -> io::Result<()> {
    let mut archive_path: Option<String> = None;
    let mut store_path = String::from(DEFAULT_TRUST_STORE);
    let mut root_pub_paths: Vec<String> = Vec::new();
    let mut checkpoints: Vec<String> = Vec::new();
    let mut min_store_version = 1u64;
    let mut now_unix_s: Option<u64> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--archive" => archive_path = Some(next_val(args, &mut i, "--archive")?),
            "--store" => store_path = next_val(args, &mut i, "--store")?,
            "--root-pub" => root_pub_paths.push(next_val(args, &mut i, "--root-pub")?),
            "--checkpoint" => checkpoints.push(next_val(args, &mut i, "--checkpoint")?),
            "--min-store-version" => {
                min_store_version = parse_u64(
                    &next_val(args, &mut i, "--min-store-version")?,
                    "min-store-version",
                )?;
            }
            "--now" => now_unix_s = Some(parse_u64(&next_val(args, &mut i, "--now")?, "now")?),
            flag => return Err(err(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let archive_path = archive_path.ok_or_else(|| err("missing --archive"))?;
    let root_pubs = load_root_pubs_or_default(&root_pub_paths)?;
    let signed_store = SignedTrustStore::load_json(Path::new(&store_path))?;
    let trust_store = signed_store.verify_with_roots(&root_pubs, min_store_version)?;

    let archive_bytes = read_bounded_regular_file(Path::new(&archive_path), 64 * 1024 * 1024)?;
    let archive: LogArchive = serde_json::from_slice(&archive_bytes)
        .map_err(|e| err(format!("invalid log archive JSON: {e}")))?;

    let mut loaded_cps = Vec::with_capacity(checkpoints.len());
    for cp in checkpoints {
        let bytes = read_bounded_regular_file(Path::new(&cp), 1024 * 1024)?;
        let parsed: LogCheckpoint = serde_json::from_slice(&bytes)
            .map_err(|e| err(format!("invalid log checkpoint JSON: {e}")))?;
        loaded_cps.push(parsed);
    }

    let head = archive.verify(trust_store, &loaded_cps, now_unix_s)?;
    println!(
        "verified segments={} keyframes={} checkpoints={} tip_sha384={}",
        head.sequence,
        archive.keyframes.len(),
        loaded_cps.len(),
        head.tip_digest
    );
    Ok(())
}

/// Copies `copperconfig.ron` and any root-level robot description, calibration, or
/// ONNX policy artifacts from `project_dir` into `bundle_dir` and writes `build-provenance.json`.
fn sync_project_into_bundle(
    project_dir: &Path,
    bundle_dir: &Path,
    app_name: &str,
) -> io::Result<()> {
    fs::create_dir_all(bundle_dir)?;
    let ron_src = project_dir.join("copperconfig.ron");
    if !ron_src.is_file() {
        return Err(err(format!(
            "cannot build deployment bundle: {} not found",
            ron_src.display()
        )));
    }
    fs::copy(&ron_src, bundle_dir.join("copperconfig.ron"))?;

    // Copy any standard top-level deployment artifacts if present in the project root.
    for entry in fs::read_dir(project_dir)? {
        let entry = entry?;
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
            continue;
        };
        let lower = name.to_ascii_lowercase();
        let copy = lower == "calibration.json"
            || lower.ends_with(".urdf")
            || lower.ends_with(".srdf")
            || lower.ends_with(".onnx");
        if copy {
            fs::copy(&path, bundle_dir.join(name))?;
        }
    }

    let prov = BuildProvenance {
        schema: BUILD_PROVENANCE_SCHEMA.to_string(),
        app_name: app_name.to_string(),
        app_version: read_cargo_package_version(project_dir).unwrap_or_else(|| "0.1.0".to_string()),
        repose_version: env!("CARGO_PKG_VERSION").to_string(),
        git_commit: git_head_commit(project_dir).unwrap_or_else(|| "uncommitted".to_string()),
        git_dirty: git_is_dirty(project_dir).unwrap_or(true),
        target_triple: host_target_hint(),
        rustc_version: rustc_version_string().unwrap_or_else(|| "unknown".to_string()),
        binary_sha384: None,
        built_at_unix_s: current_unix_s(),
    };
    let prov_json = serde_json::to_string_pretty(&prov)
        .map_err(|e| err(format!("failed to serialize build-provenance.json: {e}")))?;
    fs::write(bundle_dir.join("build-provenance.json"), prov_json)?;
    Ok(())
}

fn ensure_gitignore_entry(project_dir: &Path, entry: &str) -> io::Result<()> {
    let gitignore = project_dir.join(".gitignore");
    let existing = if gitignore.exists() {
        fs::read_to_string(&gitignore)?
    } else {
        String::new()
    };
    if existing.lines().any(|line| line.trim() == entry) {
        return Ok(());
    }
    let mut updated = existing;
    if !updated.is_empty() && !updated.ends_with('\n') {
        updated.push('\n');
    }
    updated.push_str("# Repose offline signing keys (never commit private keys)\n");
    updated.push_str(entry);
    updated.push('\n');
    fs::write(gitignore, updated)
}

fn load_existing_manifest(bundle_dir: &Path) -> Option<DeploymentManifest> {
    let path: PathBuf = bundle_dir.join(MANIFEST_FILE);
    let bytes = fs::read(path).ok()?;
    serde_json::from_slice(&bytes).ok()
}

fn read_cargo_package_field(project_dir: &Path, field: &str) -> Option<String> {
    let text = fs::read_to_string(project_dir.join("Cargo.toml")).ok()?;
    let table: toml::Table = toml::from_str(&text).ok()?;
    table
        .get("package")?
        .as_table()?
        .get(field)?
        .as_str()
        .map(ToString::to_string)
}

fn read_cargo_package_name(project_dir: &Path) -> Option<String> {
    read_cargo_package_field(project_dir, "name")
}

fn read_cargo_package_version(project_dir: &Path) -> Option<String> {
    read_cargo_package_field(project_dir, "version")
}

fn git_head_commit(dir: &Path) -> Option<String> {
    let out = Command::new("git")
        .args(["rev-parse", "HEAD"])
        .current_dir(dir)
        .output()
        .ok()?;
    out.status
        .success()
        .then(|| String::from_utf8_lossy(&out.stdout).trim().to_string())
        .filter(|s| !s.is_empty())
}

fn git_is_dirty(dir: &Path) -> Option<bool> {
    let out = Command::new("git")
        .args(["status", "--porcelain"])
        .current_dir(dir)
        .output()
        .ok()?;
    out.status.success().then_some(!out.stdout.is_empty())
}

fn rustc_version_string() -> Option<String> {
    let out = Command::new("rustc").arg("--version").output().ok()?;
    out.status
        .success()
        .then(|| String::from_utf8_lossy(&out.stdout).trim().to_string())
        .filter(|s| !s.is_empty())
}

fn host_target_hint() -> String {
    format!("{}-{}", std::env::consts::ARCH, std::env::consts::OS)
}

fn next_val(args: &[String], index: &mut usize, label: &str) -> io::Result<String> {
    *index += 1;
    args.get(*index)
        .cloned()
        .ok_or_else(|| err(format!("missing value for {label}")))
}

fn parse_u64(raw: &str, name: &str) -> io::Result<u64> {
    raw.parse::<u64>()
        .map_err(|_| err(format!("invalid integer for {name}: '{raw}'")))
}

fn parse_u8(raw: &str, name: &str) -> io::Result<u8> {
    raw.parse::<u8>()
        .map_err(|_| err(format!("invalid threshold for {name}: '{raw}'")))
}

fn load_root_pubs_or_default(paths: &[String]) -> io::Result<Vec<HybridVerifyingKey>> {
    if paths.is_empty() {
        return Ok(vec![HybridVerifyingKey::load_json(Path::new(
            DEFAULT_ROOT_PUB,
        ))?]);
    }
    paths
        .iter()
        .map(|p| HybridVerifyingKey::load_json(Path::new(p)))
        .collect()
}

fn parse_policy(raw: &str) -> io::Result<VerificationPolicy> {
    match raw {
        "hash_only" => Ok(VerificationPolicy::HashOnly),
        "ed25519" => Ok(VerificationPolicy::Ed25519),
        "hybrid_required" => Ok(VerificationPolicy::HybridRequired),
        _ => Err(err(format!(
            "invalid policy '{raw}': expected hash_only, ed25519, or hybrid_required"
        ))),
    }
}

fn parse_role(raw: &str) -> io::Result<KeyRole> {
    match raw {
        "root" => Ok(KeyRole::Root),
        "deployment" => Ok(KeyRole::Deployment),
        "audit" => Ok(KeyRole::Audit),
        "release" => Ok(KeyRole::Release),
        _ => Err(err(format!(
            "invalid role '{raw}': expected root, deployment, audit, or release"
        ))),
    }
}

fn current_unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}
