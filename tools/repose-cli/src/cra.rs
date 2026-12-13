//! Repose CLI integration for the CRA readiness profile.
use crate::{bundle, crypto};
use repose_audit::{Finding, Status};
use std::fs;
use std::io;
use std::path::Path;
use std::process::ExitCode;
use std::time::{SystemTime, UNIX_EPOCH};

const HELP: &str = "Usage: repose audit [cra] [options]

Collect selected EU Cyber Resilience Act evidence offline.
  --project DIR     Project root (default current directory)
  --root-pub FILE   Independent verification key (default project trust/root.pub.json)
  --json            Print the report as JSON
  --out DIR         Export report.json and available sbom.cdx.json to a new directory
  --sign-key FILE   Sign the exported report with an authorized audit key
  --strict          Also block on missing evidence

Exit codes: 0 collected, 1 command error, 2 failed checks or strict gaps.
Document presence does not establish conformity.";

pub fn run(args: &[String]) -> ExitCode {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }
    match collect(args) {
        Ok(true) => ExitCode::from(2),
        Ok(false) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("repose audit: {e}");
            ExitCode::FAILURE
        }
    }
}

fn collect(args: &[String]) -> io::Result<bool> {
    let mut project = Path::new(".");
    let mut anchors: Vec<&Path> = Vec::new();
    let mut output = None;
    let mut signing = None;
    let mut strict = false;
    let mut json = false;
    let mut args = args.iter().map(String::as_str).peekable();
    args.next_if_eq(&"cra");
    while let Some(flag) = args.next() {
        let mut path = || {
            args.next()
                .filter(|s| !s.is_empty() && !s.starts_with("--"))
                .map(Path::new)
                .ok_or_else(|| io::Error::other(format!("{flag} requires a path")))
        };
        match flag {
            "--project" => project = path()?,
            "--out" => output = Some(path()?),
            "--sign-key" => signing = Some(path()?),
            "--root-pub" => anchors.push(path()?),
            "--strict" => strict = true,
            "--json" => json = true,
            _ => {
                return Err(io::Error::other(format!(
                    "unknown profile or option {flag}"
                )));
            }
        }
    }
    if signing.is_some() && output.is_none() {
        return Err(io::Error::other("--sign-key requires --out"));
    }
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(io::Error::other)?
        .as_secs();
    let mut evidence = repose_audit::collect_cra(project, now)?;
    let report = &mut evidence.report;
    let local = project.join(bundle::DEFAULT_ROOT_PUB);
    let supplied_anchors = !anchors.is_empty();
    let key_paths: Vec<&Path> = if supplied_anchors {
        anchors
    } else {
        vec![local.as_path()]
    };
    let deployment = project.join(bundle::DEFAULT_BUNDLE_DIR);
    let mut integrity = Finding {
        id: "deployment",
        reference: "Annex I Part I (2)(f)",
        status: Status::Missing,
        evidence: "deployment/manifest.json",
        detail: "Provide signed deployment and trust store".into(),
        sha384: None,
    };
    if deployment.try_exists()? || supplied_anchors {
        match verify(project, &key_paths, now) {
            Ok((manifest, digest, root, signers)) => {
                report.findings.push(config_drift(project, &manifest));
                integrity.status = Status::Verified;
                integrity.sha384 = Some(digest.to_string());
                let signer_note = if signers > 1 {
                    format!(", {signers} signers")
                } else {
                    String::new()
                };
                integrity.detail = format!(
                    "{} v{}, {:?}{}, root {} ({})",
                    manifest.bundle_id.escape_default(),
                    manifest.bundle_version,
                    manifest.verification_policy,
                    signer_note,
                    root,
                    if supplied_anchors {
                        "supplied"
                    } else {
                        "project-local"
                    }
                );
            }
            Err(e) => {
                integrity.status = Status::Failed;
                integrity.detail = e.to_string().escape_default().to_string();
            }
        }
    }
    report.findings.push(integrity);
    if !supplied_anchors {
        report.findings.push(Finding {
            id: "trust-anchor",
            reference: "Annex I Part I (2)(f)",
            status: Status::Review,
            evidence: "trust/root.pub.json",
            detail: "Confirm root fingerprint independently or supply --root-pub".into(),
            sha384: None,
        });
    }
    let mut bytes = serde_json::to_vec_pretty(report)?;
    bytes.push(b'\n');
    if let Some(dir) = output {
        let key = if let Some(path) = signing {
            let key = crypto::HybridSigningKey::load_json(path)?;
            let store =
                crypto::SignedTrustStore::load_json(&project.join(bundle::DEFAULT_TRUST_STORE))?;
            let roots = load_root_keys(&key_paths)?;
            store.verify_with_roots(&roots, 1)?.lookup_active_key(
                key.key_id(),
                crypto::KeyRole::Audit,
                Some(now),
            )?;
            Some(key)
        } else {
            None
        };
        let parent = dir
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new("."));
        // Exporting into a verified bundle would invalidate its signature checks.
        if deployment.try_exists()?
            && parent
                .canonicalize()?
                .starts_with(deployment.canonicalize()?)
        {
            return Err(io::Error::other("export evidence outside deployment/"));
        }
        let stage = tempfile::tempdir_in(parent)?;
        fs::write(stage.path().join("report.json"), &bytes)?;
        if let Some(sbom) = evidence.sbom {
            fs::write(stage.path().join("sbom.cdx.json"), sbom)?;
        }
        if let Some(key) = key {
            fs::write(
                stage.path().join("report.ed25519"),
                key.sign_raw_ed25519_bytes(&bytes),
            )?;
            fs::write(
                stage.path().join("report.ml-dsa-65"),
                key.sign_raw_ml_dsa_65_bytes(&bytes),
            )?;
            eprintln!("audit signer {}", key.key_id());
        }
        if dir.try_exists()? {
            return Err(io::Error::other("output directory already exists"));
        }
        fs::rename(stage.path(), dir)?;
    }
    if json {
        std::io::Write::write_all(&mut io::stdout().lock(), &bytes)?;
    } else {
        println!("EU Cyber Resilience Act · readiness evidence\n");
        for f in &report.findings {
            println!(
                "{:<10} {:<20} {}  {}",
                format!("{:?}", f.status),
                f.id,
                f.evidence,
                f.detail
            );
        }
        println!("\n{}", report.scope);
    }
    Ok(report.blocked(strict))
}

fn config_drift(project: &Path, manifest: &crypto::DeploymentManifest) -> Finding {
    let mut result = Finding {
        id: "config-match",
        reference: "Annex I Part I (2)(f)",
        evidence: "copperconfig.ron",
        status: Status::Missing,
        detail: "Compare the project configuration with the signed deployment".into(),
        sha384: None,
    };
    match crypto::read_bounded_regular_file_no_symlink(
        &project.join(result.evidence),
        crypto::DEFAULT_MAX_ARTIFACT_BYTES,
    ) {
        Ok(bytes) => {
            let hash = crypto::Sha384Digest::from_bytes(&bytes);
            result.sha384 = Some(hash.to_string());
            if manifest.artifacts.iter().any(|a| {
                a.kind == crypto::BundleArtifactKind::CopperConfig
                    && a.path == result.evidence
                    && hash.ct_matches(&a.sha384)
            }) {
                result.status = Status::Verified;
                result.detail = "Matches signed configuration".into();
            } else {
                result.status = Status::Failed;
                result.detail =
                    "No matching signed copperconfig.ron. Review changes before re-signing".into();
            }
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => {
            result.status = Status::Failed;
            result.detail = e.to_string().escape_default().to_string();
        }
    }
    result
}

fn load_root_keys(anchors: &[&Path]) -> io::Result<Vec<crypto::HybridVerifyingKey>> {
    anchors
        .iter()
        .map(|path| crypto::HybridVerifyingKey::load_json(path))
        .collect()
}

fn verify(
    project: &Path,
    anchors: &[&Path],
    now: u64,
) -> io::Result<(
    crypto::DeploymentManifest,
    crypto::Sha384Digest,
    crypto::KeyId,
    usize,
)> {
    let keys = load_root_keys(anchors)?;
    let primary_root = keys
        .first()
        .ok_or_else(|| io::Error::other("missing root public key"))?
        .key_id;
    let signed = crypto::SignedTrustStore::load_json(&project.join(bundle::DEFAULT_TRUST_STORE))?;
    let store = signed.verify_with_roots(&keys, 1)?;
    let (manifest, digest, signers) = crypto::verify_deployment_directory(
        &project.join(bundle::DEFAULT_BUNDLE_DIR),
        store,
        &crypto::VerifyBundleOptions {
            min_bundle_version: 1,
            min_deployment_signatures: 1,
            now_unix_s: Some(now),
            allow_extra_files: false,
            max_artifact_bytes: crypto::DEFAULT_MAX_ARTIFACT_BYTES,
        },
    )?;
    Ok((manifest, digest, primary_root, signers))
}
