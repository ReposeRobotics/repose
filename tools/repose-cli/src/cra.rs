//! Repose CLI integration for the CRA readiness profile.
use crate::{bundle, crypto};
use repose_audit::{Finding, Status};
use std::fs;
use std::io::{self, Write};
use std::path::Path;
use std::process::ExitCode;
use std::time::{SystemTime, UNIX_EPOCH};

const HELP: &str = "Usage: repose audit [cra] [options]
       repose audit init [--project DIR] [--no-ci]

Collect selected EU Cyber Resilience Act evidence offline.
  --project DIR     Project root (default current directory)
  --root-pub FILE   Independent verification key (default project trust/root.pub.json)
  --json            Print the report as JSON
  --out DIR         Export report.json and available sbom.cdx.json to a new directory
  --sign-key FILE   Sign the exported report with an authorized audit key
  --strict          Also block on missing evidence or unanswered template fields

`repose audit init` writes SECURITY.md, compliance/cra/ templates and a GitHub
Actions workflow without overwriting existing files.

Exit codes: 0 collected, 1 command error, 2 failed checks or strict gaps.
Document presence does not establish conformity.";

pub fn run(args: &[String]) -> ExitCode {
    if args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }
    if args.first().is_some_and(|a| a == "init") {
        return match init(&args[1..]) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                crate::ui::error("repose audit init", &e);
                ExitCode::FAILURE
            }
        };
    }
    match collect(args) {
        Ok(true) => ExitCode::from(2),
        Ok(false) => ExitCode::SUCCESS,
        Err(e) => {
            crate::ui::error("repose audit", &e);
            ExitCode::FAILURE
        }
    }
}

/// Reusable workflow ref used by scaffolded downstream CI.
const REPOSE_WORKFLOW_REF: &str = "v0.11";

const TEMPLATES: &[(&str, &str)] = &[
    ("SECURITY.md", include_str!("../templates/cra/SECURITY.md")),
    (
        "compliance/cra/README.md",
        include_str!("../templates/cra/README.md"),
    ),
    (
        "compliance/cra/applicability.md",
        include_str!("../templates/cra/applicability.md"),
    ),
    (
        "compliance/cra/risk-assessment.md",
        include_str!("../templates/cra/risk-assessment.md"),
    ),
    (
        "compliance/cra/secure-defaults.md",
        include_str!("../templates/cra/secure-defaults.md"),
    ),
    (
        "compliance/cra/security-tests.md",
        include_str!("../templates/cra/security-tests.md"),
    ),
    (
        "compliance/cra/support.md",
        include_str!("../templates/cra/support.md"),
    ),
    (
        "compliance/cra/updates.md",
        include_str!("../templates/cra/updates.md"),
    ),
    (
        "compliance/cra/incident-response.md",
        include_str!("../templates/cra/incident-response.md"),
    ),
    (
        "compliance/cra/technical-documentation.md",
        include_str!("../templates/cra/technical-documentation.md"),
    ),
];

const CI_WORKFLOW: (&str, &str) = (
    ".github/workflows/repose-ci.yml",
    include_str!("../templates/cra/repose-ci.yml"),
);

fn init(args: &[String]) -> io::Result<()> {
    let mut project = Path::new(".");
    let mut ci = true;
    let mut args = args.iter().map(String::as_str);
    while let Some(flag) = args.next() {
        match flag {
            "--project" => {
                project = args
                    .next()
                    .filter(|s| !s.is_empty() && !s.starts_with("--"))
                    .map(Path::new)
                    .ok_or_else(|| io::Error::other("--project requires a path"))?;
            }
            "--no-ci" => ci = false,
            _ => return Err(io::Error::other(format!("unknown option {flag}"))),
        }
    }
    let written = scaffold(project, ci)?;
    let mut out = io::stdout().lock();
    for (path, created) in &written {
        writeln!(
            out,
            "{:<8} {path}",
            if *created { "created" } else { "kept" }
        )?;
    }
    writeln!(
        out,
        "\nReplace every {} in these files, then run `repose audit`.",
        repose_audit::TEMPLATE_MARKER
    )?;
    if ci {
        writeln!(
            out,
            "Commit {} to run cargo audit and collect evidence in CI.",
            CI_WORKFLOW.0
        )?;
    }
    Ok(())
}

/// Write CRA templates into `project`, keeping existing files. Returns each path and whether it was created.
pub fn scaffold(project: &Path, ci: bool) -> io::Result<Vec<(&'static str, bool)>> {
    if !project.is_dir() {
        return Err(io::Error::other("expected a project directory"));
    }
    let name = project_name(project);
    let verify_bundle = project.join(bundle::DEFAULT_BUNDLE_DIR).is_dir();
    let mut written = Vec::new();
    for &(relative, template) in TEMPLATES.iter().chain(ci.then_some(&CI_WORKFLOW)) {
        let body = template
            .replace("{{project}}", &name)
            .replace("{{repose_ref}}", REPOSE_WORKFLOW_REF)
            .replace(
                "verify-bundle: true",
                if verify_bundle {
                    "verify-bundle: true"
                } else {
                    "verify-bundle: false"
                },
            );
        written.push((relative, write_new(project, relative, body.as_bytes())?));
    }
    Ok(written)
}

// Refuse linked directories so templates never land outside the project.
pub(crate) fn write_new(project: &Path, relative: &str, bytes: &[u8]) -> io::Result<bool> {
    let path = project.join(relative);
    if let Some(parent) = Path::new(relative).parent() {
        let mut dir = project.to_path_buf();
        for part in parent.iter() {
            dir.push(part);
            match fs::symlink_metadata(&dir) {
                Ok(meta) if meta.is_symlink() || !meta.is_dir() => {
                    return Err(io::Error::other(format!(
                        "{} is not a regular directory",
                        dir.display()
                    )));
                }
                Ok(_) => {}
                Err(e) if e.kind() == io::ErrorKind::NotFound => fs::create_dir(&dir)?,
                Err(e) => return Err(e),
            }
        }
    }
    match fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&path)
    {
        Ok(mut file) => {
            file.write_all(bytes)?;
            Ok(true)
        }
        Err(e) if e.kind() == io::ErrorKind::AlreadyExists => Ok(false),
        Err(e) => Err(e),
    }
}

fn project_name(project: &Path) -> String {
    let from_manifest = fs::read_to_string(project.join("Cargo.toml"))
        .ok()
        .and_then(|text| toml::from_str::<toml::Value>(&text).ok())
        .and_then(|manifest| {
            manifest
                .get("package")?
                .get("name")?
                .as_str()
                .map(str::to_owned)
        });
    from_manifest
        .or_else(|| {
            project
                .canonicalize()
                .ok()?
                .file_name()?
                .to_str()
                .map(str::to_owned)
        })
        .filter(|name| {
            !name.is_empty()
                && name
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'))
        })
        .unwrap_or_else(|| "This product".into())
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

pub(super) fn config_drift(project: &Path, manifest: &crypto::DeploymentManifest) -> Finding {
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

pub(super) fn verify(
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
