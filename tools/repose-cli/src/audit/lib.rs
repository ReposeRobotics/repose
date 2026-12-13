//! Offline CRA evidence collection for Rust projects. No project code is executed.
//! Findings describe evidence, never legal conformity or product classification.

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sha2::{Digest, Sha384};
use std::fs;
use std::io::{self, Read};
use std::path::Path;

/// Marks an unanswered field in documents created by `repose audit init`.
pub const TEMPLATE_MARKER: &str = "TODO(repose-cra)";

/// Result of a narrow evidence check. Review items always require human judgement.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Verified,
    Present,
    Review,
    Missing,
    Failed,
}

#[derive(Debug, Serialize)]
pub struct Finding {
    pub id: &'static str,
    pub reference: &'static str,
    pub status: Status,
    pub evidence: &'static str,
    pub detail: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sha384: Option<String>,
}

#[derive(Debug, Serialize)]
pub struct Report {
    pub schema: &'static str,
    pub regulation: &'static str,
    pub scope: &'static str,
    pub tool_version: &'static str,
    pub generated_unix_s: u64,
    pub findings: Vec<Finding>,
    pub sbom_sha384: Option<String>,
}

impl Report {
    /// Failed checks always block. Strict mode also blocks missing evidence.
    pub fn blocked(&self, strict: bool) -> bool {
        self.findings
            .iter()
            .any(|f| f.status == Status::Failed || (strict && f.status == Status::Missing))
    }
}

/// The SBOM bytes are exactly those covered by the report digest.
pub struct Evidence {
    pub report: Report,
    pub sbom: Option<Vec<u8>>,
}

fn digest(bytes: &[u8]) -> String {
    hex::encode(Sha384::digest(bytes))
}

// Paths are fixed by the profile. Reject linked parents as well as linked files.
fn read(root: &Path, relative: &str) -> io::Result<Vec<u8>> {
    const LIMIT: u64 = 16 * 1024 * 1024;
    let mut path = root.to_path_buf();
    for part in Path::new(relative).iter() {
        path.push(part);
        if fs::symlink_metadata(&path)?.is_symlink() {
            return Err(io::Error::other("symlink rejected"));
        }
    }
    let meta = fs::metadata(&path)?;
    if !meta.is_file() || meta.len() > LIMIT {
        return Err(io::Error::other("expected regular file up to 16 MiB"));
    }
    let mut bytes = Vec::new();
    fs::File::open(path)?
        .take(LIMIT + 1)
        .read_to_end(&mut bytes)?;
    if bytes.len() as u64 > LIMIT || bytes.iter().all(u8::is_ascii_whitespace) {
        return Err(io::Error::other("empty or oversized evidence"));
    }
    Ok(bytes)
}

#[derive(Deserialize)]
struct Lock {
    package: Vec<Package>,
}
#[derive(Deserialize)]
struct Package {
    name: String,
    version: String,
    checksum: Option<String>,
    source: Option<String>,
}

fn inventory(bytes: &[u8]) -> io::Result<(Vec<u8>, usize)> {
    let lock: Lock =
        toml::from_str(std::str::from_utf8(bytes).map_err(|_| io::Error::other("invalid UTF-8"))?)
            .map_err(|_| io::Error::other("invalid Cargo.lock package list"))?;
    if lock.package.is_empty() {
        return Err(io::Error::other("empty package list"));
    }
    let mut components = Vec::new();
    for (index, package) in lock.package.into_iter().enumerate() {
        if package.name.trim().is_empty() || package.version.trim().is_empty() {
            return Err(io::Error::other("missing package name or version"));
        }
        let mut component = json!({
            "type": "library", "bom-ref": format!("cargo-{}", index+1),
            "name": package.name, "version": package.version,
        });
        if package.source.as_deref()
            == Some("registry+https://github.com/rust-lang/crates.io-index")
        {
            component["purl"] = json!(format!("pkg:cargo/{}@{}", package.name, package.version));
        }
        if let Some(checksum) = package.checksum {
            if checksum.len() != 64 || !checksum.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err(io::Error::other("invalid package checksum"));
            }
            component["hashes"] = json!([{"alg":"SHA-256","content":checksum}]);
        }
        components.push(component);
    }
    let count = components.len();
    let bom =
        json!({"bomFormat":"CycloneDX","specVersion":"1.6","version":1,"components":components});
    Ok((serde_json::to_vec_pretty(&bom)?, count))
}

const CHECKS: &[(&str, &str, &str, &str)] = &[
    (
        "project",
        "Annex VII (1)",
        "Cargo.toml",
        "Identify the project and released version",
    ),
    (
        "inventory",
        "Annex I Part II (1)",
        "Cargo.lock",
        "Generate a lockfile and reconcile the inventory with the shipped build",
    ),
    (
        "vulnerabilities",
        "Annex I Parts I and II",
        "compliance/cra/cargo-audit.json",
        "Review a current cargo audit --json report against the shipped lockfile",
    ),
    (
        "scope",
        "Arts. 2, 3, 24, 32",
        "compliance/cra/applicability.md",
        "Confirm economic role, product scope, class and assessment route",
    ),
    (
        "risk",
        "Art. 13, Annex I Part I",
        "compliance/cra/risk-assessment.md",
        "Review threats, intended use and residual risk",
    ),
    (
        "defaults",
        "Annex I Part I (2)(b)",
        "compliance/cra/secure-defaults.md",
        "Test initial configuration and secure reset",
    ),
    (
        "disclosure",
        "Annex I Part II (5–6)",
        "SECURITY.md",
        "Check coordinated disclosure process and reporting contact",
    ),
    (
        "support",
        "Art. 13, Annex II",
        "compliance/cra/support.md",
        "Confirm support period, end date and user instructions",
    ),
    (
        "updates",
        "Annex I Part II (2, 7–8)",
        "compliance/cra/updates.md",
        "Review remediation and secure update delivery",
    ),
    (
        "reporting",
        "Arts. 14, 24",
        "compliance/cra/incident-response.md",
        "Confirm reporting owners, deadlines and escalation",
    ),
    (
        "testing",
        "Annex I Part II (3)",
        "compliance/cra/security-tests.md",
        "Review security test results for this release",
    ),
    (
        "technical-file",
        "Art. 31, Annex VII",
        "compliance/cra/technical-documentation.md",
        "Review design, build, verification and conformity evidence",
    ),
];

/// Collect selected CRA evidence from a project directory at a caller-supplied time.
pub fn collect_cra(root: &Path, generated_unix_s: u64) -> io::Result<Evidence> {
    if !root.is_dir() {
        return Err(io::Error::other("expected a project directory"));
    }
    let mut findings = Vec::new();
    let mut sbom = None;
    for &(id, reference, evidence, action) in CHECKS {
        let mut finding = Finding {
            id,
            reference,
            status: Status::Missing,
            evidence,
            detail: action.into(),
            sha384: None,
        };
        match read(root, evidence) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => {
                finding.status = Status::Failed;
                finding.detail = e.to_string();
            }
            Ok(bytes) => {
                finding.sha384 = Some(digest(&bytes));
                let check = match id {
                    "project" => project_detail(&bytes).map(|name| (Status::Present, name)),
                    "inventory" => inventory(&bytes).map(|(data, n)| {
                        sbom = Some(data);
                        (
                            Status::Present,
                            format!("{n} locked packages, reconcile with shipped build"),
                        )
                    }),
                    "vulnerabilities" => advisory_result(&bytes),
                    _ => document(&bytes, action),
                };
                match check {
                    Ok((status, detail)) => {
                        finding.status = status;
                        finding.detail = detail;
                    }
                    Err(e) => {
                        finding.status = Status::Failed;
                        finding.detail = e.to_string();
                    }
                }
            }
        }
        findings.push(finding);
    }
    findings.push(Finding {
        id: "assessment",
        reference: "Art. 32",
        status: Status::Review,
        evidence: "manual",
        detail: "Determine applicability and assess all relevant requirements".into(),
        sha384: None,
    });
    let report = Report {
        schema: "repose.cra-evidence.v1",
        regulation: "https://eur-lex.europa.eu/eli/reg/2024/2847/oj/eng",
        scope: "Selected CRA evidence only. Human assessment required.",
        tool_version: env!("CARGO_PKG_VERSION"),
        generated_unix_s,
        findings,
        sbom_sha384: sbom.as_deref().map(digest),
    };
    Ok(Evidence { report, sbom })
}

fn document(bytes: &[u8], action: &str) -> io::Result<(Status, String)> {
    let text =
        std::str::from_utf8(bytes).map_err(|_| io::Error::other("expected UTF-8 documentation"))?;
    Ok(match text.matches(TEMPLATE_MARKER).count() {
        0 => (Status::Present, action.to_owned()),
        open => (
            Status::Missing,
            format!("{open} unanswered {TEMPLATE_MARKER} fields. {action}"),
        ),
    })
}

fn project_detail(bytes: &[u8]) -> io::Result<String> {
    let manifest: toml::Value =
        toml::from_str(std::str::from_utf8(bytes).map_err(|_| io::Error::other("invalid UTF-8"))?)
            .map_err(|_| io::Error::other("invalid Cargo.toml"))?;
    if let Some(package) = manifest.get("package")
        && let Some(name) = package.get("name").and_then(toml::Value::as_str)
    {
        let version = package
            .get("version")
            .and_then(toml::Value::as_str)
            .unwrap_or("version unspecified or inherited");
        return Ok(format!(
            "{} {}",
            name.escape_default(),
            version.escape_default()
        ));
    }
    if manifest.get("workspace").is_some_and(toml::Value::is_table) {
        return Ok("Cargo workspace".into());
    }
    Err(io::Error::other("expected Cargo package or workspace"))
}

fn advisory_result(bytes: &[u8]) -> io::Result<(Status, String)> {
    #[derive(Deserialize)]
    struct Scan {
        vulnerabilities: Vulnerabilities,
        #[serde(default)]
        warnings: std::collections::BTreeMap<String, Vec<Value>>,
    }
    #[derive(Deserialize)]
    struct Vulnerabilities {
        found: bool,
        count: usize,
        list: Vec<Value>,
    }
    let scan: Scan =
        serde_json::from_slice(bytes).map_err(|_| io::Error::other("invalid cargo audit JSON"))?;
    let warnings: usize = scan.warnings.values().map(Vec::len).sum();
    let v = scan.vulnerabilities;
    if v.found != (v.count > 0) || v.count != v.list.len() {
        return Err(io::Error::other("inconsistent vulnerability count"));
    }
    Ok((
        if v.found {
            Status::Failed
        } else {
            Status::Present
        },
        format!(
            "{} reported vulnerabilities, {warnings} warnings, review scope and freshness",
            v.count
        ),
    ))
}
