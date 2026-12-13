use serde_json::Value;
use sha2::{Digest, Sha384};
use std::fs;
use std::path::Path;
use std::process::{Command, Output};

fn run(dir: &Path, args: &[&str], code: i32) -> Output {
    let output = Command::new(env!("CARGO_BIN_EXE_repose"))
        .current_dir(dir)
        .args(args)
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(code), "{args:?} {output:?}");
    output
}

fn fixture() -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    fs::write(
        dir.path().join("Cargo.toml"),
        "[package]\nname='cell'\nversion='1.2.3'",
    )
    .unwrap();
    fs::write(
        dir.path().join("Cargo.lock"),
        "version=4\n[[package]]\nname='cell'\nversion='1.2.3'",
    )
    .unwrap();
    fs::write(dir.path().join("copperconfig.ron"), "(tasks: [], cnx: [])").unwrap();
    dir
}

#[test]
fn offline_collection_and_ci_gaps() {
    let tmp = fixture();
    let p = tmp.path();
    let out = run(p, &["audit"], 0);
    assert!(
        String::from_utf8(out.stdout)
            .unwrap()
            .contains("cell 1.2.3")
    );
    let out = run(
        p,
        &["audit", "cra", "--strict", "--json", "--out", "review"],
        2,
    );
    assert_eq!(out.stdout, fs::read(p.join("review/report.json")).unwrap());
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    let bom = fs::read(p.join("review/sbom.cdx.json")).unwrap();
    assert_eq!(report["sbom_sha384"], hex::encode(Sha384::digest(&bom)));
    let data: Value = serde_json::from_slice(&bom).unwrap();
    assert_eq!(data["components"][0]["name"], "cell");
    assert!(
        report["findings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|f| f["id"] == "risk" && f["status"] == "missing")
    );
    run(p, &["audit", "--out", "review"], 1);
    run(p, &["audit", "unknown"], 1);
    run(p, &["audit", "--project", "missing"], 1);
    run(p, &["audit", "--sign-key", "secret"], 1);
}

#[test]
fn report_signatures_and_deployment_tampering() {
    let tmp = fixture();
    let p = tmp.path();
    run(p, &["bundle", "init", "--robot", "igus_rebel"], 0);
    run(
        p,
        &[
            "audit",
            "--out",
            "wrong",
            "--sign-key",
            ".repose/keys/deploy.key.json",
        ],
        1,
    );
    assert!(!p.join("wrong").exists());
    run(p, &["audit", "--out", "deployment/report"], 1);
    assert!(!p.join("deployment/report").exists());
    let output = run(
        p,
        &[
            "audit",
            "--json",
            "--out",
            "signed",
            "--sign-key",
            ".repose/keys/audit.key.json",
            "--root-pub",
            "trust/root.pub.json",
        ],
        0,
    );
    let report: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert!(
        report["findings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|f| f["id"] == "deployment" && f["status"] == "verified")
    );
    let key: Value =
        serde_json::from_slice(&fs::read(p.join("trust/audit.pub.json")).unwrap()).unwrap();
    let verify = [
        "verify",
        "file",
        "--file",
        "signed/report.json",
        "--key-id",
        key["key_id"].as_str().unwrap(),
        "--role",
        "audit",
        "--ed25519",
        "signed/report.ed25519",
        "--mldsa65",
        "signed/report.ml-dsa-65",
    ];
    run(p, &verify, 0);
    fs::write(p.join("signed/report.json"), "{}").unwrap();
    run(p, &verify, 1);
    fs::write(p.join("copperconfig.ron"), "edited after signing").unwrap();
    let drift = run(p, &["audit"], 2);
    assert!(String::from_utf8_lossy(&drift.stdout).contains("No matching signed"));
    fs::write(p.join("copperconfig.ron"), "(tasks: [], cnx: [])").unwrap();
    fs::write(p.join("deployment/copperconfig.ron"), "changed").unwrap();
    run(p, &["audit"], 2);
}

#[test]
fn malformed_evidence_and_reported_vulnerabilities_block() {
    let tmp = fixture();
    let p = tmp.path();
    fs::create_dir_all(p.join("compliance/cra")).unwrap();
    let scan = p.join("compliance/cra/cargo-audit.json");
    for content in [
        "{}",
        r#"{"vulnerabilities":{"count":1,"found":true,"list":[{}]}}"#,
        r#"{"vulnerabilities":{"count":0,"found":true,"list":[]}}"#,
    ] {
        fs::write(&scan, content).unwrap();
        run(p, &["audit"], 2);
    }
    fs::write(
        scan,
        r#"{"vulnerabilities":{"count":0,"found":false,"list":[]}}"#,
    )
    .unwrap();
    run(p, &["audit"], 0);
    fs::write(p.join("Cargo.lock"), "bad lockfile").unwrap();
    run(p, &["audit"], 2);
}

#[cfg(unix)]
#[test]
fn linked_evidence_is_rejected() {
    let tmp = fixture();
    std::os::unix::fs::symlink("Cargo.toml", tmp.path().join("SECURITY.md")).unwrap();
    run(tmp.path(), &["audit"], 2);
}

#[test]
fn init_scaffolds_templates_that_block_strict_until_answered() {
    let tmp = fixture();
    let p = tmp.path();
    fs::write(p.join("SECURITY.md"), "Existing policy").unwrap();
    let out = run(p, &["audit", "init"], 0);
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(stdout.contains("kept     SECURITY.md"));
    assert!(stdout.contains("created  compliance/cra/risk-assessment.md"));
    assert_eq!(
        fs::read_to_string(p.join("SECURITY.md")).unwrap(),
        "Existing policy"
    );
    let risk = fs::read_to_string(p.join("compliance/cra/risk-assessment.md")).unwrap();
    assert!(risk.starts_with("# cell cybersecurity risk assessment"));
    let ci = fs::read_to_string(p.join(".github/workflows/repose-ci.yml")).unwrap();
    assert!(ci.contains("repose-project-ci.yml@v0."));
    assert!(ci.contains("verify-bundle: false"));
    assert!(!ci.contains("{{repose_ref}}"));

    let out = run(p, &["audit", "--json"], 0);
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    let finding = |id: &str| {
        report["findings"]
            .as_array()
            .unwrap()
            .iter()
            .find(|f| f["id"] == id)
            .unwrap()
            .clone()
    };
    assert_eq!(finding("risk")["status"], "missing");
    assert!(
        finding("risk")["detail"]
            .as_str()
            .unwrap()
            .contains("unanswered TODO(repose-cra)")
    );
    assert_eq!(finding("disclosure")["status"], "present");
    run(p, &["audit", "--strict"], 2);

    for entry in fs::read_dir(p.join("compliance/cra")).unwrap() {
        let path = entry.unwrap().path();
        let text = fs::read_to_string(&path).unwrap();
        fs::write(&path, text.replace("TODO(repose-cra)", "answered")).unwrap();
    }
    fs::write(
        p.join("compliance/cra/cargo-audit.json"),
        r#"{"vulnerabilities":{"count":0,"found":false,"list":[]}}"#,
    )
    .unwrap();
    let out = run(p, &["audit", "--json"], 0);
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert!(
        report["findings"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|f| f["evidence"].as_str().unwrap().ends_with(".md"))
            .all(|f| f["status"] == "present")
    );

    let again = run(p, &["audit", "init", "--no-ci"], 0);
    assert!(!String::from_utf8(again.stdout).unwrap().contains("created"));
    run(p, &["audit", "init", "--bogus"], 1);
    run(p, &["audit", "init", "--project", "missing"], 1);
}

#[cfg(unix)]
#[test]
fn init_refuses_linked_directories() {
    let tmp = fixture();
    let outside = tempfile::tempdir().unwrap();
    std::os::unix::fs::symlink(outside.path(), tmp.path().join("compliance")).unwrap();
    run(tmp.path(), &["audit", "init"], 1);
    assert!(fs::read_dir(outside.path()).unwrap().next().is_none());
}
