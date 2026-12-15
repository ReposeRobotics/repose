use serde_json::Value;
use std::{
    fs,
    path::Path,
    process::{Command, Output},
};

fn run(root: &Path, args: &[&str], code: i32) -> Output {
    let out = Command::new(env!("CARGO_BIN_EXE_repose"))
        .current_dir(root)
        .args(args)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(code), "{out:?}");
    assert!(!out.stdout.contains(&27));
    assert!(!out.stderr.contains(&27));
    out
}

#[test]
fn redirected_commands_do_not_prompt_or_style() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let home = String::from_utf8(run(root, &[], 0).stdout).unwrap();
    assert!(home.contains("Repose") && home.contains("doctor"));
    let typo = run(root, &["staus"], 1);
    assert!(String::from_utf8_lossy(&typo.stderr).contains("repose status"));
    run(root, &["new"], 1);
    let status = run(root, &["status", "--json"], 2);
    let value: Value = serde_json::from_slice(&status.stdout).unwrap();
    assert_eq!(value["failed"], 1);
    let doctor = Command::new(env!("CARGO_BIN_EXE_repose"))
        .current_dir(root)
        .env("PATH", root)
        .args(["doctor", "--json"])
        .output()
        .unwrap();
    assert_eq!(doctor.status.code(), Some(2));
    let value: Value = serde_json::from_slice(&doctor.stdout).unwrap();
    assert_eq!(value["failed"], 3);
    assert_eq!(fs::read_dir(root).unwrap().count(), 0);
}

#[test]
fn overview_checks_signed_config_and_rejects_drift() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    fs::write(
        root.join("Cargo.toml"),
        "[package]\nname='demo'\nversion='1.0.0'",
    )
    .unwrap();
    fs::write(root.join("copperconfig.ron"), "(tasks: [])").unwrap();
    run(root, &["bundle", "init", "--robot", "so_arm"], 0);
    let home = String::from_utf8(run(root, &[], 0).stdout).unwrap();
    assert!(home.contains("so_arm") && home.contains("Matches signed configuration"));
    run(root, &["status"], 0);
    fs::write(root.join("copperconfig.ron"), "(tasks: [], cnx: [])").unwrap();
    let report = run(root, &["status", "--json"], 2);
    let value: Value = serde_json::from_slice(&report.stdout).unwrap();
    assert_eq!(value["failed"], 1);
    assert!(
        value["checks"]
            .as_array()
            .unwrap()
            .iter()
            .any(|row| row["label"] == "Configuration" && row["level"] == "failed")
    );
}
