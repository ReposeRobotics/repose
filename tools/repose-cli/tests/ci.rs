use std::fs;
use std::io::Write;
use std::process::{Command, Stdio};

fn cli(dir: &tempfile::TempDir) -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_repose"));
    cmd.current_dir(dir.path())
        .env("HOME", dir.path())
        .env_remove("REPOSE_CI_KEY")
        .arg("ci");
    cmd
}

#[test]
fn init_preserves_compliance_and_user_settings() {
    let d = tempfile::tempdir().unwrap();
    let workflows = d.path().join(".github/workflows");
    fs::create_dir_all(&workflows).unwrap();
    fs::write(workflows.join("repose-ci.yml"), "original").unwrap();
    assert!(cli(&d).arg("init").status().unwrap().success());
    let config = d.path().join(".repose/ci.toml");
    assert!(workflows.join("repose-gate.yml").is_file());
    fs::write(&config, "custom").unwrap();
    assert!(cli(&d).arg("init").status().unwrap().success());
    assert_eq!(fs::read_to_string(config).unwrap(), "custom");
    assert_eq!(
        fs::read_to_string(workflows.join("repose-ci.yml")).unwrap(),
        "original"
    );
}

#[test]
fn login_is_private_and_ci_ignores_saved_key() {
    let d = tempfile::tempdir().unwrap();
    let key = format!("rci_{}", "a".repeat(64));
    let mut child = cli(&d)
        .arg("login")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    writeln!(child.stdin.take().unwrap(), "{key}").unwrap();
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    assert!(!String::from_utf8_lossy(&out.stdout).contains(&key));
    let path = d.path().join(".config/repose/ci.key");
    assert_eq!(fs::read_to_string(&path).unwrap(), key);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(
            fs::metadata(path).unwrap().permissions().mode() & 0o777,
            0o600
        );
    }
    assert!(cli(&d).arg("init").status().unwrap().success());
    let result = cli(&d).arg("test").env("CI", "1").output().unwrap();
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("REPOSE_CI_KEY"));
}
