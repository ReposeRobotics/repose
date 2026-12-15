use std::{fs, path::Path, process::Command};

fn invoke(root: &Path, args: &[&str], ok: bool) -> String {
    let output = Command::new(env!("CARGO_BIN_EXE_repose"))
        .current_dir(root)
        .args(args)
        .env("PATH", root)
        .output()
        .unwrap();
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(output.status.success(), ok, "{args:?} {text}");
    text
}

fn app(root: &Path, dependency: &str, bridge: &str, config: &str) {
    fs::write(
        root.join("Cargo.toml"),
        format!("[package]\nname='demo'\nversion='0.1.0'\n[dependencies]\n{dependency}='1'"),
    )
    .unwrap();
    fs::write(
        root.join("copperconfig.ron"),
        format!("(bridges:[(type:\"{bridge}\",config:{{{config}}})])"),
    )
    .unwrap();
}

#[test]
fn rejects_motion_starters_and_unattended_hardware() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    assert!(
        invoke(root, &["new", "demo", "--example", "unknown"], false).contains("unknown example")
    );
    assert!(
        invoke(
            root,
            &["new", "demo", "--robot", "ur5e", "--example", "joint"],
            false
        )
        .contains("simulator")
    );
    assert!(!root.join("demo").exists());
    app(
        root,
        "repose-ur",
        "repose_ur::CuUrBridge",
        r#""address":"localhost:30004""#,
    );
    assert!(invoke(root, &["run"], false).contains("Physical robot"));
    assert!(invoke(root, &["run", "--hardware"], false).contains("Missing deployment"));
    invoke(root, &["bundle", "init", "--robot", "ur5e"], true);
    assert!(invoke(root, &["run", "--hardware"], false).contains("interactive terminal"));
    assert!(invoke(root, &["run", "--hardware", "--headless"], false).contains("simulation-only"));
}

#[cfg(unix)]
#[test]
fn viewer_release_headless_and_integrity_checks() {
    use std::os::unix::fs::PermissionsExt;
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    app(
        root,
        "repose-mujoco-sim",
        "sim::SimRobot<5>",
        r#""host":"127.0.0.1","port":55091"#,
    );
    fs::create_dir(root.join(".cargo")).unwrap();
    fs::create_dir(root.join("sim")).unwrap();
    fs::write(
        root.join(".cargo/config.toml"),
        "[target.'cfg(unix)']\nrunner=['python3','sim/run.py','demo']",
    )
    .unwrap();
    for file in ["sim/run.py", "sim/sidecar.py"] {
        fs::write(root.join(file), "").unwrap();
    }
    let cargo = root.join("cargo");
    fs::write(&cargo, "#!/bin/sh\necho invoked \"$@\"\n").unwrap();
    fs::set_permissions(&cargo, fs::Permissions::from_mode(0o755)).unwrap();
    assert!(invoke(root, &["run"], true).contains("invoked run --bin demo -- --viewer"));
    invoke(root, &["bundle", "init", "--robot", "so_arm"], true);
    fs::write(root.join("Cargo.lock"), "").unwrap();
    let out = invoke(root, &["run", "--release", "--headless"], true);
    assert!(out.contains("invoked run --bin demo --release --locked"));
    assert!(!out.contains("--viewer"));
    let path = root.join("copperconfig.ron");
    fs::write(&path, format!("{}\n", fs::read_to_string(&path).unwrap())).unwrap();
    let drift = invoke(root, &["run"], false);
    assert!(drift.contains("No matching signed"));
    assert!(!drift.contains("invoked"));
    app(
        root,
        "repose-mujoco-sim",
        "sim::SimRobot<5>",
        r#""host":"example.org","port":55091"#,
    );
    assert!(invoke(root, &["run"], false).contains("local MuJoCo"));
}
