use std::fs;
use std::path::Path;
use std::process::Command;

fn run_repose(cwd: &Path, args: &[&str]) -> String {
    let bin = env!("CARGO_BIN_EXE_repose");
    let out = Command::new(bin)
        .current_dir(cwd)
        .args(args)
        .output()
        .expect("spawn repose");
    assert!(
        out.status.success(),
        "repose {:?} failed:\nstdout: {}\nstderr: {}",
        args,
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
    String::from_utf8_lossy(&out.stdout).into_owned()
}

fn run_repose_expect_fail(cwd: &Path, args: &[&str]) {
    let bin = env!("CARGO_BIN_EXE_repose");
    let out = Command::new(bin)
        .current_dir(cwd)
        .args(args)
        .output()
        .expect("spawn repose");
    assert!(
        !out.status.success(),
        "expected repose {:?} to fail, but it succeeded:\nstdout: {}",
        args,
        String::from_utf8_lossy(&out.stdout),
    );
}

#[test]
fn bundle_init_sign_verify_rotate_and_tamper_detection_work_with_defaults() {
    let tmp = tempfile::tempdir().unwrap();
    let project = tmp.path().join("my_arm");
    fs::create_dir_all(&project).unwrap();
    fs::write(
        project.join("Cargo.toml"),
        "[package]\nname = \"my_arm\"\nversion = \"0.2.0\"\nedition = \"2024\"\n",
    )
    .unwrap();
    fs::write(project.join("copperconfig.ron"), "(tasks: [], cnx: [])").unwrap();
    fs::write(project.join("robot.urdf"), "<robot name=\"my_arm\"/>").unwrap();
    fs::write(project.join("calibration.json"), r#"{"offsets":[0,0]}"#).unwrap();
    fs::write(project.join("policy.onnx"), b"ONNX-WEIGHTS-V1").unwrap();

    // 1. Default initialization creates gitignored keys, root-signed trust store, and signed deployment/.
    let init_out = run_repose(&project, &["bundle", "init", "--robot", "igus_rebel"]);
    assert!(init_out.contains("bundle_id=my_arm"));
    assert!(init_out.contains("bundle_version=1"));

    let gitignore = fs::read_to_string(project.join(".gitignore")).unwrap();
    assert!(gitignore.lines().any(|l| l.trim() == ".repose/keys/"));

    for rel in [
        ".repose/keys/root.key.json",
        ".repose/keys/deploy.key.json",
        ".repose/keys/audit.key.json",
        "trust/root.pub.json",
        "trust/trust-store.signed.json",
        "deployment/manifest.json",
        "deployment/manifest.ed25519",
        "deployment/manifest.ml-dsa-65",
        "deployment/copperconfig.ron",
        "deployment/robot.urdf",
        "deployment/calibration.json",
        "deployment/policy.onnx",
        "deployment/build-provenance.json",
    ] {
        assert!(project.join(rel).is_file(), "missing {rel}");
    }

    // 2. Zero-flag `repose bundle verify` and `repose verify bundle` succeed out of the box.
    let ver = run_repose(&project, &["bundle", "verify"]);
    assert!(ver.contains("verified bundle_id=my_arm bundle_version=1"));
    run_repose(&project, &["verify", "bundle"]);
    run_repose(&project, &["trust", "verify"]);

    // 3. Tampering deployment/policy.onnx fails verification.
    let orig_policy = fs::read(project.join("deployment/policy.onnx")).unwrap();
    fs::write(project.join("deployment/policy.onnx"), b"TAMPERED").unwrap();
    run_repose_expect_fail(&project, &["bundle", "verify"]);
    fs::write(project.join("deployment/policy.onnx"), orig_policy).unwrap();

    // 4. Updating project config + `repose bundle sign --from-project . --bump` produces v2.
    fs::write(
        project.join("copperconfig.ron"),
        "(tasks: [updated], cnx: [])",
    )
    .unwrap();
    let sign_out = run_repose(
        &project,
        &["bundle", "sign", "--from-project", ".", "--bump"],
    );
    assert!(sign_out.contains("bundle_version=2"));
    run_repose(&project, &["bundle", "verify", "--min-bundle-version", "2"]);

    // 5. Key rotation + revocation via `repose keygen` and `repose trust rotate`.
    let old_key_id = init_out
        .split_whitespace()
        .find_map(|tok| tok.strip_prefix("deploy_key_id="))
        .unwrap()
        .to_string();
    run_repose(
        &project,
        &[
            "keygen",
            "--out-key",
            ".repose/keys/deploy-v2.key.json",
            "--out-pub",
            "trust/deploy-v2.pub.json",
        ],
    );
    run_repose(
        &project,
        &[
            "trust",
            "rotate",
            "--root-key",
            ".repose/keys/root.key.json",
            "--add-key",
            "trust/deploy-v2.pub.json",
            "--role",
            "deployment",
            "--label",
            "deploy-v2",
            "--generation",
            "2",
            "--revoke",
            &old_key_id,
            "--reason",
            "scheduled rotation",
        ],
    );

    // Bundle signed by revoked deploy-v1 must now fail.
    run_repose_expect_fail(&project, &["bundle", "verify", "--min-store-version", "2"]);

    // Re-signing with rotated deploy-v2 key passes.
    run_repose(
        &project,
        &[
            "bundle",
            "sign",
            "--key",
            ".repose/keys/deploy-v2.key.json",
            "--bump",
        ],
    );
    let v3 = run_repose(
        &project,
        &[
            "bundle",
            "verify",
            "--min-bundle-version",
            "3",
            "--min-store-version",
            "2",
        ],
    );
    assert!(v3.contains("bundle_version=3"));

    // 6. Detached file sign + verify works cleanly.
    let sign_file = run_repose(
        &project,
        &[
            "sign",
            "--file",
            "policy.onnx",
            "--key",
            ".repose/keys/deploy-v2.key.json",
            "--out-ed25519",
            "policy.ed25519",
            "--out-mldsa65",
            "policy.mldsa65",
        ],
    );
    let new_key_id = sign_file
        .split_whitespace()
        .find_map(|tok| tok.strip_prefix("key_id="))
        .unwrap();
    run_repose(
        &project,
        &[
            "verify",
            "file",
            "--file",
            "policy.onnx",
            "--key-id",
            new_key_id,
            "--role",
            "deployment",
            "--ed25519",
            "policy.ed25519",
            "--mldsa65",
            "policy.mldsa65",
        ],
    );
}

#[test]
fn m_of_n_quorum_cli_workflow_is_opt_in_and_enforced() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();

    // Generate 3 root keys and 3 deployment keys.
    for name in ["r1", "r2", "r3", "d1", "d2", "d3"] {
        run_repose(
            root,
            &[
                "keygen",
                "--out-key",
                &format!("{name}.key.json"),
                "--out-pub",
                &format!("{name}.pub.json"),
            ],
        );
    }

    // Initialize a 2-of-3 trust store with only r1 signing first (distributed offline workflow).
    run_repose(
        root,
        &[
            "trust",
            "init",
            "--root-key",
            "r1.key.json",
            "--root-label",
            "root-1",
            "--root-threshold",
            "2",
            "--deployment-threshold",
            "2",
            "--add-key",
            "r2.pub.json",
            "root",
            "root-2",
            "--add-key",
            "r3.pub.json",
            "root",
            "root-3",
            "--add-key",
            "d1.pub.json",
            "deployment",
            "ci-signer",
            "--add-key",
            "d2.pub.json",
            "deployment",
            "safety-reviewer",
            "--add-key",
            "d3.pub.json",
            "deployment",
            "backup-reviewer",
            "--out",
            "trust-store.signed.json",
        ],
    );

    // 1-of-3 root signature fails verification.
    run_repose_expect_fail(
        root,
        &[
            "trust",
            "verify",
            "--store",
            "trust-store.signed.json",
            "--root-pub",
            "r1.pub.json",
            "--root-pub",
            "r2.pub.json",
            "--root-pub",
            "r3.pub.json",
        ],
    );

    // Offline root holder #2 co-signs the trust store -> 2-of-3 passes!
    run_repose(
        root,
        &[
            "trust",
            "cosign",
            "--store",
            "trust-store.signed.json",
            "--root-key",
            "r2.key.json",
        ],
    );
    let tv = run_repose(
        root,
        &[
            "trust",
            "verify",
            "--store",
            "trust-store.signed.json",
            "--root-pub",
            "r1.pub.json",
            "--root-pub",
            "r2.pub.json",
            "--root-pub",
            "r3.pub.json",
            "--min-root-threshold",
            "2",
        ],
    );
    assert!(tv.contains("root_threshold=2 deployment_threshold=2"));

    // Create a deployment bundle signed by d1 alone -> fails 2-of-3 deployment quorum.
    let bundle_dir = root.join("deployment");
    fs::create_dir_all(&bundle_dir).unwrap();
    fs::write(bundle_dir.join("copperconfig.ron"), "(tasks: [], cnx: [])").unwrap();
    run_repose(
        root,
        &[
            "bundle",
            "sign",
            "--dir",
            "deployment",
            "--key",
            "d1.key.json",
            "--bundle-id",
            "quorum-cell",
            "--bundle-version",
            "1",
            "--robot",
            "igus_rebel",
        ],
    );
    run_repose_expect_fail(
        root,
        &[
            "bundle",
            "verify",
            "--dir",
            "deployment",
            "--store",
            "trust-store.signed.json",
            "--root-pub",
            "r1.pub.json",
            "--root-pub",
            "r2.pub.json",
            "--root-pub",
            "r3.pub.json",
        ],
    );

    // Duplicate co-sign by d1 is rejected.
    run_repose_expect_fail(
        root,
        &[
            "bundle",
            "cosign",
            "--dir",
            "deployment",
            "--key",
            "d1.key.json",
        ],
    );

    // Safety reviewer d2 co-signs -> 2-of-3 bundle verification passes!
    run_repose(
        root,
        &[
            "bundle",
            "cosign",
            "--dir",
            "deployment",
            "--key",
            "d2.key.json",
        ],
    );
    let bv = run_repose(
        root,
        &[
            "bundle",
            "verify",
            "--dir",
            "deployment",
            "--store",
            "trust-store.signed.json",
            "--root-pub",
            "r1.pub.json",
            "--root-pub",
            "r2.pub.json",
            "--root-pub",
            "r3.pub.json",
        ],
    );
    assert!(bv.contains("signers=2"));

    // Requiring 3 signatures fails until d3 also co-signs.
    run_repose_expect_fail(
        root,
        &[
            "bundle",
            "verify",
            "--dir",
            "deployment",
            "--store",
            "trust-store.signed.json",
            "--root-pub",
            "r1.pub.json",
            "--root-pub",
            "r2.pub.json",
            "--root-pub",
            "r3.pub.json",
            "--min-signatures",
            "3",
        ],
    );
    run_repose(
        root,
        &[
            "bundle",
            "cosign",
            "--dir",
            "deployment",
            "--key",
            "d3.key.json",
        ],
    );
    let bv3 = run_repose(
        root,
        &[
            "bundle",
            "verify",
            "--dir",
            "deployment",
            "--store",
            "trust-store.signed.json",
            "--root-pub",
            "r1.pub.json",
            "--root-pub",
            "r2.pub.json",
            "--root-pub",
            "r3.pub.json",
            "--min-signatures",
            "3",
        ],
    );
    assert!(bv3.contains("signers=3"));
}
