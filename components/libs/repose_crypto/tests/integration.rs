//! End-to-end tests for `repose-crypto`: trust anchors, key rotation/revocation,
//! signed robot deployment bundles, tamper-evident Copper black-box hash chains,
//! signed envelopes, release manifests, and the offline `repose-crypto` CLI.

use repose_crypto::BUILD_PROVENANCE_SCHEMA;
use repose_crypto::CuArtifactIdentity;
use repose_crypto::CuBuildProvenance;
use repose_crypto::CuBundleArtifact;
use repose_crypto::CuBundleArtifactKind;
use repose_crypto::CuBundleSealParams;
use repose_crypto::CuBundleVerifyParams;
use repose_crypto::CuDeploymentBundleBuilder;
use repose_crypto::CuDeploymentManifest;
use repose_crypto::CuHybridSigningKey;
use repose_crypto::CuHybridVerifyingKey;
use repose_crypto::CuKeyRole;
use repose_crypto::CuKeyframeSeal;
use repose_crypto::CuLogArchive;
use repose_crypto::CuLogChainHead;
use repose_crypto::CuLogCheckpoint;
use repose_crypto::CuLogHashChain;
use repose_crypto::CuLogSegmentHeader;
use repose_crypto::CuLogSegmentRecord;
use repose_crypto::CuManifestCosignatures;
use repose_crypto::CuReleaseArtifact;
use repose_crypto::CuReleaseManifest;
use repose_crypto::CuRollbackState;
use repose_crypto::CuSha384Digest;
use repose_crypto::CuSignedEnvelope;
use repose_crypto::CuSignedKeyframe;
use repose_crypto::CuTrustStore;
use repose_crypto::CuTrustedKey;
use repose_crypto::CuVerificationPolicy;
use repose_crypto::CuVerifiedDeploymentBundle;
use repose_crypto::DEPLOYMENT_MANIFEST_SCHEMA;
use repose_crypto::MANIFEST_COSIGS_FILE;
use repose_crypto::MANIFEST_COSIGS_SCHEMA;
use repose_crypto::MANIFEST_ED25519_FILE;
use repose_crypto::MANIFEST_FILE;
use repose_crypto::MANIFEST_ML_DSA_65_FILE;
use repose_crypto::RELEASE_MANIFEST_SCHEMA;
use repose_crypto::cosign_deployment_bundle;
use std::fs;
use std::path::Path;
use std::process::Command;
use tempfile::TempDir;

struct TestFixtureKeys {
    root_sk: CuHybridSigningKey,
    deploy_sk: CuHybridSigningKey,
    audit_sk: CuHybridSigningKey,
    release_sk: CuHybridSigningKey,
    store: CuTrustStore,
}

fn fixture_keys() -> TestFixtureKeys {
    let root_sk = CuHybridSigningKey::from_seeds([1; 32], [2; 32]);
    let deploy_sk = CuHybridSigningKey::from_seeds([3; 32], [4; 32]);
    let audit_sk = CuHybridSigningKey::from_seeds([5; 32], [6; 32]);
    let release_sk = CuHybridSigningKey::from_seeds([7; 32], [8; 32]);

    let mut store = CuTrustStore::new(
        root_sk.verifying_key(),
        "offline-root-2026",
        CuVerificationPolicy::HybridRequired,
        1,
    )
    .unwrap();
    store
        .add_key(CuTrustedKey {
            key: deploy_sk.verifying_key(),
            role: CuKeyRole::Deployment,
            label: "fleet-deploy-v1".to_string(),
            generation: 1,
            not_before_unix_s: Some(1_700_000_000),
            not_after_unix_s: Some(1_900_000_000),
        })
        .unwrap();
    store
        .add_key(CuTrustedKey {
            key: audit_sk.verifying_key(),
            role: CuKeyRole::Audit,
            label: "blackbox-audit-v1".to_string(),
            generation: 1,
            not_before_unix_s: None,
            not_after_unix_s: None,
        })
        .unwrap();
    store
        .add_key(CuTrustedKey {
            key: release_sk.verifying_key(),
            role: CuKeyRole::Release,
            label: "release-sign-v1".to_string(),
            generation: 1,
            not_before_unix_s: None,
            not_after_unix_s: None,
        })
        .unwrap();

    TestFixtureKeys {
        root_sk,
        deploy_sk,
        audit_sk,
        release_sk,
        store,
    }
}

fn sample_provenance() -> CuBuildProvenance {
    CuBuildProvenance {
        schema: BUILD_PROVENANCE_SCHEMA.to_string(),
        app_name: "rebel-cell".to_string(),
        app_version: "0.11.0".to_string(),
        repose_version: "0.11.0".to_string(),
        git_commit: "88080d586867057ea79d7da316e88ef7133bb6d1".to_string(),
        git_dirty: false,
        target_triple: "aarch64-unknown-linux-gnu".to_string(),
        rustc_version: "1.95.0".to_string(),
        binary_sha384: Some(CuSha384Digest::from_bytes(b"compiled-robot-binary")),
        built_at_unix_s: 1_765_000_000,
    }
}

fn write_full_bundle(dir: &Path, deploy_sk: &CuHybridSigningKey, version: u64) {
    CuDeploymentBundleBuilder::new(
        "rebel-pick-place",
        version,
        "igus_rebel_6dof",
        1_765_000_100,
    )
    .unwrap()
    .with_copper_config(b"(tasks: [], cnx: [])".to_vec())
    .unwrap()
    .with_robot_urdf(b"<robot name=\"rebel\"><link name=\"base\"/></robot>".to_vec())
    .unwrap()
    .with_robot_srdf(b"<robot name=\"rebel\"><group name=\"arm\"/></robot>".to_vec())
    .unwrap()
    .with_calibration(br#"{"joint_offsets_rad":[0,0,0,0,0,0]}"#.to_vec())
    .unwrap()
    .with_policy_onnx(b"ONNX-MODEL-BYTES-V1".to_vec())
    .unwrap()
    .with_build_provenance(&sample_provenance())
    .unwrap()
    .write_and_sign(dir, deploy_sk, CuVerificationPolicy::HybridRequired)
    .unwrap();
}

#[test]
fn test_trust_store_root_signing_rotation_revocation_and_anti_rollback() {
    let fx = fixture_keys();
    let root_pub = fx.root_sk.verifying_key();

    let signed_v1 = fx.store.sign_with_root(&fx.root_sk).unwrap();
    let verified = signed_v1
        .verify_with_roots(core::slice::from_ref(&root_pub), 1)
        .unwrap();
    assert_eq!(verified.store_version, 1);

    // Attacker self-signs a rogue trust store with their own root key -> must fail against pinned root.
    let rogue_root = CuHybridSigningKey::from_seeds([99; 32], [98; 32]);
    let rogue_store = CuTrustStore::new(
        rogue_root.verifying_key(),
        "rogue",
        CuVerificationPolicy::HashOnly,
        1,
    )
    .unwrap();
    let rogue_signed = rogue_store.sign_with_root(&rogue_root).unwrap();
    assert!(
        rogue_signed
            .verify_with_roots(core::slice::from_ref(&root_pub), 1)
            .is_err()
    );

    // Anti-downgrade enforcement.
    assert!(
        verified
            .enforce_policy(CuVerificationPolicy::Ed25519)
            .is_err()
    );
    assert!(
        verified
            .enforce_policy(CuVerificationPolicy::HashOnly)
            .is_err()
    );
    assert!(
        verified
            .enforce_policy(CuVerificationPolicy::HybridRequired)
            .is_ok()
    );

    // Key validity window enforcement.
    assert!(
        verified
            .lookup_active_key(
                fx.deploy_sk.key_id(),
                CuKeyRole::Deployment,
                Some(1_600_000_000)
            )
            .is_err()
    );
    assert!(
        verified
            .lookup_active_key(
                fx.deploy_sk.key_id(),
                CuKeyRole::Deployment,
                Some(1_950_000_000)
            )
            .is_err()
    );
    assert!(
        verified
            .lookup_active_key(
                fx.deploy_sk.key_id(),
                CuKeyRole::Deployment,
                Some(1_765_000_000)
            )
            .is_ok()
    );

    // Role separation: audit key cannot be used as deployment key.
    assert!(
        verified
            .lookup_active_key(fx.audit_sk.key_id(), CuKeyRole::Deployment, None)
            .is_err()
    );

    // Key rotation: replace deploy key gen 1 -> gen 2 and revoke gen 1.
    let mut rotated_store = fx.store.clone();
    let deploy_v2 = CuHybridSigningKey::from_seeds([33; 32], [44; 32]);
    rotated_store
        .rotate_key(
            CuTrustedKey {
                key: deploy_v2.verifying_key(),
                role: CuKeyRole::Deployment,
                label: "fleet-deploy-v2".to_string(),
                generation: 2,
                not_before_unix_s: None,
                not_after_unix_s: None,
            },
            Some(fx.deploy_sk.key_id()),
            Some("scheduled quarterly rotation".to_string()),
        )
        .unwrap();
    let signed_v2 = rotated_store.sign_with_root(&fx.root_sk).unwrap();
    let verified_v2 = signed_v2
        .verify_with_roots(core::slice::from_ref(&root_pub), 2)
        .unwrap();
    assert_eq!(verified_v2.store_version, 2);
    assert!(verified_v2.is_revoked(fx.deploy_sk.key_id()));
    assert!(
        verified_v2
            .lookup_active_key(fx.deploy_sk.key_id(), CuKeyRole::Deployment, None)
            .is_err()
    );
    assert!(
        verified_v2
            .lookup_active_key(deploy_v2.key_id(), CuKeyRole::Deployment, None)
            .is_ok()
    );

    // Anti-rollback: old signed_v1 must be rejected once min_store_version is 2.
    assert!(
        signed_v1
            .verify_with_roots(core::slice::from_ref(&root_pub), 2)
            .is_err()
    );

    // Persistent rollback state file tracks high-water marks atomically.
    let tmp = TempDir::new().unwrap();
    let rb_path = tmp.path().join("rollback.json");
    let mut rb = CuRollbackState::load_or_default(&rb_path).unwrap();
    rb.check_and_advance_store_version(2).unwrap();
    rb.check_and_advance_bundle_version(5).unwrap();
    rb.save_atomic(&rb_path).unwrap();

    let mut reloaded = CuRollbackState::load_or_default(&rb_path).unwrap();
    assert!(reloaded.check_and_advance_store_version(1).is_err());
    assert!(reloaded.check_and_advance_bundle_version(4).is_err());
    assert!(reloaded.check_and_advance_bundle_version(5).is_ok());
}

#[test]
fn test_signed_deployment_bundle_lifecycle_and_tamper_defenses() {
    let fx = fixture_keys();
    let tmp = TempDir::new().unwrap();
    let bundle_dir = tmp.path().join("deployment");
    write_full_bundle(&bundle_dir, &fx.deploy_sk, 3);

    // Complete layout exists on disk.
    for expected in [
        MANIFEST_FILE,
        MANIFEST_ED25519_FILE,
        MANIFEST_ML_DSA_65_FILE,
        "copperconfig.ron",
        "robot.urdf",
        "robot.srdf",
        "calibration.json",
        "policy.onnx",
        "build-provenance.json",
    ] {
        assert!(bundle_dir.join(expected).is_file(), "missing {expected}");
    }

    let params = CuBundleVerifyParams {
        min_bundle_version: 3,
        now_unix_s: Some(1_765_000_500),
        ..CuBundleVerifyParams::default()
    };
    let verified = CuVerifiedDeploymentBundle::verify(&bundle_dir, &fx.store, params).unwrap();
    assert_eq!(verified.manifest().bundle_version, 3);
    assert_eq!(verified.manifest().artifacts.len(), 6);
    assert!(!verified.robot_description_digest().is_zero());
    assert_eq!(
        verified.policy_identity().unwrap().signer_key_id,
        Some(fx.deploy_sk.key_id())
    );
    assert_eq!(
        verified.read_build_provenance().unwrap().unwrap().app_name,
        "rebel-cell"
    );

    // 1. Anti-rollback rejects older bundle version.
    let higher_floor = CuBundleVerifyParams {
        min_bundle_version: 4,
        ..params
    };
    assert!(CuVerifiedDeploymentBundle::verify(&bundle_dir, &fx.store, higher_floor).is_err());

    // 2. Tampering any single artifact (e.g. calibration.json) is caught.
    let cal_path = bundle_dir.join("calibration.json");
    let orig_cal = fs::read(&cal_path).unwrap();
    fs::write(&cal_path, br#"{"joint_offsets_rad":[0.5,0,0,0,0,0]}"#).unwrap();
    assert!(CuVerifiedDeploymentBundle::verify(&bundle_dir, &fx.store, params).is_err());
    fs::write(&cal_path, &orig_cal).unwrap();

    // 3. Cross-bundle mix-and-match: swapping policy.onnx from another valid bundle fails.
    let other_dir = tmp.path().join("deployment_other");
    CuDeploymentBundleBuilder::new("other", 4, "igus_rebel_6dof", 1_765_000_200)
        .unwrap()
        .with_copper_config(b"(tasks: [], cnx: [])".to_vec())
        .unwrap()
        .with_policy_onnx(b"DIFFERENT-VALID-POLICY".to_vec())
        .unwrap()
        .write_and_sign(
            &other_dir,
            &fx.deploy_sk,
            CuVerificationPolicy::HybridRequired,
        )
        .unwrap();
    let orig_policy = fs::read(bundle_dir.join("policy.onnx")).unwrap();
    fs::copy(
        other_dir.join("policy.onnx"),
        bundle_dir.join("policy.onnx"),
    )
    .unwrap();
    assert!(CuVerifiedDeploymentBundle::verify(&bundle_dir, &fx.store, params).is_err());
    fs::write(bundle_dir.join("policy.onnx"), &orig_policy).unwrap();

    // 4. Unauthenticated extra sidecar file (e.g., external ONNX tensor file) is rejected by default.
    let rogue_sidecar = bundle_dir.join("policy.onnx.data");
    fs::write(&rogue_sidecar, b"evil-external-weights").unwrap();
    assert!(CuVerifiedDeploymentBundle::verify(&bundle_dir, &fx.store, params).is_err());
    fs::remove_file(&rogue_sidecar).unwrap();

    // 5. Missing ML-DSA-65 signature fails closed.
    let orig_pq = fs::read(bundle_dir.join(MANIFEST_ML_DSA_65_FILE)).unwrap();
    fs::remove_file(bundle_dir.join(MANIFEST_ML_DSA_65_FILE)).unwrap();
    assert!(CuVerifiedDeploymentBundle::verify(&bundle_dir, &fx.store, params).is_err());
    fs::write(bundle_dir.join(MANIFEST_ML_DSA_65_FILE), &orig_pq).unwrap();

    // 6. Wrong role key (Audit key signing a deployment bundle) is rejected.
    let wrong_role_dir = tmp.path().join("deployment_wrong_role");
    write_full_bundle(&wrong_role_dir, &fx.audit_sk, 3);
    assert!(CuVerifiedDeploymentBundle::verify(&wrong_role_dir, &fx.store, params).is_err());

    // 7. Anti-downgrade: Ed25519-only bundle fails when trust store requires hybrid_required.
    let ed_only_dir = tmp.path().join("deployment_ed_only");
    CuDeploymentBundleBuilder::new("downgraded", 3, "igus_rebel_6dof", 1_765_000_200)
        .unwrap()
        .with_copper_config(b"(tasks: [], cnx: [])".to_vec())
        .unwrap()
        .write_and_sign(&ed_only_dir, &fx.deploy_sk, CuVerificationPolicy::Ed25519)
        .unwrap();
    assert!(CuVerifiedDeploymentBundle::verify(&ed_only_dir, &fx.store, params).is_err());

    // 8. TOCTOU defense: modifying a file after startup verify is caught by read_verified_artifact.
    let verified_again =
        CuVerifiedDeploymentBundle::verify(&bundle_dir, &fx.store, params).unwrap();
    let ron_path = bundle_dir.join("copperconfig.ron");
    let orig_ron = fs::read(&ron_path).unwrap();
    fs::write(&ron_path, b"(tasks: [evil], cnx: [])").unwrap();
    assert!(
        verified_again
            .read_verified_artifact(CuBundleArtifactKind::CopperConfig)
            .is_err()
    );
    fs::write(&ron_path, &orig_ron).unwrap();

    // 9. Symlink inside deployment directory is rejected (Unix).
    #[cfg(unix)]
    {
        let link_path = bundle_dir.join("evil-link.ron");
        std::os::unix::fs::symlink(tmp.path().join("outside"), &link_path).unwrap();
        assert!(CuVerifiedDeploymentBundle::verify(&bundle_dir, &fx.store, params).is_err());
        fs::remove_file(&link_path).unwrap();
    }

    // 10. Sealing an existing directory works cleanly.
    let sealed_dir = tmp.path().join("sealed");
    fs::create_dir_all(&sealed_dir).unwrap();
    fs::write(sealed_dir.join("copperconfig.ron"), b"(tasks: [])").unwrap();
    fs::write(sealed_dir.join("robot.urdf"), b"<robot/>").unwrap();
    CuDeploymentBundleBuilder::seal_existing_directory(
        &sealed_dir,
        &fx.deploy_sk,
        &CuBundleSealParams {
            bundle_id: "sealed-demo".to_string(),
            bundle_version: 5,
            robot_name: "igus_rebel".to_string(),
            created_at_unix_s: 1_765_000_300,
            ..CuBundleSealParams::default()
        },
    )
    .unwrap();
    assert!(CuVerifiedDeploymentBundle::verify(&sealed_dir, &fx.store, params).is_ok());
}

#[test]
fn test_tamper_evident_black_box_chain_checkpoints_and_keyframes() {
    let fx = fixture_keys();
    let bundle_digest = CuSha384Digest::from_bytes(b"manifest-bytes");
    let config_digest = CuSha384Digest::from_bytes(b"ron-bytes");
    let robot_desc_digest = CuSha384Digest::from_bytes(b"urdf-srdf-bytes");
    let build_digest = CuSha384Digest::from_bytes(b"build-prov-bytes");
    let model_id = CuArtifactIdentity::new(
        CuSha384Digest::from_bytes(b"policy-onnx-bytes"),
        CuVerificationPolicy::HybridRequired,
        Some(fx.deploy_sk.key_id()),
    );

    let mut chain = CuLogHashChain::new();
    let mut archive = CuLogArchive::new();
    let mut checkpoint_at_2: Option<CuLogCheckpoint> = None;
    let raw_keyframe = b"frozen-copper-task-keyframe-cycle-150";

    for seq in 1..=3u64 {
        let header = CuLogSegmentHeader {
            sequence: seq,
            prev_digest: chain.head().tip_digest,
            payload_digest: CuSha384Digest::from_bytes(format!("slab-{seq}").as_bytes()),
            config_digest,
            robot_description_digest: robot_desc_digest,
            build_digest,
            bundle_digest,
            model_identity: Some(model_id),
            first_cycle: (seq - 1) * 100,
            last_cycle: seq * 100 - 1,
            first_time_ns: (seq - 1) * 1_000_000_000,
            last_time_ns: seq * 1_000_000_000 - 1,
        };
        let digest = chain.append(&header).unwrap();
        let record =
            CuLogSegmentRecord::sign(header, &fx.audit_sk, CuVerificationPolicy::HybridRequired)
                .unwrap();
        assert_eq!(record.chain_digest, digest);
        archive.segments.push(record);

        if seq == 2 {
            checkpoint_at_2 = Some(
                CuLogCheckpoint::sign(
                    1,
                    chain.head(),
                    1_765_000_200,
                    bundle_digest,
                    &fx.audit_sk,
                    CuVerificationPolicy::HybridRequired,
                )
                .unwrap(),
            );
            let seal = CuKeyframeSeal {
                keyframe_digest: CuSha384Digest::from_bytes(raw_keyframe),
                cycle: 150,
                time_ns: 1_500_000_000,
                chain_head: chain.head(),
                config_digest,
                model_identity: Some(model_id),
            };
            archive.keyframes.push(
                CuSignedKeyframe::sign(seal, &fx.audit_sk, CuVerificationPolicy::HybridRequired)
                    .unwrap(),
            );
        }
    }

    let cp = checkpoint_at_2.unwrap();
    let head = archive
        .verify(
            &fx.store,
            CuVerificationPolicy::HybridRequired,
            core::slice::from_ref(&cp),
            None,
        )
        .unwrap();
    assert_eq!(head, chain.head());

    // Keyframe bytes verify cleanly, and 1-bit tamper is rejected.
    archive.keyframes[0]
        .verify_bytes(
            raw_keyframe,
            &fx.store,
            CuVerificationPolicy::HybridRequired,
            None,
        )
        .unwrap();
    assert!(
        archive.keyframes[0]
            .verify_bytes(
                b"tampered-keyframe",
                &fx.store,
                CuVerificationPolicy::HybridRequired,
                None,
            )
            .is_err()
    );

    // Truncation attack: drop segment 2 & 3 -> external checkpoint at seq 2 catches it!
    let mut truncated = archive.clone();
    truncated.segments.truncate(1);
    truncated.keyframes.clear();
    assert!(
        truncated
            .verify(
                &fx.store,
                CuVerificationPolicy::HybridRequired,
                core::slice::from_ref(&cp),
                None,
            )
            .is_err()
    );

    // Full-history replacement attack: attacker re-signs an alternate 3-segment history ->
    // external checkpoint detects divergence at seq 2!
    let mut alt_chain = CuLogHashChain::new();
    let mut alt_archive = CuLogArchive::new();
    for seq in 1..=3u64 {
        let header = CuLogSegmentHeader {
            sequence: seq,
            prev_digest: alt_chain.head().tip_digest,
            payload_digest: CuSha384Digest::from_bytes(format!("forged-{seq}").as_bytes()),
            config_digest,
            robot_description_digest: robot_desc_digest,
            build_digest,
            bundle_digest,
            model_identity: Some(model_id),
            first_cycle: (seq - 1) * 100,
            last_cycle: seq * 100 - 1,
            first_time_ns: (seq - 1) * 1_000_000_000,
            last_time_ns: seq * 1_000_000_000 - 1,
        };
        alt_chain.append(&header).unwrap();
        alt_archive.segments.push(
            CuLogSegmentRecord::sign(header, &fx.audit_sk, CuVerificationPolicy::HybridRequired)
                .unwrap(),
        );
    }
    assert!(
        alt_archive
            .verify(
                &fx.store,
                CuVerificationPolicy::HybridRequired,
                core::slice::from_ref(&cp),
                None,
            )
            .is_err()
    );

    // Single-segment tamper breaks signature + chain.
    let mut tampered = archive.clone();
    tampered.segments[1].header.payload_digest = CuSha384Digest::from_bytes(b"altered");
    assert!(
        tampered
            .verify(&fx.store, CuVerificationPolicy::HybridRequired, &[], None)
            .is_err()
    );
}

#[test]
fn test_signed_release_manifest_and_cross_domain_rejection() {
    let fx = fixture_keys();
    let release = CuReleaseManifest {
        schema: RELEASE_MANIFEST_SCHEMA.to_string(),
        version: "0.11.0".to_string(),
        git_commit: "88080d586867057ea79d7da316e88ef7133bb6d1".to_string(),
        released_at_unix_s: 1_765_000_000,
        artifacts: vec![CuReleaseArtifact {
            name: "repose-0.11.0.crate".to_string(),
            sha384: CuSha384Digest::from_bytes(b"crate-tarball"),
            size_bytes: 13,
        }],
    };
    let signed = release
        .sign(&fx.release_sk, CuVerificationPolicy::HybridRequired)
        .unwrap();
    let json = signed.to_json_pretty().unwrap();
    let reloaded = CuSignedEnvelope::<CuReleaseManifest>::from_json_str(&json).unwrap();
    let verified = CuReleaseManifest::verify_signed(
        &reloaded,
        &fx.store,
        CuVerificationPolicy::HybridRequired,
        None,
    )
    .unwrap();
    assert_eq!(verified, &release);

    // Wrong domain must fail even with valid signature bytes.
    assert!(
        reloaded
            .verify(
                "repose.other-domain.v1",
                CuKeyRole::Release,
                &fx.store,
                CuVerificationPolicy::HybridRequired,
                None,
            )
            .is_err()
    );

    // Wrong signer role (Audit signing a release manifest) must fail.
    let wrong_role = release
        .sign(&fx.audit_sk, CuVerificationPolicy::HybridRequired)
        .unwrap();
    assert!(
        CuReleaseManifest::verify_signed(
            &wrong_role,
            &fx.store,
            CuVerificationPolicy::HybridRequired,
            None,
        )
        .is_err()
    );
}

#[test]
fn test_repose_crypto_cli_end_to_end_workflow() {
    let bin = env!("CARGO_BIN_EXE_repose-crypto");
    let tmp = TempDir::new().unwrap();
    let p = |name: &str| tmp.path().join(name).to_string_lossy().into_owned();

    let run = |args: &[&str]| {
        let out = Command::new(bin).args(args).output().unwrap();
        assert!(
            out.status.success(),
            "repose-crypto {:?} failed:\nstdout: {}\nstderr: {}",
            args,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr),
        );
        String::from_utf8_lossy(&out.stdout).into_owned()
    };

    // 1. Generate offline root, deployment v1, deployment v2, and audit keys.
    run(&[
        "keygen",
        "--out-key",
        &p("root.key"),
        "--out-pub",
        &p("root.pub"),
    ]);
    let dep1_out = run(&[
        "keygen",
        "--out-key",
        &p("dep1.key"),
        "--out-pub",
        &p("dep1.pub"),
    ]);
    let dep1_id = dep1_out.trim().strip_prefix("key_id=").unwrap().to_string();
    run(&[
        "keygen",
        "--out-key",
        &p("dep2.key"),
        "--out-pub",
        &p("dep2.pub"),
    ]);
    run(&[
        "keygen",
        "--out-key",
        &p("audit.key"),
        "--out-pub",
        &p("audit.pub"),
    ]);

    // 2. Initialize root-signed trust store.
    run(&[
        "trust-init",
        "--root-key",
        &p("root.key"),
        "--root-label",
        "offline-root",
        "--min-policy",
        "hybrid_required",
        "--min-bundle-version",
        "1",
        "--add-key",
        &p("dep1.pub"),
        "deployment",
        "deploy-gen1",
        "--add-key",
        &p("audit.pub"),
        "audit",
        "audit-gen1",
        "--out",
        &p("trust.v1.json"),
    ]);
    run(&[
        "trust-verify",
        "--store",
        &p("trust.v1.json"),
        "--root-pub",
        &p("root.pub"),
    ]);

    // 3. Create deployment directory, sign bundle, and verify it.
    let bundle_dir = tmp.path().join("deployment");
    fs::create_dir_all(&bundle_dir).unwrap();
    fs::write(bundle_dir.join("copperconfig.ron"), b"(tasks: [], cnx: [])").unwrap();
    fs::write(bundle_dir.join("robot.urdf"), b"<robot name=\"rebel\"/>").unwrap();
    fs::write(bundle_dir.join("policy.onnx"), b"ONNX-BYTES").unwrap();

    run(&[
        "bundle-sign",
        "--dir",
        &p("deployment"),
        "--key",
        &p("dep1.key"),
        "--bundle-id",
        "cell-a",
        "--bundle-version",
        "1",
        "--robot",
        "igus_rebel",
    ]);
    run(&[
        "bundle-verify",
        "--dir",
        &p("deployment"),
        "--store",
        &p("trust.v1.json"),
        "--root-pub",
        &p("root.pub"),
    ]);

    // 4. Rotate deployment key & revoke dep1 -> bundle signed by dep1 now fails verification!
    run(&[
        "trust-rotate",
        "--store",
        &p("trust.v1.json"),
        "--root-key",
        &p("root.key"),
        "--root-pub",
        &p("root.pub"),
        "--add-key",
        &p("dep2.pub"),
        "--role",
        "deployment",
        "--label",
        "deploy-gen2",
        "--generation",
        "2",
        "--revoke",
        &dep1_id,
        "--reason",
        "rotated",
        "--out",
        &p("trust.v2.json"),
    ]);
    let revoked_check = Command::new(bin)
        .args([
            "bundle-verify",
            "--dir",
            &p("deployment"),
            "--store",
            &p("trust.v2.json"),
            "--root-pub",
            &p("root.pub"),
            "--min-store-version",
            "2",
        ])
        .output()
        .unwrap();
    assert!(!revoked_check.status.success());

    // 5. Re-sign bundle with rotated dep2 key at version 2 -> passes!
    run(&[
        "bundle-sign",
        "--dir",
        &p("deployment"),
        "--key",
        &p("dep2.key"),
        "--bundle-id",
        "cell-a",
        "--bundle-version",
        "2",
        "--robot",
        "igus_rebel",
    ]);
    run(&[
        "bundle-verify",
        "--dir",
        &p("deployment"),
        "--store",
        &p("trust.v2.json"),
        "--root-pub",
        &p("root.pub"),
        "--min-bundle-version",
        "2",
        "--min-store-version",
        "2",
    ]);

    // 6. Audit archive + external checkpoint verification through CLI.
    let audit_sk = CuHybridSigningKey::load_json(Path::new(&p("audit.key"))).unwrap();
    let mut chain = CuLogHashChain::new();
    let header = CuLogSegmentHeader {
        sequence: 1,
        prev_digest: CuLogChainHead::GENESIS.tip_digest,
        payload_digest: CuSha384Digest::from_bytes(b"copper-log-slab-1"),
        first_cycle: 0,
        last_cycle: 10,
        first_time_ns: 0,
        last_time_ns: 100_000_000,
        ..CuLogSegmentHeader::default()
    };
    chain.append(&header).unwrap();
    let mut archive = CuLogArchive::new();
    archive.segments.push(
        CuLogSegmentRecord::sign(header, &audit_sk, CuVerificationPolicy::HybridRequired).unwrap(),
    );
    archive.save_json(Path::new(&p("archive.json"))).unwrap();
    let cp = CuLogCheckpoint::sign(
        1,
        chain.head(),
        1_765_000_500,
        CuSha384Digest::ZERO,
        &audit_sk,
        CuVerificationPolicy::HybridRequired,
    )
    .unwrap();
    fs::write(
        p("checkpoint.json"),
        serde_json::to_string_pretty(&cp).unwrap(),
    )
    .unwrap();

    run(&[
        "audit-verify",
        "--archive",
        &p("archive.json"),
        "--store",
        &p("trust.v2.json"),
        "--root-pub",
        &p("root.pub"),
        "--checkpoint",
        &p("checkpoint.json"),
    ]);
}

#[test]
fn test_openssl_interoperability_with_deployment_bundle() {
    let tmp = TempDir::new().unwrap();
    let ed_pem = tmp.path().join("ed.pem");
    let pq_pem = tmp.path().join("pq.pem");

    // Skip gracefully on hosts without OpenSSL 3.5+/4.x ML-DSA-65 support.
    let gen_pq = Command::new("openssl")
        .args(["genpkey", "-algorithm", "ML-DSA-65", "-out"])
        .arg(&pq_pem)
        .output();
    let Ok(gen_pq) = gen_pq else { return };
    if !gen_pq.status.success() {
        return;
    }
    assert!(
        Command::new("openssl")
            .args(["genpkey", "-algorithm", "ED25519", "-out"])
            .arg(&ed_pem)
            .status()
            .unwrap()
            .success()
    );

    let ed_der = Command::new("openssl")
        .args(["pkey", "-in"])
        .arg(&ed_pem)
        .args(["-pubout", "-outform", "DER"])
        .output()
        .unwrap();
    assert!(ed_der.status.success());
    let ed_raw: [u8; 32] = ed_der.stdout[ed_der.stdout.len() - 32..]
        .try_into()
        .unwrap();

    let pq_der = Command::new("openssl")
        .args(["pkey", "-in"])
        .arg(&pq_pem)
        .args(["-pubout", "-outform", "DER"])
        .output()
        .unwrap();
    assert!(pq_der.status.success());
    let pq_raw = &pq_der.stdout[pq_der.stdout.len() - 1952..];

    let openssl_vk = CuHybridVerifyingKey::from_raw_hybrid(&ed_raw, pq_raw).unwrap();
    let root_sk = CuHybridSigningKey::from_seeds([77; 32], [78; 32]);
    let mut store = CuTrustStore::new(
        root_sk.verifying_key(),
        "root",
        CuVerificationPolicy::HybridRequired,
        1,
    )
    .unwrap();
    store
        .add_key(CuTrustedKey {
            key: openssl_vk.clone(),
            role: CuKeyRole::Deployment,
            label: "openssl-hsm-signer".to_string(),
            generation: 1,
            not_before_unix_s: None,
            not_after_unix_s: None,
        })
        .unwrap();

    // Assemble a deployment bundle and sign manifest.json purely with OpenSSL.
    let bundle_dir = tmp.path().join("deployment");
    fs::create_dir_all(&bundle_dir).unwrap();
    let ron_bytes = b"(tasks: [], cnx: [])";
    fs::write(bundle_dir.join("copperconfig.ron"), ron_bytes).unwrap();
    let manifest = CuDeploymentManifest {
        schema: DEPLOYMENT_MANIFEST_SCHEMA.to_string(),
        bundle_id: "openssl-interop".to_string(),
        bundle_version: 1,
        created_at_unix_s: 1_765_000_000,
        signer_key_id: openssl_vk.key_id,
        verification_policy: CuVerificationPolicy::HybridRequired,
        robot_name: "igus_rebel".to_string(),
        artifacts: vec![CuBundleArtifact {
            kind: CuBundleArtifactKind::CopperConfig,
            path: "copperconfig.ron".to_string(),
            sha384: CuSha384Digest::from_bytes(ron_bytes),
            size_bytes: ron_bytes.len() as u64,
        }],
    };
    let manifest_path = bundle_dir.join(MANIFEST_FILE);
    fs::write(
        &manifest_path,
        serde_json::to_string_pretty(&manifest).unwrap(),
    )
    .unwrap();

    assert!(
        Command::new("openssl")
            .args(["pkeyutl", "-sign", "-rawin", "-inkey"])
            .arg(&ed_pem)
            .arg("-in")
            .arg(&manifest_path)
            .arg("-out")
            .arg(bundle_dir.join(MANIFEST_ED25519_FILE))
            .status()
            .unwrap()
            .success()
    );
    assert!(
        Command::new("openssl")
            .args(["pkeyutl", "-sign", "-rawin", "-inkey"])
            .arg(&pq_pem)
            .arg("-in")
            .arg(&manifest_path)
            .arg("-out")
            .arg(bundle_dir.join(MANIFEST_ML_DSA_65_FILE))
            .status()
            .unwrap()
            .success()
    );

    // Verify the OpenSSL-signed bundle through Repose!
    let verified =
        CuVerifiedDeploymentBundle::verify(&bundle_dir, &store, CuBundleVerifyParams::default())
            .unwrap();
    assert_eq!(verified.manifest().bundle_id, "openssl-interop");
}

#[test]
fn test_m_of_n_quorum_root_and_deployment_bundles_and_attack_defenses() {
    let r1 = CuHybridSigningKey::from_seeds([101; 32], [102; 32]);
    let r2 = CuHybridSigningKey::from_seeds([103; 32], [104; 32]);
    let r3 = CuHybridSigningKey::from_seeds([105; 32], [106; 32]);
    let d1 = CuHybridSigningKey::from_seeds([111; 32], [112; 32]);
    let d2 = CuHybridSigningKey::from_seeds([113; 32], [114; 32]);
    let d3 = CuHybridSigningKey::from_seeds([115; 32], [116; 32]);
    let audit = CuHybridSigningKey::from_seeds([121; 32], [122; 32]);

    let mut store = CuTrustStore::new(
        r1.verifying_key(),
        "root-1",
        CuVerificationPolicy::HybridRequired,
        1,
    )
    .unwrap();
    // Default thresholds are 1-of-1.
    assert_eq!(store.root_threshold, 1);
    assert_eq!(store.deployment_threshold, 1);

    // Cannot raise root_threshold above available active root keys.
    assert!(store.set_root_threshold(2).is_err());

    for (sk, role, label) in [
        (&r2, CuKeyRole::Root, "root-2"),
        (&r3, CuKeyRole::Root, "root-3"),
        (&d1, CuKeyRole::Deployment, "deploy-1"),
        (&d2, CuKeyRole::Deployment, "deploy-2"),
        (&d3, CuKeyRole::Deployment, "deploy-3"),
        (&audit, CuKeyRole::Audit, "audit-1"),
    ] {
        store
            .add_key(CuTrustedKey {
                key: sk.verifying_key(),
                role,
                label: label.to_string(),
                generation: 1,
                not_before_unix_s: None,
                not_after_unix_s: None,
            })
            .unwrap();
    }
    store.set_root_threshold(2).unwrap();
    store.set_deployment_threshold(2).unwrap();

    let pinned_roots = vec![r1.verifying_key(), r2.verifying_key(), r3.verifying_key()];

    // Single root signature is insufficient for 2-of-3 quorum.
    let mut partial = store.sign_with_root(&r1).unwrap();
    assert!(partial.verify_with_roots(&pinned_roots, 1).is_err());

    // Duplicate root signer is rejected both by cosign_with_root and on manual stuffing.
    assert!(partial.cosign_with_root(&r1).is_err());
    let mut stuffed = partial.clone();
    stuffed
        .additional_root_signatures
        .push(stuffed.root_signature.clone());
    assert!(stuffed.verify_with_roots(&pinned_roots, 1).is_err());

    // Offline co-signature from r2 completes the 2-of-3 root quorum!
    assert_eq!(partial.cosign_with_root(&r2).unwrap(), 2);
    let verified_store = partial.verify_with_roots(&pinned_roots, 1).unwrap();
    assert_eq!(verified_store.root_threshold, 2);
    assert_eq!(verified_store.deployment_threshold, 2);

    // Caller floor min_root_threshold=3 rejects 2-of-3 until r3 also co-signs.
    assert!(
        partial
            .verify_with_roots_and_threshold(&pinned_roots, 1, 3)
            .is_err()
    );
    let all_three = store.sign_with_roots(&[&r1, &r2, &r3]).unwrap();
    assert!(
        all_three
            .verify_with_roots_and_threshold(&pinned_roots, 1, 3)
            .is_ok()
    );

    // Revoking roots cannot drop active roots below root_threshold.
    let mut rev_test = store.clone();
    rev_test.revoke_key(r1.key_id(), "retired").unwrap();
    assert!(
        rev_test
            .revoke_key(r2.key_id(), "would break quorum")
            .is_err()
    );

    // Deployment bundle 2-of-3 quorum.
    let tmp = TempDir::new().unwrap();
    let dir = tmp.path().join("deployment");
    write_full_bundle(&dir, &d1, 1);

    // Single deployment signer d1 fails when store requires 2-of-3.
    assert!(!dir.join(MANIFEST_COSIGS_FILE).exists());
    assert!(
        CuVerifiedDeploymentBundle::verify(&dir, verified_store, CuBundleVerifyParams::default())
            .is_err()
    );

    // Duplicate co-sign by d1 fails, and manual stuffing in manifest.sigs.json fails.
    assert!(cosign_deployment_bundle(&dir, &d1).is_err());
    let manifest_bytes = fs::read(dir.join(MANIFEST_FILE)).unwrap();
    let dup_cosigs = CuManifestCosignatures {
        schema: MANIFEST_COSIGS_SCHEMA.to_string(),
        manifest_sha384: CuSha384Digest::from_bytes(&manifest_bytes),
        signatures: vec![
            d1.sign_raw(&manifest_bytes, CuVerificationPolicy::HybridRequired)
                .unwrap(),
        ],
    };
    fs::write(
        dir.join(MANIFEST_COSIGS_FILE),
        serde_json::to_string_pretty(&dup_cosigs).unwrap(),
    )
    .unwrap();
    assert!(
        CuVerifiedDeploymentBundle::verify(&dir, verified_store, CuBundleVerifyParams::default())
            .is_err()
    );
    fs::remove_file(dir.join(MANIFEST_COSIGS_FILE)).unwrap();

    // Wrong-role co-signer (Audit key) fails verification.
    cosign_deployment_bundle(&dir, &audit).unwrap();
    assert!(
        CuVerifiedDeploymentBundle::verify(&dir, verified_store, CuBundleVerifyParams::default())
            .is_err()
    );
    fs::remove_file(dir.join(MANIFEST_COSIGS_FILE)).unwrap();

    // Valid co-signature from d2 completes 2-of-3 quorum!
    assert_eq!(cosign_deployment_bundle(&dir, &d2).unwrap(), 2);
    let verified_bundle =
        CuVerifiedDeploymentBundle::verify(&dir, verified_store, CuBundleVerifyParams::default())
            .unwrap();
    assert_eq!(
        verified_bundle.verified_signers(),
        &[d1.key_id(), d2.key_id()]
    );

    // Caller demanding 3 signatures rejects 2-of-3 until d3 also co-signs.
    assert!(
        CuVerifiedDeploymentBundle::verify(
            &dir,
            verified_store,
            CuBundleVerifyParams {
                min_deployment_signatures: 3,
                ..CuBundleVerifyParams::default()
            }
        )
        .is_err()
    );
    assert_eq!(cosign_deployment_bundle(&dir, &d3).unwrap(), 3);
    let verified_3 = CuVerifiedDeploymentBundle::verify(
        &dir,
        verified_store,
        CuBundleVerifyParams {
            min_deployment_signatures: 3,
            ..CuBundleVerifyParams::default()
        },
    )
    .unwrap();
    assert_eq!(verified_3.verified_signers().len(), 3);

    // Revoking d2 invalidates any bundle that carries a signature from revoked d2.
    let mut store_d2_revoked = verified_store.clone();
    store_d2_revoked
        .revoke_key(d2.key_id(), "compromised")
        .unwrap();
    assert!(
        CuVerifiedDeploymentBundle::verify(
            &dir,
            &store_d2_revoked,
            CuBundleVerifyParams::default()
        )
        .is_err()
    );

    // Re-sealing the bundle clears stale manifest.sigs.json automatically!
    write_full_bundle(&dir, &d1, 2);
    assert!(!dir.join(MANIFEST_COSIGS_FILE).exists());
    assert_eq!(cosign_deployment_bundle(&dir, &d3).unwrap(), 2);
    assert!(
        CuVerifiedDeploymentBundle::verify(
            &dir,
            &store_d2_revoked,
            CuBundleVerifyParams::default()
        )
        .is_ok()
    );
}

#[test]
fn legacy_root_signature_cannot_authorize_changed_thresholds_or_content() {
    let mut fx = fixture_keys();
    let second = CuHybridSigningKey::from_seeds([33; 32], [34; 32]);
    let roots = [fx.root_sk.verifying_key(), second.verifying_key()];
    for (role, key) in [
        (CuKeyRole::Root, second.verifying_key()),
        (
            CuKeyRole::Deployment,
            CuHybridSigningKey::from_seeds([35; 32], [36; 32]).verifying_key(),
        ),
    ] {
        fx.store
            .add_key(CuTrustedKey {
                key,
                role,
                label: "additional".into(),
                generation: 1,
                not_before_unix_s: None,
                not_after_unix_s: None,
            })
            .unwrap();
    }
    let mut signed = fx.store.sign_with_root(&fx.root_sk).unwrap();
    let current = serde_json::to_string(&signed.store).unwrap();
    let old = current.replacen(r#""root_threshold":1,"deployment_threshold":1,"#, "", 1);
    assert_ne!(old, current);
    signed.root_signature = fx
        .root_sk
        .sign_domain(
            repose_crypto::TRUST_STORE_DOMAIN,
            old.as_bytes(),
            CuVerificationPolicy::HybridRequired,
        )
        .unwrap();
    signed.verify_with_roots(&roots, 1).unwrap();
    assert!(signed.verify_with_roots(&roots, 2).is_err());
    assert!(
        signed
            .verify_with_roots_and_threshold(&roots, 1, 2)
            .is_err()
    );

    let mut changed = signed.clone();
    changed.store.min_bundle_version += 1;
    assert!(changed.verify_with_roots(&roots, 1).is_err());
    let mut changed = signed.clone();
    changed.store.set_deployment_threshold(2).unwrap();
    assert!(changed.verify_with_roots(&roots, 1).is_err());
    signed.store.set_root_threshold(2).unwrap();
    signed.cosign_with_root(&second).unwrap();
    assert!(signed.verify_with_roots(&roots, 1).is_err());
}
