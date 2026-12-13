//! Offline post-quantum key management, deployment bundle signing, and audit verification CLI.

use cu29::prelude::*;
use repose_crypto::CuBundleSealParams;
use repose_crypto::CuBundleVerifyParams;
use repose_crypto::CuDeploymentBundleBuilder;
use repose_crypto::CuHybridSignature;
use repose_crypto::CuHybridSigningKey;
use repose_crypto::CuHybridVerifyingKey;
use repose_crypto::CuKeyId;
use repose_crypto::CuKeyRole;
use repose_crypto::CuLogArchive;
use repose_crypto::CuLogCheckpoint;
use repose_crypto::CuSignedTrustStore;
use repose_crypto::CuTrustStore;
use repose_crypto::CuTrustedKey;
use repose_crypto::CuVerificationPolicy;
use repose_crypto::CuVerifiedDeploymentBundle;
use repose_crypto::DEFAULT_MAX_ARTIFACT_BYTES;
use repose_crypto::decode_ed25519_signature_file;
use repose_crypto::decode_ml_dsa_65_signature_file;
use repose_crypto::read_bounded_regular_file;
use std::env;
use std::fs;
use std::path::Path;
use std::process::ExitCode;
use std::time::SystemTime;
use std::time::UNIX_EPOCH;

const USAGE: &str = "\
Usage: repose-crypto <command> [options]

Commands:
  keygen         Generate an offline hybrid Ed25519 + ML-DSA-65 keypair
  trust-init     Create and root-sign a new trust store
  trust-rotate   Rotate or revoke a key in a signed trust store
  trust-verify   Verify a signed trust store against a pinned root public key
  bundle-sign    Seal and hybrid-sign a deployment/ bundle directory
  bundle-verify  Verify a signed deployment/ bundle against a signed trust store
  file-sign      Create detached Ed25519 and ML-DSA-65 signatures for a file
  file-verify    Verify detached file signature(s) against a signed trust store
  audit-verify   Verify a tamper-evident Copper log archive and optional checkpoints";

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help") {
        println!("{USAGE}");
        return if args.is_empty() {
            ExitCode::FAILURE
        } else {
            ExitCode::SUCCESS
        };
    }

    let result = match args[0].as_str() {
        "keygen" => cmd_keygen(&args[1..]),
        "trust-init" => cmd_trust_init(&args[1..]),
        "trust-rotate" => cmd_trust_rotate(&args[1..]),
        "trust-verify" => cmd_trust_verify(&args[1..]),
        "bundle-sign" => cmd_bundle_sign(&args[1..]),
        "bundle-verify" => cmd_bundle_verify(&args[1..]),
        "file-sign" => cmd_file_sign(&args[1..]),
        "file-verify" => cmd_file_verify(&args[1..]),
        "audit-verify" => cmd_audit_verify(&args[1..]),
        other => Err(CuError::from(format!(
            "repose-crypto: unknown command '{other}'"
        ))),
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("error: {err}");
            ExitCode::FAILURE
        }
    }
}

fn cmd_keygen(args: &[String]) -> CuResult<()> {
    let mut out_key: Option<String> = None;
    let mut out_pub: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--out-key" => out_key = Some(next_val(args, &mut i, "--out-key")?),
            "--out-pub" => out_pub = Some(next_val(args, &mut i, "--out-pub")?),
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let out_key = out_key.ok_or_else(|| CuError::from("missing --out-key"))?;
    let out_pub = out_pub.ok_or_else(|| CuError::from("missing --out-pub"))?;

    let signing = CuHybridSigningKey::generate()?;
    let verifying = signing.verifying_key();
    signing.save_json(Path::new(&out_key))?;
    verifying.save_json(Path::new(&out_pub))?;
    println!("key_id={}", verifying.key_id);
    Ok(())
}

fn cmd_trust_init(args: &[String]) -> CuResult<()> {
    let mut root_key_path: Option<String> = None;
    let mut root_label = String::from("offline-root");
    let mut min_policy = CuVerificationPolicy::HybridRequired;
    let mut min_bundle_version = 1u64;
    let mut out_path: Option<String> = None;
    let mut additions: Vec<(String, CuKeyRole, String)> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--root-key" => root_key_path = Some(next_val(args, &mut i, "--root-key")?),
            "--root-label" => root_label = next_val(args, &mut i, "--root-label")?,
            "--min-policy" => min_policy = parse_policy(&next_val(args, &mut i, "--min-policy")?)?,
            "--min-bundle-version" => {
                min_bundle_version = parse_u64(
                    &next_val(args, &mut i, "--min-bundle-version")?,
                    "min-bundle-version",
                )?;
            }
            "--add-key" => {
                let pub_path = next_val(args, &mut i, "--add-key <pub>")?;
                let role = parse_role(&next_val(args, &mut i, "--add-key <role>")?)?;
                let label = next_val(args, &mut i, "--add-key <label>")?;
                additions.push((pub_path, role, label));
            }
            "--out" => out_path = Some(next_val(args, &mut i, "--out")?),
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let root_key_path = root_key_path.ok_or_else(|| CuError::from("missing --root-key"))?;
    let out_path = out_path.ok_or_else(|| CuError::from("missing --out"))?;
    let root_sk = CuHybridSigningKey::load_json(Path::new(&root_key_path))?;
    let mut store = CuTrustStore::new(
        root_sk.verifying_key(),
        root_label,
        min_policy,
        min_bundle_version,
    )?;
    for (pub_path, role, label) in additions {
        let vk = CuHybridVerifyingKey::load_json(Path::new(&pub_path))?;
        store.add_key(CuTrustedKey {
            key: vk,
            role,
            label,
            generation: 1,
            not_before_unix_s: None,
            not_after_unix_s: None,
        })?;
    }
    let signed = store.sign_with_root(&root_sk)?;
    signed.save_json(Path::new(&out_path))?;
    println!(
        "store_version={} keys={}",
        signed.store.store_version,
        signed.store.keys.len()
    );
    Ok(())
}

fn cmd_trust_rotate(args: &[String]) -> CuResult<()> {
    let mut store_path: Option<String> = None;
    let mut root_key_path: Option<String> = None;
    let mut root_pub_path: Option<String> = None;
    let mut add_key_path: Option<String> = None;
    let mut role: Option<CuKeyRole> = None;
    let mut label: Option<String> = None;
    let mut generation = 2u64;
    let mut revoke_id: Option<CuKeyId> = None;
    let mut revoke_reason: Option<String> = None;
    let mut out_path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--store" => store_path = Some(next_val(args, &mut i, "--store")?),
            "--root-key" => root_key_path = Some(next_val(args, &mut i, "--root-key")?),
            "--root-pub" => root_pub_path = Some(next_val(args, &mut i, "--root-pub")?),
            "--add-key" => add_key_path = Some(next_val(args, &mut i, "--add-key")?),
            "--role" => role = Some(parse_role(&next_val(args, &mut i, "--role")?)?),
            "--label" => label = Some(next_val(args, &mut i, "--label")?),
            "--generation" => {
                generation = parse_u64(&next_val(args, &mut i, "--generation")?, "generation")?;
            }
            "--revoke" => {
                revoke_id = Some(CuKeyId::from_hex(&next_val(args, &mut i, "--revoke")?)?)
            }
            "--reason" => revoke_reason = Some(next_val(args, &mut i, "--reason")?),
            "--out" => out_path = Some(next_val(args, &mut i, "--out")?),
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let store_path = store_path.ok_or_else(|| CuError::from("missing --store"))?;
    let root_key_path = root_key_path.ok_or_else(|| CuError::from("missing --root-key"))?;
    let root_pub_path = root_pub_path.ok_or_else(|| CuError::from("missing --root-pub"))?;
    let out_path = out_path.ok_or_else(|| CuError::from("missing --out"))?;

    let root_pub = CuHybridVerifyingKey::load_json(Path::new(&root_pub_path))?;
    let signed_in = CuSignedTrustStore::load_json(Path::new(&store_path))?;
    let mut store = signed_in.verify_with_roots(&[root_pub], 1)?.clone();

    if let Some(add_pub) = add_key_path {
        let vk = CuHybridVerifyingKey::load_json(Path::new(&add_pub))?;
        let role = role.ok_or_else(|| CuError::from("missing --role for --add-key"))?;
        let label = label.ok_or_else(|| CuError::from("missing --label for --add-key"))?;
        store.rotate_key(
            CuTrustedKey {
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
    } else {
        return Err(CuError::from("provide --add-key and/or --revoke"));
    }

    let root_sk = CuHybridSigningKey::load_json(Path::new(&root_key_path))?;
    let signed_out = store.sign_with_root(&root_sk)?;
    signed_out.save_json(Path::new(&out_path))?;
    println!(
        "store_version={} keys={} revoked={}",
        signed_out.store.store_version,
        signed_out.store.keys.len(),
        signed_out.store.revoked.len()
    );
    Ok(())
}

fn cmd_trust_verify(args: &[String]) -> CuResult<()> {
    let mut store_path: Option<String> = None;
    let mut root_pub_path: Option<String> = None;
    let mut min_version = 1u64;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--store" => store_path = Some(next_val(args, &mut i, "--store")?),
            "--root-pub" => root_pub_path = Some(next_val(args, &mut i, "--root-pub")?),
            "--min-version" => {
                min_version = parse_u64(&next_val(args, &mut i, "--min-version")?, "min-version")?;
            }
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let store_path = store_path.ok_or_else(|| CuError::from("missing --store"))?;
    let root_pub_path = root_pub_path.ok_or_else(|| CuError::from("missing --root-pub"))?;
    let root_pub = CuHybridVerifyingKey::load_json(Path::new(&root_pub_path))?;
    let signed = CuSignedTrustStore::load_json(Path::new(&store_path))?;
    let store = signed.verify_with_roots(&[root_pub], min_version)?;
    println!(
        "verified store_version={} min_bundle_version={} keys={} revoked={}",
        store.store_version,
        store.min_bundle_version,
        store.keys.len(),
        store.revoked.len()
    );
    Ok(())
}

fn cmd_bundle_sign(args: &[String]) -> CuResult<()> {
    let mut dir: Option<String> = None;
    let mut key_path: Option<String> = None;
    let mut bundle_id: Option<String> = None;
    let mut bundle_version = 1u64;
    let mut robot_name: Option<String> = None;
    let mut created_at: Option<u64> = None;
    let mut policy = CuVerificationPolicy::HybridRequired;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = Some(next_val(args, &mut i, "--dir")?),
            "--key" => key_path = Some(next_val(args, &mut i, "--key")?),
            "--bundle-id" => bundle_id = Some(next_val(args, &mut i, "--bundle-id")?),
            "--bundle-version" => {
                bundle_version = parse_u64(
                    &next_val(args, &mut i, "--bundle-version")?,
                    "bundle-version",
                )?;
            }
            "--robot" => robot_name = Some(next_val(args, &mut i, "--robot")?),
            "--created-at" => {
                created_at = Some(parse_u64(
                    &next_val(args, &mut i, "--created-at")?,
                    "created-at",
                )?);
            }
            "--policy" => policy = parse_policy(&next_val(args, &mut i, "--policy")?)?,
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let dir = dir.ok_or_else(|| CuError::from("missing --dir"))?;
    let key_path = key_path.ok_or_else(|| CuError::from("missing --key"))?;
    let bundle_id = bundle_id.ok_or_else(|| CuError::from("missing --bundle-id"))?;
    let robot_name = robot_name.ok_or_else(|| CuError::from("missing --robot"))?;
    let created_at = created_at.unwrap_or_else(current_unix_s);

    let key = CuHybridSigningKey::load_json(Path::new(&key_path))?;
    let manifest = CuDeploymentBundleBuilder::seal_existing_directory(
        Path::new(&dir),
        &key,
        &CuBundleSealParams {
            bundle_id,
            bundle_version,
            robot_name,
            created_at_unix_s: created_at,
            verification_policy: policy,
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

fn cmd_bundle_verify(args: &[String]) -> CuResult<()> {
    let mut dir: Option<String> = None;
    let mut store_path: Option<String> = None;
    let mut root_pub_path: Option<String> = None;
    let mut min_bundle_version = 1u64;
    let mut min_store_version = 1u64;
    let mut now_unix_s: Option<u64> = None;
    let mut allow_extra_files = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = Some(next_val(args, &mut i, "--dir")?),
            "--store" => store_path = Some(next_val(args, &mut i, "--store")?),
            "--root-pub" => root_pub_path = Some(next_val(args, &mut i, "--root-pub")?),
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
            "--now" => now_unix_s = Some(parse_u64(&next_val(args, &mut i, "--now")?, "now")?),
            "--allow-extra-files" => allow_extra_files = true,
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let dir = dir.ok_or_else(|| CuError::from("missing --dir"))?;
    let store_path = store_path.ok_or_else(|| CuError::from("missing --store"))?;
    let root_pub_path = root_pub_path.ok_or_else(|| CuError::from("missing --root-pub"))?;

    let root_pub = CuHybridVerifyingKey::load_json(Path::new(&root_pub_path))?;
    let signed_store = CuSignedTrustStore::load_json(Path::new(&store_path))?;
    let trust_store = signed_store.verify_with_roots(&[root_pub], min_store_version)?;

    let verified = CuVerifiedDeploymentBundle::verify(
        Path::new(&dir),
        trust_store,
        CuBundleVerifyParams {
            minimum_verification: trust_store.minimum_verification,
            min_bundle_version,
            now_unix_s,
            allow_extra_files,
            ..CuBundleVerifyParams::default()
        },
    )?;
    println!(
        "verified bundle_id={} bundle_version={} manifest_sha384={} artifacts={}",
        verified.manifest().bundle_id,
        verified.manifest().bundle_version,
        verified.manifest_digest(),
        verified.manifest().artifacts.len()
    );
    Ok(())
}

fn cmd_file_sign(args: &[String]) -> CuResult<()> {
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
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }
    let file_path = file_path.ok_or_else(|| CuError::from("missing --file"))?;
    let key_path = key_path.ok_or_else(|| CuError::from("missing --key"))?;
    let out_ed = out_ed.ok_or_else(|| CuError::from("missing --out-ed25519"))?;

    let bytes = read_bounded_regular_file(Path::new(&file_path), DEFAULT_MAX_ARTIFACT_BYTES)?;
    let key = CuHybridSigningKey::load_json(Path::new(&key_path))?;
    let ed_sig = key.sign_raw_ed25519_bytes(&bytes);
    fs::write(&out_ed, ed_sig)
        .map_err(|e| CuError::new_with_cause("failed to write Ed25519 signature", e))?;
    if let Some(pq_path) = out_pq {
        let pq_sig = key.sign_raw_ml_dsa_65_bytes(&bytes);
        fs::write(&pq_path, pq_sig)
            .map_err(|e| CuError::new_with_cause("failed to write ML-DSA-65 signature", e))?;
    }
    println!("signed key_id={}", key.key_id());
    Ok(())
}

fn cmd_file_verify(args: &[String]) -> CuResult<()> {
    let mut file_path: Option<String> = None;
    let mut store_path: Option<String> = None;
    let mut root_pub_path: Option<String> = None;
    let mut key_id: Option<CuKeyId> = None;
    let mut role = CuKeyRole::Deployment;
    let mut ed_path: Option<String> = None;
    let mut pq_path: Option<String> = None;
    let mut policy = CuVerificationPolicy::HybridRequired;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--file" => file_path = Some(next_val(args, &mut i, "--file")?),
            "--store" => store_path = Some(next_val(args, &mut i, "--store")?),
            "--root-pub" => root_pub_path = Some(next_val(args, &mut i, "--root-pub")?),
            "--key-id" => key_id = Some(CuKeyId::from_hex(&next_val(args, &mut i, "--key-id")?)?),
            "--role" => role = parse_role(&next_val(args, &mut i, "--role")?)?,
            "--ed25519" => ed_path = Some(next_val(args, &mut i, "--ed25519")?),
            "--mldsa65" => pq_path = Some(next_val(args, &mut i, "--mldsa65")?),
            "--policy" => policy = parse_policy(&next_val(args, &mut i, "--policy")?)?,
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let file_path = file_path.ok_or_else(|| CuError::from("missing --file"))?;
    let store_path = store_path.ok_or_else(|| CuError::from("missing --store"))?;
    let root_pub_path = root_pub_path.ok_or_else(|| CuError::from("missing --root-pub"))?;
    let key_id = key_id.ok_or_else(|| CuError::from("missing --key-id"))?;
    let ed_path = ed_path.ok_or_else(|| CuError::from("missing --ed25519"))?;

    let root_pub = CuHybridVerifyingKey::load_json(Path::new(&root_pub_path))?;
    let signed_store = CuSignedTrustStore::load_json(Path::new(&store_path))?;
    let trust_store = signed_store.verify_with_roots(&[root_pub], 1)?;
    trust_store.enforce_policy(policy)?;
    let trusted = trust_store.lookup_active_key(key_id, role, None)?;

    let bytes = read_bounded_regular_file(Path::new(&file_path), DEFAULT_MAX_ARTIFACT_BYTES)?;
    let ed_raw = read_bounded_regular_file(Path::new(&ed_path), 4096)?;
    let ed_hex = hex::encode(decode_ed25519_signature_file(&ed_raw)?);
    let pq_hex = match pq_path {
        Some(path) => {
            let pq_raw = read_bounded_regular_file(Path::new(&path), 16 * 1024)?;
            Some(hex::encode(decode_ml_dsa_65_signature_file(&pq_raw)?))
        }
        None => None,
    };
    let sig = CuHybridSignature {
        key_id,
        ed25519: Some(ed_hex),
        ml_dsa_65: pq_hex,
    };
    trusted.key.verify_raw(&bytes, &sig, policy)?;
    println!("verified file={file_path} key_id={key_id}");
    Ok(())
}

fn cmd_audit_verify(args: &[String]) -> CuResult<()> {
    let mut archive_path: Option<String> = None;
    let mut store_path: Option<String> = None;
    let mut root_pub_path: Option<String> = None;
    let mut checkpoints: Vec<String> = Vec::new();
    let mut min_store_version = 1u64;
    let mut now_unix_s: Option<u64> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--archive" => archive_path = Some(next_val(args, &mut i, "--archive")?),
            "--store" => store_path = Some(next_val(args, &mut i, "--store")?),
            "--root-pub" => root_pub_path = Some(next_val(args, &mut i, "--root-pub")?),
            "--checkpoint" => checkpoints.push(next_val(args, &mut i, "--checkpoint")?),
            "--min-store-version" => {
                min_store_version = parse_u64(
                    &next_val(args, &mut i, "--min-store-version")?,
                    "min-store-version",
                )?;
            }
            "--now" => now_unix_s = Some(parse_u64(&next_val(args, &mut i, "--now")?, "now")?),
            flag => return Err(CuError::from(format!("unknown option '{flag}'"))),
        }
        i += 1;
    }

    let archive_path = archive_path.ok_or_else(|| CuError::from("missing --archive"))?;
    let store_path = store_path.ok_or_else(|| CuError::from("missing --store"))?;
    let root_pub_path = root_pub_path.ok_or_else(|| CuError::from("missing --root-pub"))?;

    let root_pub = CuHybridVerifyingKey::load_json(Path::new(&root_pub_path))?;
    let signed_store = CuSignedTrustStore::load_json(Path::new(&store_path))?;
    let trust_store = signed_store.verify_with_roots(&[root_pub], min_store_version)?;

    let archive = CuLogArchive::load_json(Path::new(&archive_path))?;
    let mut loaded_checkpoints = Vec::with_capacity(checkpoints.len());
    for cp_path in checkpoints {
        let bytes = read_bounded_regular_file(Path::new(&cp_path), 1024 * 1024)?;
        let cp: CuLogCheckpoint = serde_json::from_slice(&bytes)
            .map_err(|e| CuError::new_with_cause("invalid log checkpoint JSON", e))?;
        loaded_checkpoints.push(cp);
    }

    let head = archive.verify(
        trust_store,
        trust_store.minimum_verification,
        &loaded_checkpoints,
        now_unix_s,
    )?;
    println!(
        "verified segments={} keyframes={} checkpoints={} tip_sha384={}",
        head.sequence,
        archive.keyframes.len(),
        loaded_checkpoints.len(),
        head.tip_digest
    );
    Ok(())
}

fn next_val(args: &[String], index: &mut usize, label: &str) -> CuResult<String> {
    *index += 1;
    args.get(*index)
        .cloned()
        .ok_or_else(|| CuError::from(format!("missing value for {label}")))
}

fn parse_u64(raw: &str, name: &str) -> CuResult<u64> {
    raw.parse::<u64>()
        .map_err(|_| CuError::from(format!("invalid integer for {name}: '{raw}'")))
}

fn parse_policy(raw: &str) -> CuResult<CuVerificationPolicy> {
    match raw {
        "hash_only" => Ok(CuVerificationPolicy::HashOnly),
        "ed25519" => Ok(CuVerificationPolicy::Ed25519),
        "hybrid_required" => Ok(CuVerificationPolicy::HybridRequired),
        _ => Err(CuError::from(format!(
            "invalid policy '{raw}': expected hash_only, ed25519, or hybrid_required"
        ))),
    }
}

fn parse_role(raw: &str) -> CuResult<CuKeyRole> {
    match raw {
        "root" => Ok(CuKeyRole::Root),
        "deployment" => Ok(CuKeyRole::Deployment),
        "audit" => Ok(CuKeyRole::Audit),
        "release" => Ok(CuKeyRole::Release),
        _ => Err(CuError::from(format!(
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
