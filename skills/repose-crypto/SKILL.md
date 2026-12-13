---
name: repose-crypto
description: >-
  Post-quantum hybrid cryptography (`repose-crypto` / `repose::crypto`) for Repose:
  SHA-384 digests, Ed25519 + ML-DSA-65 (NIST FIPS 204) hybrid signatures,
  independently provisioned root trust stores with key rotation/revocation and
  anti-downgrade/anti-rollback enforcement, signed robot deployment bundles
  (`deployment/manifest.json` + `manifest.ed25519` + `manifest.ml-dsa-65`),
  tamper-evident Copper black-box log hash chains, external checkpoints, signed
  replay keyframes, signed incident reports/scorecards, and the offline
  `repose-crypto` CLI.
---

# Repose: Post-Quantum Cryptography & Signed Deployment Bundles

`repose-crypto` (re-exported as `repose::crypto`) provides a shared chain of
trust from offline signing through robot startup to forensic incident triage.

- **`no_std` core (embedded & bare-metal):** `CuSha384Digest`, `CuSha384Hasher`,
  `CuKeyId`, `CuKeyRole`, `CuVerificationPolicy`, `CuArtifactIdentity`,
  `CuLogChainHead`, `CuLogSegmentHeader`, `CuLogHashChain`, `CuKeyframeSeal`.
- **`std` host surface:** `CuHybridSigningKey` (zeroized on drop),
  `CuHybridVerifyingKey`, `CuHybridSignature`, `CuDetachedSignature`,
  `CuTrustStore`, `CuSignedTrustStore`, `CuRollbackState`,
  `CuDeploymentBundleBuilder`, `CuVerifiedDeploymentBundle`, `CuBuildProvenance`,
  `CuLogSegmentRecord`, `CuLogCheckpoint`, `CuSignedKeyframe`, `CuLogArchive`,
  `CuSignedEnvelope<T>`, and `CuReleaseManifest`.

## Trust Anchor Model

Never trust verification keys read solely from `copperconfig.ron`. Provision an
offline root key (`CuKeyRole::Root`), pin its public `CuHybridVerifyingKey`
independently of application config, and sign a versioned `CuSignedTrustStore`
that authorizes role-separated keys:

| Role | Authorized operations |
|---|---|
| `root` | Signs `CuSignedTrustStore` updates, key rotations, and revocations |
| `deployment` | Signs `deployment/manifest.json` bundles and ONNX models |
| `audit` | Signs Copper log segments, checkpoints, keyframes, incident reports, scorecards |
| `release` | Signs `CuReleaseManifest` software release provenance |

The trust store enforces `minimum_verification` (anti-downgrade) and
`min_bundle_version` (anti-rollback, combined with `CuRollbackState`).

## Signed Robot Deployment Bundle

```text
deployment/
├── manifest.json
├── manifest.ed25519
├── manifest.ml-dsa-65
├── copperconfig.ron
├── robot.urdf
├── robot.srdf
├── calibration.json
├── policy.onnx
└── build-provenance.json
```

Verify the bundle at startup before starting the Copper runtime, and load
artifacts through the TOCTOU-safe bundle APIs:

```rust,no_run
use repose_crypto::{
    CuBundleArtifactKind, CuBundleVerifyParams, CuHybridVerifyingKey,
    CuSignedTrustStore, CuVerifiedDeploymentBundle,
};
use std::path::Path;

# fn main() -> cu29::CuResult<()> {
let root_pub = CuHybridVerifyingKey::load_json(Path::new("/etc/repose/root.pub.json"))?;
let signed_store = CuSignedTrustStore::load_json(Path::new("/etc/repose/trust-store.signed.json"))?;
let trust_store = signed_store.verify_with_roots(&[root_pub], 1)?;

let bundle = CuVerifiedDeploymentBundle::verify(
    Path::new("deployment"),
    trust_store,
    CuBundleVerifyParams::default(),
)?;
let ron_bytes = bundle.read_verified_artifact(CuBundleArtifactKind::CopperConfig)?;
# let _ = ron_bytes;
# Ok(())
# }
```

Downstream constructors bound directly to `CuVerifiedDeploymentBundle`:

- `repose_robot_description::CuRobotDescription::from_verified_bundle_srdf(&bundle, ...)`
- `repose_robot_description::CuRobotDescription::from_verified_bundle_urdf(&bundle, ...)`
- `repose_policy_rl::CuPolicyTask::from_verified_bundle(params, &bundle)`
- `repose_policy_rl::CuChunkPolicyTask::from_verified_bundle(params, &bundle)`
- `repose_incident::CuIncidentDetectorParams::default().with_verified_bundle(&bundle)`

## Tamper-Evident Black Box & Signed Incident Evidence

1. Link each recorded Copper log segment with `CuLogHashChain` (`CuLogSegmentHeader`
   commits `sequence`, `prev_digest`, `payload_digest`, `config_digest`,
   `robot_description_digest`, `build_digest`, `bundle_digest`, `model_identity`,
   and cycle/time bounds) and sign with `CuLogSegmentRecord::sign` using an `Audit` key.
2. Periodically retain `CuLogCheckpoint` externally so archive truncation or
   whole-history replacement is detected by `CuLogArchive::verify`.
3. Seal replay keyframes with `CuKeyframeSeal` / `CuSignedKeyframe` and verify
   raw keyframe bytes via `verify_bytes` before thawing state.
4. Sign and verify incident reports and counterfactual scorecards via
   `CuIncidentSummary::sign` / `verify_signed` and `CuCheckpointDiff::sign` / `verify_signed`.

## Offline CLI (`repose-crypto`)

```sh
cargo run -p repose-crypto --bin repose-crypto -- keygen --out-key root.key.json --out-pub root.pub.json
cargo run -p repose-crypto --bin repose-crypto -- trust-init --root-key root.key.json --add-key deploy.pub.json deployment deploy-v1 --out trust-store.signed.json
cargo run -p repose-crypto --bin repose-crypto -- bundle-sign --dir deployment --key deploy.key.json --bundle-id cell-1 --bundle-version 1 --robot igus_rebel
cargo run -p repose-crypto --bin repose-crypto -- bundle-verify --dir deployment --store trust-store.signed.json --root-pub root.pub.json
cargo run -p repose-crypto --bin repose-crypto -- trust-rotate --store trust-store.signed.json --root-key root.key.json --root-pub root.pub.json --add-key deploy2.pub.json --role deployment --label deploy-v2 --generation 2 --revoke <old-key-id> --out trust-store.v2.signed.json
cargo run -p repose-crypto --bin repose-crypto -- audit-verify --archive archive.json --store trust-store.signed.json --root-pub root.pub.json --checkpoint cp1.json
```
