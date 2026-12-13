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

The trust store enforces `minimum_verification` (anti-downgrade),
`min_bundle_version` (anti-rollback, combined with `CuRollbackState`), and
optional M-of-N quorum thresholds (`root_threshold` and `deployment_threshold`,
both defaulting to `1` so single-signer workflows remain the default).

Pre-quorum v1 trust stores remain verifiable with both thresholds set to
one. New stores sign explicit thresholds. Verifier-side minimum thresholds
and version floors still apply to older signatures.

## Optional M-of-N Quorum (Opt-In)

Teams can require multiple distinct keys to authorize trust-store updates and/or
deployment bundles without changing the `1`-of-`1` default:

- **Trust store quorum:** Set `CuTrustStore::set_root_threshold(m)` /
  `set_deployment_threshold(m)` (or `--root-threshold` / `--deployment-threshold`),
  co-sign with `CuSignedTrustStore::cosign_with_root` (or `repose trust cosign` /
  `repose-crypto trust-cosign`), and verify with
  `verify_with_roots_and_threshold(&pinned_roots, min_version, min_root_threshold)`.
- **Deployment bundle quorum:** Primary signer seals `deployment/manifest.json`;
  additional authorized `Deployment` keys append co-signatures to
  `deployment/manifest.sigs.json` (`CuManifestCosignatures`) via
  `cosign_deployment_bundle` (or `repose bundle cosign` / `repose-crypto bundle-cosign`).
  `CuVerifiedDeploymentBundle::verify` enforces
  `max(trust_store.deployment_threshold, params.min_deployment_signatures)` distinct,
  active `Deployment` signers and exposes `verified_signers()`. Re-sealing clears
  any stale `manifest.sigs.json`.

## Signed Robot Deployment Bundle

```text
deployment/
├── manifest.json
├── manifest.ed25519
├── manifest.ml-dsa-65
├── manifest.sigs.json       # optional: only written when co-signed for M-of-N quorum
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

## CLI (`repose` and `repose-crypto`)

`repose` (`cargo install repose-cli`) initializes a root-signed `trust/` store
and hybrid-signed `deployment/` bundle automatically on `repose new <name>`
(pass `--no-bundle` to skip) and exposes zero-flag project defaults:

```sh
repose new my_robot                           # creates app + trust/ + signed deployment/
cd my_robot && repose bundle verify           # verifies deployment/ against trust/
repose bundle sign --from-project . --bump    # syncs updated assets, bumps version, re-signs
repose bundle init --robot igus_rebel         # initializes trust/ + deployment/ in an existing project
repose keygen --out-key deploy2.key.json --out-pub deploy2.pub.json
repose trust rotate --root-key .repose/keys/root.key.json --add-key deploy2.pub.json --role deployment --label deploy-v2 --generation 2 --revoke <old-key-id>
repose trust cosign --store trust/trust-store.signed.json --root-key root2.key.json
repose bundle cosign --dir deployment --key safety-reviewer.key.json
repose verify audit --archive archive.json --checkpoint cp1.json
```

The workspace also ships a matching `repose-crypto` binary (`cargo run -p repose-crypto --bin repose-crypto -- ...`) with identical wire formats.
