# repose-crypto

Post-quantum hybrid cryptography, independently provisioned trust anchors,
signed robot deployment bundles, and tamper-evident Copper black-box hash
chains for [`copper-rs`](https://github.com/copper-project/copper-rs).

## Cryptographic Baseline

- **Content integrity:** SHA-384 (`48` bytes / `96` hex characters, constant-time matching)
- **Classical signatures:** Ed25519 (`verify_strict`, RFC 8032)
- **Post-quantum signatures:** ML-DSA-65 (NIST FIPS 204)

## `no_std` vs `std` Split

- **`no_std` (embedded & bare-metal):** `CuSha384Digest`, `CuSha384Hasher`,
  `CuKeyId`, `CuKeyRole`, `CuVerificationPolicy`, `CuArtifactIdentity`,
  `CuLogChainHead`, `CuLogSegmentHeader`, `CuLogHashChain`, and
  `CuKeyframeSeal`. Zero hot-path allocations.
- **`std` (host startup & offline audit):** `CuHybridSigningKey` (zeroized on
  drop), `CuHybridVerifyingKey`, `CuHybridSignature`, `CuDetachedSignature`,
  root-signed `CuTrustStore` / `CuSignedTrustStore` with key rotation,
  revocation, anti-downgrade, and anti-rollback (`CuRollbackState`), signed
  deployment bundles (`CuDeploymentBundleBuilder`,
  `CuVerifiedDeploymentBundle`), tamper-evident log archives (`CuLogArchive`,
  `CuLogSegmentRecord`, `CuLogCheckpoint`, `CuSignedKeyframe`), and
  domain-separated `CuSignedEnvelope<T>` for incident reports, scorecards, and
  software release manifests (`CuReleaseManifest`).

## Signed Deployment Bundle Layout

```text
deployment/
├── manifest.json
├── manifest.ed25519
├── manifest.ml-dsa-65
├── manifest.sigs.json       # optional: present only when co-signed for M-of-N quorum
├── copperconfig.ron
├── robot.urdf
├── robot.srdf
├── calibration.json
├── policy.onnx
└── build-provenance.json
```

Verify the complete bundle at startup against a root-signed trust store before
starting the Copper control loop:

```rust,no_run
use repose_crypto::{
    CuBundleVerifyParams, CuHybridVerifyingKey, CuSignedTrustStore,
    CuVerifiedDeploymentBundle,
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
let config_bytes = bundle.read_verified_artifact(repose_crypto::CuBundleArtifactKind::CopperConfig)?;
# let _ = config_bytes;
# Ok(())
# }
```

## Optional M-of-N Quorum Signatures (Opt-In)

By default, trust stores and deployment bundles require `1`-of-`1` signatures
(`root_threshold = 1`, `deployment_threshold = 1`), and `manifest.sigs.json` is
omitted. Teams that want defense-in-depth against a single compromised laptop or
CI runner can opt into M-of-N quorum signing for root updates, deployment
bundles, or both:

- Set `root_threshold` (`--root-threshold <m>`) and/or `deployment_threshold`
  (`--deployment-threshold <m>`) when creating or rotating a `CuTrustStore`.
- Collect distinct offline root co-signatures with `CuSignedTrustStore::cosign_with_root`
  (or `repose trust cosign` / `repose-crypto trust-cosign`) and verify against all
  pinned root public keys with `verify_with_roots_and_threshold`.
- Collect distinct deployment co-signatures into `deployment/manifest.sigs.json`
  with `cosign_deployment_bundle` (or `repose bundle cosign` /
  `repose-crypto bundle-cosign`); duplicate, revoked, or wrong-role signers are
  rejected, and re-sealing clears stale co-signatures automatically.

## Offline Tooling CLI (`repose` and `repose-crypto`)

The main `repose` CLI (`cargo install repose-cli`) initializes a root-signed
`trust/` store and hybrid-signed `deployment/` bundle automatically on
`repose new <name>` and provides zero-flag project defaults:

```bash
repose bundle init --robot igus_rebel
repose bundle sign --from-project . --bump
repose bundle verify
repose trust rotate --root-key .repose/keys/root.key.json --add-key deploy2.pub.json --role deployment --label deploy-v2 --generation 2 --revoke <old-key-id>
repose verify audit --archive archive.json --checkpoint checkpoint.json
```

You can also run the standalone `repose-crypto` binary directly from this crate:

```bash
cargo run -p repose-crypto --bin repose-crypto -- keygen --out-key root.key.json --out-pub root.pub.json
cargo run -p repose-crypto --bin repose-crypto -- trust-init --root-key root.key.json --add-key deploy.pub.json deployment prod-deploy --out trust-store.signed.json
cargo run -p repose-crypto --bin repose-crypto -- bundle-sign --dir deployment --key deploy.key.json --bundle-id rebel-cell-1 --bundle-version 1 --robot igus_rebel
cargo run -p repose-crypto --bin repose-crypto -- bundle-verify --dir deployment --store trust-store.signed.json --root-pub root.pub.json
```
