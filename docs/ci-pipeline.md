# Repose CI & Supply-Chain Pipeline

Repose verifies real-time safety, `no_std` embedded compatibility, cross-process
determinism, SemVer stability, RustSec vulnerability hygiene, EU CRA readiness
evidence, and post-quantum (`Ed25519 + NIST FIPS 204 ML-DSA-65`) deployment
provenance across GitHub Actions and local `just` recipes.

## Workflows in This Repository

| Workflow | Triggers | What It Enforces |
|---|---|---|
| [`.github/workflows/ci.yml`](../.github/workflows/ci.yml) | PRs; pushes to `master` and `v0.*` | Formatting, clippy (`std`, `no_std`, `cu29/reflect`, `repose-cli`), `repose-cli` packaging, unit/integration/reflect/doctests, `.github/scripts` tests, `semver-check`, Linux/macOS `determinism`, library `examples`, and `bare-metal` (`aarch64-unknown-none`, `thumbv7em-none-eabihf`). |
| [`.github/workflows/security-cra.yml`](../.github/workflows/security-cra.yml) | PRs (code/security paths); pushes to `master` and `v0.*`; weekly Mondays 04:17 UTC; manual | `cargo-audit` on both the workspace and `repose-cli` lockfiles, `repose audit cra` + CycloneDX 1.6 SBOM generation and SHA-384 validation (`.github/scripts/cra_ci_summary.py`), 90-day evidence artifact upload, and cross-binary `repose` + `repose-crypto` post-quantum E2E verification (`.github/scripts/verify_pq_pipeline.py`). |
| [`.github/workflows/release.yml`](../.github/workflows/release.yml) | `v*` release tags | Generates `sbom.cdx.json`, `report.json`, `cargo-audit.json`, and `SHA384SUMS.txt`; optionally hybrid-signs (`Ed25519 + ML-DSA-65`) `report.json` when release signing secrets are configured; emits GitHub Build Provenance Attestations; attaches all evidence to the GitHub Release. |
| [`.github/workflows/repose-project-ci.yml`](../.github/workflows/repose-project-ci.yml) | `workflow_call` | Reusable CI workflow for downstream Repose robot applications created with `repose new`. |

## Running Locally

```sh
just pr-check       # fmt, clippy (std/no_std/reflect/repose-cli), tests, doctests, semver-check
just security-ci    # cargo-audit, repose audit cra, CycloneDX SBOM validation, PQ E2E pipeline
just bare-metal     # aarch64-unknown-none and thumbv7em-none-eabihf no_std builds
just determinism    # 5-process determinism hash check across all 20 scenarios
```

## Reusable CI Pipeline for Downstream Robot Apps

Projects created with `repose new my_robot` (or prepared with `repose audit init`)
already contain `.github/workflows/repose-ci.yml`, which calls this workflow
to run `cargo test`, `cargo audit`, `repose bundle verify`, and `repose audit cra`
(with CycloneDX 1.6 SBOM artifact upload and optional hybrid-signed CRA reports):

```yaml
name: Repose CI

on:
  push:
    branches: [main]
  pull_request:

permissions:
  contents: read

jobs:
  repose:
    uses: ReposeRobotics/repose/.github/workflows/repose-project-ci.yml@v0.11
    with:
      project-dir: "."
      verify-bundle: true
      min-bundle-version: "1"
      strict-cra: false
      run-cargo-audit: true
      run-cargo-test: true
    secrets:
      # Optional: authorized Audit-role key JSON for detached Ed25519 + ML-DSA-65
      # signatures over exported CRA report.json. Never commit private keys.
      REPOSE_AUDIT_KEY_JSON: ${{ secrets.REPOSE_AUDIT_KEY_JSON }}
```

## Optional Release Signing Secrets (`release.yml`)

When all three repository/environment secrets are configured, `release.yml`
signs and verifies `release-evidence/report.json` before attaching it to the
GitHub Release:

- `REPOSE_AUDIT_KEY_JSON`: Authorized `Audit`-role `CuHybridSigningKey` JSON.
- `REPOSE_TRUST_STORE_JSON`: Root-signed `trust-store.signed.json` authorizing that audit key.
- `REPOSE_ROOT_PUB_JSON`: Independently pinned `root.pub.json` public anchor.
- `CARGO_REGISTRY_TOKEN`: Optional crates.io API token to automatically publish `repose-cli` when its version in `tools/repose-cli/Cargo.toml` is newer than crates.io.

Keep `root.key.json` completely offline and out of CI secrets.
