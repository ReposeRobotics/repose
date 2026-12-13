# Repose CLI

Create a Rust robot application from the [Repose bridges template](https://github.com/ReposeRobotics/repose-bridges/tree/master/templates/robot-app)
and manage post-quantum (Ed25519 + NIST FIPS 204 ML-DSA-65) trust stores,
signed `deployment/` bundles, detached file signatures, and tamper-evident
audit archives.

The default project simulates a five-joint SO-ARM100 on Linux or macOS.
Use Rust 1.98 or newer, Git and Python 3 with venv and pip.

```sh
cargo install repose-cli
repose new my_robot
cd my_robot
repose bundle verify
cargo run -- --viewer
```

## Signed Deployment Bundles (Default in `repose new`)

By default, `repose new <name>` initializes a root-signed post-quantum trust
store (`trust/trust-store.signed.json`, `trust/root.pub.json`), gitignored
signing keys (`.repose/keys/`), and a hybrid-signed `deployment/` bundle
(`manifest.json`, `manifest.ed25519`, `manifest.ml-dsa-65`, `copperconfig.ron`,
`build-provenance.json`, plus any URDF/SRDF/calibration/ONNX artifacts). Pass
`--no-bundle` to skip bundle initialization.

Move `.repose/keys/root.key.json` offline before deploying to physical hardware.

```sh
# Initialize a bundle inside an existing Repose project
repose bundle init --robot igus_rebel

# Sync updated config/models into deployment/, bump version, and re-sign
repose bundle sign --from-project . --bump

# Verify deployment/ against trust/trust-store.signed.json + trust/root.pub.json
repose bundle verify

# Rotate or revoke keys in the root-signed trust store
repose keygen --out-key .repose/keys/deploy-v2.key.json --out-pub trust/deploy-v2.pub.json
repose trust rotate --root-key .repose/keys/root.key.json --add-key trust/deploy-v2.pub.json --role deployment --label deploy-v2 --generation 2 --revoke <old-key-id>

# Verify detached file signatures or tamper-evident Copper log archives
repose sign --file policy.onnx --key .repose/keys/deploy-v2.key.json --out-ed25519 policy.ed25519 --out-mldsa65 policy.mldsa65
repose verify file --file policy.onnx --key-id <key-id> --ed25519 policy.ed25519 --mldsa65 policy.mldsa65
repose verify audit --archive archive.json --checkpoint checkpoint.json
```

## Templates & Hardware Profiles

On a server, use `cargo run` for a headless simulation. The first run installs
MuJoCo and NumPy in the project's `.venv`. Edit `src/program.rs` to change the
motion and run the project again.

The standard profiles use Git and the built-in Liquid renderer. For custom
template hooks or a missing Git executable, the CLI uses `cargo-generate`.
If needed, it builds a temporary copy for that invocation.

Run `repose new --help` for the template branch and robot profile options.
The `ur5e` and `igus_rebel` profiles can move physical hardware. Check the
controller address in `copperconfig.ron` before starting either profile.

[Getting started](https://getrepose.dev/get-started)

## CRA readiness evidence

Run the offline collector from a Rust robot project or a Cargo workspace.
`repose audit` defaults to the CRA profile. It reads local evidence without
building the project, fetching advisories or executing project scripts.

```sh
repose audit
repose audit cra --project my_robot --json
# From the project root, prepare the scanner input separately
mkdir -p compliance/cra
cargo audit --json > compliance/cra/cargo-audit.json
repose audit --strict --out evidence-v1
```

The optional scanner input comes from `cargo-audit`. Preserve its exit status
in CI. The collector reports vulnerability and warning counts. Check the
database age, filters, ignored advisories and matching lockfile manually.
The collector cannot establish the authenticity or freshness of supplied files.

| Finding | Evidence under the project root |
|---|---|
| Project and inventory | `Cargo.toml`, `Cargo.lock` |
| Coordinated disclosure | `SECURITY.md` |
| Vulnerability scan | `compliance/cra/cargo-audit.json` |
| Scope and risk | `compliance/cra/applicability.md`, `risk-assessment.md` in the same folder |
| Secure defaults and testing | `compliance/cra/secure-defaults.md`, `security-tests.md` in the same folder |
| Lifecycle and reporting | `compliance/cra/support.md`, `updates.md`, `incident-response.md` in the same folder |
| Technical file | `compliance/cra/technical-documentation.md` |
| Deployment integrity | `deployment/`, `trust/` and the project's `copperconfig.ron` |

`verified` applies only to cryptographic checks and configuration matches.
The default root comes from the same project. Pass an independently provisioned
`--root-pub FILE` for an external trust anchor. Deployment verification uses
the system clock and the trust store's version floor. It does not track
historical versions. `present` means a file was read and fingerprinted.
Markdown is checked for non-empty UTF-8 only. Evidence files are limited to
16 MiB each and may not be symlinks. `review` requires a human decision.

Exit 0 means collection completed without blocking findings. Exit 1 indicates
a command or export error. Exit 2 indicates a failed check, including a
reported vulnerability, malformed evidence, tampering or configuration drift.
`--strict` also blocks on missing inputs. Reports remain available on exit 2.
These are project conventions for selected [CRA requirements](https://eur-lex.europa.eu/eli/reg/2024/2847/oj/eng).
They cannot determine legal applicability or certify conformity.

### Export and verify

`--out` creates a new directory under an existing parent. `report.json`
contains SHA-384 evidence digests and the digest of `sbom.cdx.json` when a
valid lockfile was available. The [CycloneDX 1.6](https://cyclonedx.org/docs/1.6/json/)
inventory includes all locked packages, including development and optional
dependencies. Reconcile it with the shipped build and add non-Cargo components
in your release process. The report does not include document bodies or keys.

```sh
repose audit --out evidence-v2 --root-pub /trusted/root.pub.json \
  --sign-key /secure/audit.key.json
# Use the authorized audit key ID printed on stderr
repose verify file --role audit --key-id "$AUDIT_KEY_ID" \
  --root-pub /trusted/root.pub.json --file evidence-v2/report.json \
  --ed25519 evidence-v2/report.ed25519 --mldsa65 evidence-v2/report.ml-dsa-65
shasum -a 384 evidence-v2/sbom.cdx.json
```

Compare the last digest with `sbom_sha384` in the verified report. Signing
attests to the recorded results, even if they include gaps or failures.
`repose verify audit` remains the separate Copper archive verifier.

The `repose-cli` package also exposes the `repose_audit` Rust library.
`collect_cra(project, unix_seconds)` collects document and dependency evidence.
The CLI adds trust-store and bundle verification, configuration comparison,
export and signing.

## GitHub Actions CI Integration

Downstream robot apps can call Repose's reusable CI workflow
(`ReposeRobotics/repose/.github/workflows/repose-project-ci.yml@v0.11`) to run
`cargo test`, `cargo audit`, `repose bundle verify`, and `repose audit cra` with
CycloneDX 1.6 SBOM artifacts and optional post-quantum report signing. See
[`docs/ci-pipeline.md`](../../docs/ci-pipeline.md) for inputs and secrets.
