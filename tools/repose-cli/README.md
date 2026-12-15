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
repose run
```

## Start a program

Run `repose new` and choose SO-ARM100, then select a starter. For example,
to draw a square in simulation from the command line, run

```sh
repose new sketch --example drawing
cd sketch
repose run
```

| Example | Program |
| --- | --- |
| `hello` | Template default, move all joints out and back |
| `blank` | Empty step list |
| `joint` | Sweep the base left and right |
| `cartesian` | Raise and lower the tool |
| `pick-place` | Simulate a transfer with pauses in place of gripper commands |
| `planning` | Plan to a target and back with the configured planner |
| `drawing` | Trace a 1 cm square in the X-Z plane |

Edit `src/program.rs` and run again. On Linux and macOS, the generated
runner installs MuJoCo on first use and opens its viewer. Use
`repose run --headless` without a display. Add `--release` for an optimized
build. Cargo resolves dependencies on first use. Later runs use `--locked`
when Cargo.lock exists. Review dependency changes before updating the lockfile.

Only run trusted projects. Cargo executes project code, including build scripts.
The CLI checks deployment artifacts and configuration against the project-local
root when a bundle exists. This does not authenticate Rust sources or establish
that motion is safe. Confirm the root independently. A simulator project created
without signing can run with a warning.

Motion examples target the default simulated arm only. The hardware wizard
starts with a blank step list. Even a blank program can enable drives.
Hardware requires a signed matching configuration, `repose run --hardware`
and an interactive confirmation. Review the endpoint, program, workspace
and machine safeguards before starting. Direct Cargo commands bypass CLI checks.

## Guided setup and diagnostics

Run `repose` for the terminal wordmark and command list. In a Cargo project
root it shows a read-only overview instead. Run `repose new` in an interactive
terminal to choose a robot and toggle signing, CRA templates and Git. Use
the arrow keys, Space and Enter. Confirming creates files. Starting the app
is a separate step. UR5e and igus ReBeL apps can move physical hardware.

For scripts use `repose new my_robot` for the default simulator. The wizard
requires interactive input and output and is skipped when `CI` is set.
Hardware templates still request a controller address.

- `repose status` checks the current project, deployment against its local
  trust root, configuration drift and CRA evidence. Verify root fingerprints
  independently. Evidence counts measure file coverage only.
- `repose doctor` also checks Rust, Cargo, Git and optional simulator Python
  modules. The Rust minimum targets generated apps. This runs local tools
  without building or starting the app.
- Both accept `--json`. Exit codes are 0 for no failed checks, 1 for command
  errors and 2 for failed checks. Warnings alone return 0. Set `NO_COLOR=1`
  for plain text.

## Customer-run CI

With a Repose CI license, run these commands inside your project.

```sh
repose ci init
repose ci login
repose ci test
```

The hidden login prompt also accepts a key on stdin. The CLI saves it in
`~/.config/repose/ci.key` (0600 on Unix). Login checks the format only.
CI jobs require the `REPOSE_CI_KEY` secret. Configure it for the `repose-ci`
GitHub environment and require approval before allowing untrusted changes
to access it. The generated `.github/workflows/repose-gate.yml` runs on a
GitHub runner and saves the results as an artifact in your repository.
It skips fork PRs and leaves the separate CRA workflow alone.

Each admitted test consumes one run, including failed checks. Licensing sends
the bearer key, feature and a random challenge to `license.getrepose.dev`.
The server sees connection metadata and verifies access. It never needs a
commit, repo, policy or report. A network failure stops the check.

The default mode verifies the signed `deployment/` against `trust/` and writes
`artifacts/repose-ci/verdict.json`. It does not execute robot code. For a
policy or planner simulation, set `mode = "policy"` or `mode = "planner"` in
`.repose/ci.toml`, set `REPOSE_CI_GATE` to an absolute path to your trusted
license-aware gate binary and install it on the runner. Optional `args` are
passed through to the gate. Only run trusted code with credentials.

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

### Optional M-of-N Quorum (Opt-In)

Single-signer (`1`-of-`1`) is the default so getting started stays frictionless.
Teams that want multi-party approval (e.g., `2`-of-`3` roots and/or `2`-of-`3`
deployment signers such as CI + a safety reviewer) can opt in without changing
the default workflow:

```sh
# Create a trust store requiring 2-of-3 roots and 2-of-3 deployment signers
repose trust init \
  --root-key r1.key.json --root-label root-1 \
  --root-threshold 2 --deployment-threshold 2 \
  --add-key r2.pub.json root root-2 \
  --add-key r3.pub.json root root-3 \
  --add-key ci.pub.json deployment ci-signer \
  --add-key safety.pub.json deployment safety-reviewer \
  --add-key backup.pub.json deployment backup-reviewer \
  --out trust/trust-store.signed.json

# Second root holder co-signs offline (or pass --root-cosign-key r2.key.json during init)
repose trust cosign --store trust/trust-store.signed.json --root-key r2.key.json

# Primary signer seals deployment/, second signer appends a co-signature into manifest.sigs.json
repose bundle sign --from-project . --bump --key ci.key.json
repose bundle cosign --dir deployment --key safety.key.json

# Verify against the pinned root set (enforces both root and deployment thresholds)
repose bundle verify \
  --root-pub trust/r1.pub.json \
  --root-pub trust/r2.pub.json \
  --root-pub trust/r3.pub.json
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

See the [CRA integration guide](../../docs/cra-integration.md) for the
end-to-end path from `repose new` to release evidence.

`repose new` writes `SECURITY.md`, templates for every document below and
`.github/workflows/repose-ci.yml`. For an existing project run:

```sh
repose audit init            # never overwrites existing files; --no-ci skips the workflow
```

Each template marks open decisions with `TODO(repose-cra)`. A document that
still contains the marker is reported as `missing`, so `--strict` blocks until
every field is answered. `compliance/cra/README.md` maps each file to its CRA
article.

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
