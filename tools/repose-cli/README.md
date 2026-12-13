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
