# Security updates and recovery

For each affected release, the release owner records whether to backport,
upgrade or provide temporary mitigation. Include compatibility, deployment
constraints, support commitments and an explicit rationale for any deferred
fix. Coordinate disclosure through a private GitHub advisory and a temporary
private fork where needed. Keep embargoed details out of public builds.

1. Reproduce in isolation and add a regression test. Review the fix with a
   second maintainer. Run just pr-check, audit the workspace and packaged CLI,
   and verify affected configurations and migration on an isolated test system.
2. Follow the [release process](../../docs/versioning.md). Keep security
   updates separate from feature changes where feasible. Verify the tag,
   release checksums and workflow attestations against ReposeRobotics/repose.
   Check the published CLI archive and confirm the next monitor run covers it.
3. Publish affected and fixed versions, severity, mitigations, installation
   steps and residual risk. Coordinate timing with downstreams and upstreams.
   Verify the fix with the reporter when possible and record delivery.

## Applying an update

Use the official [releases](https://github.com/ReposeRobotics/repose/releases)
and [CLI registry](https://crates.io/crates/repose-cli). Select the fixed
version named in the advisory. Pin the reviewed workspace revision, update
the application lockfile, inspect dependency changes and rerun integration
tests. For the CLI use `cargo install repose-cli --locked --version X.Y.Z`
with the fixed version. Validate configuration and trust data offline before
deployment. Stage rollout and retain a known-good, unaffected recovery build.
Never bypass anti-rollback checks to recover.

## Key recovery

Stop signing and isolate affected runners. Identify suspect outputs since the
last trusted checkpoint. Revoke compromised delegated keys using a trusted
root, increase the trust-store version and distribute replacement trust data.
For possible root compromise, establish a new root independently and verify
its fingerprint through a separate trusted channel. Rebuild on clean
infrastructure, re-sign verified artifacts with fresh keys, test rejection
of old signatures and stale stores, and notify affected users before resuming.
