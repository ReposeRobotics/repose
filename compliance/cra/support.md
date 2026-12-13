# Repose release monitoring and support

The monitoring scope covers stable GitHub workspace releases from v0.10.0
and all stable repose-cli versions on crates.io, including yanked versions.
Earlier workspace tags lack archived dependency records. Include your actual
Cargo.lock with private reports if possible, after reviewing it for sensitive
source URLs. Applications can resolve different dependencies.

| Distribution | Evidence used for daily RustSec checks |
| --- | --- |
| v0.10.0 | [Reconstructed lockfile](v0.10.0.lock) generated on 2026-12-13 with cargo generate-lockfile from commit 56725a70700ef5cc8083b52e5de1c2e246fbd1ea. Original build dependencies are unknown. |
| Subsequent stable workspace releases | Attested workspace.lock and repose-cli.lock from the release workflow for that tag |
| Published CLI | Cargo.lock inside each registry archive, checked against its crates.io SHA-256 |

Monitoring continues across minor releases. It does not establish a guaranteed
maintenance term or backport entitlement. No support end date has been approved
here. Before commercial distribution, the responsible publisher must document
the applicable support period, rationale, end date, update availability and
user notice for each distribution. Record decisions in release notes and
review them before retiring any series. Preserve evidence after retirement.

Release owners must reconcile the published versions and asset hashes with the
scan log after every release and monthly thereafter. Investigate missing,
changed or withdrawn assets immediately. Retain the original evidence privately.
See [triage](vulnerability-management.md) and [updates](updates.md).
