# Repose CRA applicability

This record explains how Regulation (EU) 2024/2847 (CRA) may apply to
Repose and to products built with it. It is a working assessment, not legal
advice. Confirm every open decision with counsel before relying on it.

## What Repose is

| Item | Value |
| --- | --- |
| Software | Rust robotics workspace (`repose-*` crates) and `repose-cli` |
| Source | <https://github.com/ReposeRobotics/repose> |
| Licence | Apache-2.0 |
| Distribution | GitHub releases, crates.io (`repose-cli`) |
| Intended use | Kinematics, planning, safety shielding, policy inference and signed deployment for robot controllers |
| Not intended for | Use as a certified safety function without an integrator's own safety case |

## Roles

| Party | Likely CRA role | Notes |
| --- | --- | --- |
| ReposeRobotics, for the open-source workspace | Open. Manufacturer (Art. 13) if supplied in the course of a commercial activity; open-source software steward (Art. 24) otherwise | Decision open. Depends on monetisation, paid support and how releases are offered |
| A company shipping a robot or controller that includes Repose | Manufacturer of that product (Art. 13) | Treats Repose as a third-party component (Art. 13(5)) |
| A company redistributing Repose builds under its own name | Manufacturer (Art. 21) | Takes on manufacturer duties for that build |
| Importers and distributors of the final product | Arts. 19 and 20 | Verify the manufacturer's CE marking and documentation |

## Classification

Repose is not assessed against Annex III or IV yet. Decision open.
The classification of an integrator's final product depends on that product,
not on Repose. Integrators record their own classification in their
`compliance/cra/applicability.md` (created by `repose audit init`).

## Conformity assessment

| Item | Status |
| --- | --- |
| Route (Module A, B+C, H, or EUCC) | Open, depends on the role and classification decisions |
| Harmonised standards or common specifications applied | None declared |
| Notified body | None |

## Component due diligence for integrators

Repose publishes the following for Art. 13(5) due diligence. Each release
attaches them and they can be checked offline:

- CycloneDX 1.6 SBOM (`sbom.cdx.json`) and the locked `workspace.lock` and
  `repose-cli.lock`.
- `cargo audit` results for the workspace and CLI.
- The CRA evidence report (`report.json`), signed with the Audit role key
  when one is configured, plus SHA-384 checksums and GitHub build attestations.
- Security advisories at
  <https://github.com/ReposeRobotics/repose/security/advisories>.

See [support](support.md) for monitoring coverage. No support end date has
been approved yet.

## Review history

| Date | Version | Reviewer | Decision |
| --- | --- | --- | --- |
| 2026-12-13 | v0.11 draft | Pending | Initial record. Role, classification and route open. |
