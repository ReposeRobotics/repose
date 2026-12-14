# Repose technical documentation index

Annex VII lists the technical documentation a manufacturer keeps. This index
points to where each part lives for Repose. Integrators reference this file
from their own technical documentation for the Repose component.

| Annex VII item | Where |
| --- | --- |
| 1. General description and intended purpose | [README](../../README.md), [applicability](applicability.md) |
| 2(a). Design and development, system architecture | [README](../../README.md), crate docs on docs.rs, [`docs/`](../../docs) |
| 2(b). Vulnerability handling, SBOM, disclosure contact, update distribution | [SECURITY.md](../../SECURITY.md), [vulnerability management](vulnerability-management.md), [updates](updates.md), release `sbom.cdx.json` |
| 2(c). Production and monitoring processes | [Release process](../../docs/versioning.md), [`release.yml`](../../.github/workflows/release.yml), [support](support.md) |
| 3. Cybersecurity risk assessment | [risk assessment](risk-assessment.md) |
| 4. Support period information | [support](support.md). No end date approved |
| 5. Harmonised standards and specifications applied | None declared. See [applicability](applicability.md) |
| 6. Test reports | [security tests](security-tests.md), CI logs, release `report.json` |
| 7. EU declaration of conformity | Not issued. Decision open |
| 8. SBOM (on request by authorities) | Release `sbom.cdx.json`, `workspace.lock`, `repose-cli.lock` |

## Release evidence

Each tagged release attaches these files:

| File | Content |
| --- | --- |
| `report.json` | `repose audit cra` output for this repository |
| `report.ed25519`, `report.ml-dsa-65` | Audit role signatures, when the signing key is configured |
| `sbom.cdx.json` | CycloneDX 1.6 SBOM |
| `workspace.lock`, `repose-cli.lock` | Locked dependency graphs used for the build |
| `cargo-audit.json`, `cli-audit.json` | RustSec results at release time |
| `vex.cdx.json` | CycloneDX VEX analysis of advisories that do not affect Repose |
| `cra-documents.tar.gz` | `SECURITY.md` and `compliance/cra/*.md` as released. `report.json` pins each file's SHA-384 |
| `SHA384SUMS.txt` | Checksums of the above |

Build provenance is attested with GitHub artifact attestations.

## Retention

Keep the evidence for each release for at least 10 years after the release
or for the support period, whichever is longer (Art. 13(13)). Who holds the
archive outside GitHub is open.
