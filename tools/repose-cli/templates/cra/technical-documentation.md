# {{project}} technical documentation index

Art. 31 and Annex VII. Keep the documentation for ten years after the product
is placed on the market or for the support period, whichever is longer
(Art. 13(13)). This file is an index. Link each item.

| Annex VII item | Location |
| --- | --- |
| 1. General description, intended purpose, versions, user information (Annex II) | TODO(repose-cra) |
| 2(a). Design and architecture, including how components build on each other | TODO(repose-cra) |
| 2(b). Vulnerability handling: SBOM, disclosure policy, contact, update distribution | `repose audit --out` (`sbom.cdx.json`), `SECURITY.md`, `compliance/cra/updates.md` |
| 2(c). Production and monitoring processes | TODO(repose-cra): CI workflow, release process |
| 3. Cybersecurity risk assessment | `compliance/cra/risk-assessment.md` |
| 4. Information used to set the support period | `compliance/cra/support.md` |
| 5. Harmonised standards, common specifications or certifications applied | TODO(repose-cra) |
| 6. Test reports | `compliance/cra/security-tests.md` |
| 7. EU declaration of conformity | TODO(repose-cra) |
| 8. SBOM for market surveillance on request | Exported evidence for each release |

## Components

| Component | Version | Source | SBOM |
| --- | --- | --- | --- |
| Repose | TODO(repose-cra) | https://github.com/ReposeRobotics/repose | Attached to the Repose release |
| Non-Cargo components (OS image, Python, firmware) | TODO(repose-cra) | | |

- Evidence archive location and retention owner: TODO(repose-cra)
