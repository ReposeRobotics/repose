# Integrating Repose into a CRA-ready product

This guide is for companies that build a robot, controller or software product
with Repose and place it on the EU market. It covers who does what under the
Cyber Resilience Act (Regulation (EU) 2024/2847, "CRA"), how to set up the
evidence in your own repository, and how to treat Repose as a third-party
component.

Repose gives you tooling and evidence. It does not certify conformity and it
is not legal advice. Your product's manufacturer makes the CRA decisions.

## Who is responsible for what

| Topic | Your company (manufacturer of the product) | Repose |
| --- | --- | --- |
| Applicability, product class, conformity route, CE marking, EU declaration | Decides and documents | Not involved |
| Risk assessment of the product (Art. 13(2)) | Writes and maintains | Publishes its own [component risk assessment](../compliance/cra/risk-assessment.md) |
| Secure defaults of the product | Chooses and tests | Documents library defaults in [secure defaults](../compliance/cra/secure-defaults.md) |
| SBOM of the product | Owns the final SBOM | Publishes a CycloneDX 1.6 SBOM per release |
| Due diligence on third-party components (Art. 13(5)) | Reviews Repose like any other dependency | Publishes SBOM, lockfiles, `cargo audit` results, signed evidence and advisories |
| Vulnerability handling (Annex I Part II) | Runs its own intake, triage, fixes and updates | Runs [private reporting](../SECURITY.md) and [triage](../compliance/cra/vulnerability-management.md) for Repose |
| Reporting actively exploited vulnerabilities and severe incidents (Art. 14) | Reports to its CSIRT and ENISA | Reports for Repose itself when it is the manufacturer, and tells downstreams via advisories |
| Support period (Art. 13(8)) | Sets the product's support period | No end date approved yet. See [support](../compliance/cra/support.md) |

If you find a vulnerability in Repose, report it to Repose privately (Art.
13(6)) through [GitHub](https://github.com/ReposeRobotics/repose/security/advisories/new).

## Step 1: create or prepare the project

New project:

```sh
cargo install repose-cli --locked
repose new my_robot --robot igus_rebel
```

`repose new` creates a signed `deployment/` bundle, a trust store under
`trust/`, signing keys under `.repose/keys/` (gitignored), `SECURITY.md`,
the CRA templates under `compliance/cra/` and `.github/workflows/repose-ci.yml`.

Existing Cargo project:

```sh
repose audit init --project .          # add --no-ci to skip the workflow
repose bundle init --robot igus_rebel  # if you deploy signed bundles
```

`repose audit init` never overwrites a file. Existing files are listed as
`kept`.

Move `.repose/keys/root.key.json` offline before you deploy to hardware.

## Step 2: answer the templates

Every company-specific answer in the templates is marked `TODO(repose-cra)`.
`repose audit` reports a document as `Missing` while any marker remains, and
`repose audit --strict` fails.

```sh
rg -n 'TODO\(repose-cra\)' SECURITY.md compliance/cra
```

| File | What you decide |
| --- | --- |
| `SECURITY.md` | Reporting contact, response times, advisory location |
| `compliance/cra/applicability.md` | Role, product class, conformity route, standards |
| `compliance/cra/risk-assessment.md` | Intended use, trust boundaries, risks, owners, residual risk |
| `compliance/cra/secure-defaults.md` | Shipped configuration and reset behaviour |
| `compliance/cra/security-tests.md` | Which tests run, when, and where results are kept |
| `compliance/cra/support.md` | Support period, end date and rationale |
| `compliance/cra/updates.md` | How fixes are built, signed, distributed and rolled back |
| `compliance/cra/incident-response.md` | Owners, CSIRT contact and the 24 h / 72 h / 14 day / 1 month deadlines |
| `compliance/cra/technical-documentation.md` | Where each Annex VII item lives |

Replace a marker only with a real decision. Write "Not applicable" with a
reason where a row does not apply.

## Step 3: turn on CI

The generated workflow calls the reusable
[`repose-project-ci.yml`](../.github/workflows/repose-project-ci.yml). It runs
`cargo test`, `cargo audit`, `repose bundle verify` and `repose audit cra`
on every push, every pull request and weekly, and uploads the evidence.

| Input | Default | When to change |
| --- | --- | --- |
| `project-dir` | `.` | Project lives in a subdirectory |
| `verify-bundle` | `true` (`false` if no `deployment/` existed at init) | Set `true` once you ship signed bundles |
| `root-pub` | empty | Pin a root key provisioned outside the repository |
| `min-bundle-version` | empty | Enforce an anti-rollback floor in CI |
| `strict-cra` | `false` | Set `true` once every `TODO(repose-cra)` is answered and `deployment/` holds a signed bundle |
| `repose-cli-version` | latest | Pin for reproducible evidence |

To sign the exported `report.json`, add the Audit role key as the
`REPOSE_AUDIT_KEY_JSON` repository secret. The generated workflow withholds it
from pull request runs, which execute unreviewed code.

## Step 4: produce release evidence

For each release of your product:

```sh
cargo audit --json > compliance/cra/cargo-audit.json
repose audit --strict --out evidence-v1.2.0 \
  --root-pub /trusted/root.pub.json --sign-key /secure/audit.key.json
```

`evidence-v1.2.0/` then holds `report.json` (SHA-384 digests of every
evidence file), `sbom.cdx.json` and, when signed, `report.ed25519` and
`report.ml-dsa-65`. Keep it with the release for at least 10 years or the
support period, whichever is longer (Art. 13(13)). See
[export and verify](../tools/repose-cli/README.md#export-and-verify) for
how a reviewer checks the signature.

## Step 5: treat Repose as a component

For each Repose version you ship:

1. Record the version or commit in `compliance/cra/technical-documentation.md`.
2. Download the release evidence from
   [GitHub releases](https://github.com/ReposeRobotics/repose/releases) and
   check it:
   ```sh
   sha384sum -c SHA384SUMS.txt
   gh attestation verify sbom.cdx.json --repo ReposeRobotics/repose
   ```
3. Review `cargo-audit.json` and `cli-audit.json` from that release, and the
   [Repose advisories](https://github.com/ReposeRobotics/repose/security/advisories).
   Watch the repository for security advisories to get new ones.
4. Read Repose's [risk assessment](../compliance/cra/risk-assessment.md) and
   [secure defaults](../compliance/cra/secure-defaults.md). Carry the risks
   that apply to your product into your own risk assessment.

### Merging SBOMs

Your project's `sbom.cdx.json` is generated from your `Cargo.lock`, so it
already lists the Repose crates you depend on at the versions you actually
build. You do not need to merge in Repose's workspace SBOM for that. Use the
Repose release SBOM to check that the versions match a release you reviewed.
Add non-Cargo components (firmware, OS image, ONNX models, Python sidecars)
to your product SBOM in your release process. If you need a single file, a
tool such as `cyclonedx-cli merge` can combine CycloneDX documents.

## Further reading

- [CLI CRA evidence reference](../tools/repose-cli/README.md#cra-readiness-evidence)
- [CI pipeline](ci-pipeline.md)
- [Repose security policy](../SECURITY.md)
- [Regulation (EU) 2024/2847](https://eur-lex.europa.eu/eli/reg/2024/2847/oj/eng)
