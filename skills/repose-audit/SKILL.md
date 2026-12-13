---
name: repose-audit
description: Collect EU Cyber Resilience Act readiness evidence from a Repose project, export the Cargo inventory, review deployment drift and sign the report.
---

# CRA readiness evidence

Run `repose audit` or `repose audit cra` at the project root. Use
`--project DIR` to select another project. The command works offline,
does not execute project code, and does not edit the project by default.

1. Prepare `Cargo.toml`, `Cargo.lock`, `SECURITY.md` and the documents listed
   by the report in `compliance/cra/`. `repose audit init` creates templates
   for missing documents and a CI workflow without overwriting existing files
   (`repose new` does this unless `--no-compliance`). Use the version and build
   being assessed. Replace each `TODO(repose-cra)` with a real answer; the
   report shows documents that still contain it as `missing`. Never invent
   owners, dates or decisions the user has not given.
2. Run `cargo audit --json > compliance/cra/cargo-audit.json` separately
   with a current advisory database. Review warnings, ignores and target
   filters. Keep the report even if the scanner exits with findings.
3. Run `repose audit cra --strict --json --out evidence-v1` for CI.
   The output directory must be new. Exit 1 indicates a command error.
   Exit 2 indicates failed checks or missing evidence in strict mode.
   Exit 0 still requires human assessment.
4. For a signed report, supply `--root-pub /trusted/root.pub.json` and
   `--sign-key /secure/audit.key.json` with `--out`. Keep private keys out of
   exported evidence. Verify both detached signatures with `repose verify file`
   and the audit role. Compare the SHA-384 of `sbom.cdx.json` to the signed
   report's `sbom_sha384` before using it.

Inspect `present` documents and all `review` items manually. Confirm that the
lockfile inventory covers the shipped product, including non-Rust components.
A project-local root establishes internal consistency only. A successful
report signature authenticates the findings, including failures.
Use `repose verify audit` separately for Copper log archives.

For GitHub Actions, call the reusable workflow
`ReposeRobotics/repose/.github/workflows/repose-project-ci.yml@v0.11` (see
`docs/ci-pipeline.md`) or run `just security-ci` in the Repose workspace.
