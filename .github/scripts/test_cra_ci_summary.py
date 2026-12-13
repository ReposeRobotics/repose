#!/usr/bin/env python3
"""Unit tests for .github/scripts/cra_ci_summary.py."""

from __future__ import annotations

import hashlib
import json
import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import cra_ci_summary  # noqa: E402


def write_json(path: pathlib.Path, obj: object) -> bytes:
    raw = (json.dumps(obj, indent=2) + "\n").encode("utf-8")
    path.write_bytes(raw)
    return raw


class CraCiSummaryTest(unittest.TestCase):
    def _make_valid_fixture(self, root: pathlib.Path) -> tuple[pathlib.Path, pathlib.Path, pathlib.Path]:
        sbom_path = root / "sbom.cdx.json"
        sbom_raw = write_json(
            sbom_path,
            {
                "bomFormat": "CycloneDX",
                "specVersion": "1.6",
                "version": 1,
                "components": [
                    {
                        "type": "library",
                        "bom-ref": "cargo-1",
                        "name": "repose-crypto",
                        "version": "0.11.0",
                    }
                ],
            },
        )
        sbom_sha = hashlib.sha384(sbom_raw).hexdigest()

        report_path = root / "report.json"
        write_json(
            report_path,
            {
                "schema": "repose.cra-evidence.v1",
                "regulation": "EU 2024/2847",
                "scope": "Selected CRA evidence only. Human assessment required.",
                "tool_version": "0.1.1",
                "generated_unix_s": 1_800_000_000,
                "sbom_sha384": sbom_sha,
                "findings": [
                    {
                        "id": "project",
                        "reference": "Art. 13",
                        "status": "present",
                        "evidence": "Cargo.toml",
                        "detail": "Cargo workspace",
                    },
                    {
                        "id": "vulnerabilities",
                        "reference": "Annex I",
                        "status": "verified",
                        "evidence": "compliance/cra/cargo-audit.json",
                        "detail": "0 vulnerabilities, 1 warning",
                    },
                    {
                        "id": "disclosure",
                        "reference": "Annex I",
                        "status": "missing",
                        "evidence": "SECURITY.md",
                        "detail": "Add SECURITY.md",
                    },
                ],
            },
        )

        audit_path = root / "cargo-audit.json"
        write_json(
            audit_path,
            {
                "lockfile": {"dependency-count": 42},
                "vulnerabilities": {"found": False, "count": 0, "list": []},
                "warnings": {
                    "unmaintained": [
                        {
                            "advisory": {"id": "RUSTSEC-2024-0436"},
                            "package": {"name": "paste", "version": "1.0.15"},
                        }
                    ]
                },
            },
        )
        return report_path, sbom_path, audit_path

    def test_valid_non_strict_passes_and_renders_summary(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            report_path, sbom_path, audit_path = self._make_valid_fixture(root)
            summary_path = root / "summary.md"

            rc = cra_ci_summary.main(
                [
                    "--report",
                    str(report_path),
                    "--sbom",
                    str(sbom_path),
                    "--cargo-audit",
                    f"workspace={audit_path}",
                    "--summary-out",
                    str(summary_path),
                ]
            )
            self.assertEqual(rc, 0)
            md = summary_path.read_text(encoding="utf-8")
            self.assertIn("PASSED", md)
            self.assertIn("CycloneDX SBOM", md)
            self.assertIn("42", md)
            self.assertIn("repose", md.lower())

    def test_strict_mode_blocks_missing_findings(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            report_path, sbom_path, audit_path = self._make_valid_fixture(root)
            errors, _ = cra_ci_summary.validate_evidence(
                report_path,
                sbom_path,
                [("workspace", audit_path)],
                strict=True,
            )
            self.assertTrue(any("missing findings in strict mode" in e for e in errors))

    def test_required_findings_must_be_present(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            report_path, sbom_path, audit_path = self._make_valid_fixture(root)
            errors, _ = cra_ci_summary.validate_evidence(
                report_path,
                sbom_path,
                [("workspace", audit_path)],
                required=["project", "vulnerabilities"],
            )
            self.assertEqual(errors, [])
            errors, _ = cra_ci_summary.validate_evidence(
                report_path,
                sbom_path,
                [("workspace", audit_path)],
                required=["project", "disclosure", "testing"],
            )
            self.assertIn("CRA report lacks required findings: disclosure, testing", errors)

    def test_vex_states_are_listed_for_warnings(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            report_path, sbom_path, audit_path = self._make_valid_fixture(root)
            vex_path = root / "vex.cdx.json"
            write_json(vex_path, {"bomFormat": "CycloneDX", "specVersion": "1.6", "vulnerabilities": []})
            errors, data = cra_ci_summary.validate_evidence(
                report_path, sbom_path, [("workspace", audit_path)], vex_path=vex_path
            )
            self.assertEqual(errors, [])
            self.assertIn("| `RUSTSEC-2024-0436` | `paste 1.0.15` | unmaintained | unanalysed |",
                          cra_ci_summary.render_markdown(data, errors))
            write_json(
                vex_path,
                {
                    "bomFormat": "CycloneDX",
                    "specVersion": "1.6",
                    "vulnerabilities": [
                        {"id": "RUSTSEC-2024-0436", "analysis": {"state": "not_affected"}},
                        {"id": "RUSTSEC-0000-0000"},
                    ],
                },
            )
            errors, data = cra_ci_summary.validate_evidence(
                report_path, sbom_path, [("workspace", audit_path)], vex_path=vex_path
            )
            self.assertEqual(errors, ["VEX entry RUSTSEC-0000-0000 has no analysis state"])
            self.assertIn("| not_affected |", cra_ci_summary.render_markdown(data, errors))

    def test_sbom_sha384_mismatch_fails(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            report_path, sbom_path, audit_path = self._make_valid_fixture(root)
            sbom_path.write_text(sbom_path.read_text(encoding="utf-8") + " ", encoding="utf-8")
            errors, _ = cra_ci_summary.validate_evidence(
                report_path,
                sbom_path,
                [("workspace", audit_path)],
            )
            self.assertTrue(any("SBOM SHA-384 mismatch" in e for e in errors))

    def test_cargo_audit_vulnerability_fails(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            report_path, sbom_path, audit_path = self._make_valid_fixture(root)
            write_json(
                audit_path,
                {
                    "lockfile": {"dependency-count": 42},
                    "vulnerabilities": {
                        "found": True,
                        "count": 1,
                        "list": [
                            {
                                "advisory": {"id": "RUSTSEC-2026-0620", "title": "AVX-512 bug"},
                                "package": {"name": "curve25519-dalek", "version": "4.1.3"},
                            }
                        ],
                    },
                    "warnings": {},
                },
            )
            errors, _ = cra_ci_summary.validate_evidence(
                report_path,
                sbom_path,
                [("workspace", audit_path)],
            )
            self.assertTrue(any("RUSTSEC-2026-0620" in e for e in errors))

    def test_failed_cra_finding_fails(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            report_path, sbom_path, audit_path = self._make_valid_fixture(root)
            report = json.loads(report_path.read_text(encoding="utf-8"))
            report["findings"].append(
                {
                    "id": "config-match",
                    "reference": "Annex I",
                    "status": "failed",
                    "evidence": "copperconfig.ron",
                    "detail": "Config drift detected",
                }
            )
            write_json(report_path, report)
            errors, _ = cra_ci_summary.validate_evidence(
                report_path,
                sbom_path,
                [("workspace", audit_path)],
            )
            self.assertTrue(any("failed findings: config-match" in e for e in errors))

    def test_wrong_cyclonedx_version_fails(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            report_path, sbom_path, audit_path = self._make_valid_fixture(root)
            sbom = json.loads(sbom_path.read_text(encoding="utf-8"))
            sbom["specVersion"] = "1.5"
            raw = write_json(sbom_path, sbom)
            report = json.loads(report_path.read_text(encoding="utf-8"))
            report["sbom_sha384"] = hashlib.sha384(raw).hexdigest()
            write_json(report_path, report)
            errors, _ = cra_ci_summary.validate_evidence(
                report_path,
                sbom_path,
                [("workspace", audit_path)],
            )
            self.assertTrue(any("specVersion must be '1.6'" in e for e in errors))


if __name__ == "__main__":
    unittest.main()
