#!/usr/bin/env python3
"""Validate Repose CRA evidence, CycloneDX 1.6 SBOM, and cargo-audit reports for CI.

Checks:
  1. `report.json` parses cleanly and contains non-empty CRA findings.
  2. `sbom.cdx.json` is valid CycloneDX 1.6 JSON with non-empty components and
     its SHA-384 matches `report.json`'s `sbom_sha384`.
  3. Every supplied `cargo-audit --json` report has zero unaddressed
     vulnerabilities (warnings such as unmaintained crates are surfaced in the
     summary without failing).
  4. No CRA finding has status `failed` (and in `--strict` mode, none has
     status `missing`).
  5. Every finding named with `--require` is `present` or `verified`.
  6. `--vex` is CycloneDX 1.6 JSON. Each cargo-audit warning is listed with
     its VEX analysis state, or as unanalysed. Neither blocks.

Optionally writes a Markdown table to `--summary-out` (such as
`$GITHUB_STEP_SUMMARY`).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import sys
from typing import Any


STATUS_ICONS = {
    "verified": "PASS (verified)",
    "present": "PASS (present)",
    "review": "REVIEW",
    "missing": "MISSING",
    "failed": "FAIL",
}


def sha384_hex(data: bytes) -> str:
    return hashlib.sha384(data).hexdigest()


def parse_json_file(path: pathlib.Path, label: str) -> tuple[dict[str, Any], bytes]:
    if not path.is_file():
        raise ValueError(f"{label} not found: {path}")
    raw = path.read_bytes()
    try:
        parsed = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"{label} is not valid JSON ({path}): {exc}") from exc
    if not isinstance(parsed, dict):
        raise ValueError(f"{label} must be a JSON object ({path})")
    return parsed, raw


def parse_cargo_audit_report(path: pathlib.Path, label: str) -> dict[str, Any]:
    data, _ = parse_json_file(path, f"cargo-audit report ({label})")
    vulns = data.get("vulnerabilities", {})
    vuln_list = vulns.get("list", []) if isinstance(vulns, dict) else []
    vuln_count = vulns.get("count", len(vuln_list)) if isinstance(vulns, dict) else len(vuln_list)

    warnings_raw = data.get("warnings", {})
    warnings: list[dict[str, Any]] = []
    if isinstance(warnings_raw, dict):
        for kind, entries in warnings_raw.items():
            if isinstance(entries, list):
                for entry in entries:
                    if isinstance(entry, dict):
                        advisory = entry.get("advisory") or {}
                        pkg = entry.get("package") or {}
                        warnings.append(
                            {
                                "kind": kind,
                                "id": advisory.get("id", "unknown"),
                                "package": pkg.get("name", "unknown"),
                                "version": pkg.get("version", ""),
                            }
                        )

    dep_count = (data.get("lockfile") or {}).get("dependency-count", 0)
    return {
        "label": label,
        "dependencies": dep_count,
        "vulnerability_count": int(vuln_count),
        "vulnerabilities": [
            {
                "id": (item.get("advisory") or {}).get("id", "unknown"),
                "package": (item.get("package") or {}).get("name", "unknown"),
                "version": (item.get("package") or {}).get("version", ""),
                "title": (item.get("advisory") or {}).get("title", ""),
            }
            for item in vuln_list
            if isinstance(item, dict)
        ],
        "warnings": warnings,
    }


def parse_vex(path: pathlib.Path) -> tuple[dict[str, str], list[str]]:
    data, _ = parse_json_file(path, "CycloneDX VEX")
    errors: list[str] = []
    if data.get("bomFormat") != "CycloneDX" or data.get("specVersion") != "1.6":
        errors.append("VEX must be CycloneDX 1.6 JSON")
    states: dict[str, str] = {}
    for entry in data.get("vulnerabilities") or []:
        if not isinstance(entry, dict) or not entry.get("id"):
            errors.append("VEX contains an entry without an id")
            continue
        state = (entry.get("analysis") or {}).get("state")
        if not state:
            errors.append(f"VEX entry {entry['id']} has no analysis state")
            continue
        states[str(entry["id"])] = str(state)
    return states, errors


def validate_evidence(
    report_path: pathlib.Path,
    sbom_path: pathlib.Path | None,
    cargo_audit_specs: list[tuple[str, pathlib.Path]],
    *,
    strict: bool = False,
    required: list[str] | None = None,
    vex_path: pathlib.Path | None = None,
) -> tuple[list[str], dict[str, Any]]:
    errors: list[str] = []
    vex: dict[str, str] | None = None
    if vex_path is not None:
        vex, vex_errors = parse_vex(vex_path)
        errors.extend(vex_errors)

    report, _ = parse_json_file(report_path, "CRA report")
    findings = report.get("findings")
    if not isinstance(findings, list) or not findings:
        errors.append("CRA report contains no findings")
        findings = []

    reported_sbom_sha = report.get("sbom_sha384")
    sbom_info: dict[str, Any] = {
        "present": False,
        "component_count": 0,
        "sha384": None,
        "spec_version": None,
    }

    if sbom_path is not None:
        sbom, sbom_raw = parse_json_file(sbom_path, "CycloneDX SBOM")
        actual_sha = sha384_hex(sbom_raw)
        sbom_info["present"] = True
        sbom_info["sha384"] = actual_sha
        sbom_info["spec_version"] = sbom.get("specVersion")

        if sbom.get("bomFormat") != "CycloneDX":
            errors.append(f"SBOM bomFormat must be 'CycloneDX', got {sbom.get('bomFormat')!r}")
        if sbom.get("specVersion") != "1.6":
            errors.append(f"SBOM specVersion must be '1.6', got {sbom.get('specVersion')!r}")

        components = sbom.get("components")
        if not isinstance(components, list) or not components:
            errors.append("SBOM must contain a non-empty 'components' array")
        else:
            sbom_info["component_count"] = len(components)

        if reported_sbom_sha != actual_sha:
            errors.append(
                f"SBOM SHA-384 mismatch: report has {reported_sbom_sha!r}, actual is {actual_sha!r}"
            )
    elif reported_sbom_sha is not None:
        errors.append("CRA report specifies sbom_sha384 but --sbom was not provided")

    failed_ids: list[str] = []
    missing_ids: list[str] = []
    for finding in findings:
        if not isinstance(finding, dict):
            errors.append("CRA report contains a non-object finding entry")
            continue
        status = finding.get("status")
        fid = str(finding.get("id", "unknown"))
        if status == "failed":
            failed_ids.append(fid)
        elif status == "missing":
            missing_ids.append(fid)

    if failed_ids:
        errors.append(f"CRA report has failed findings: {', '.join(failed_ids)}")
    if strict and missing_ids:
        errors.append(f"CRA report has missing findings in strict mode: {', '.join(missing_ids)}")
    present_ids = {
        str(f.get("id")) for f in findings if isinstance(f, dict) and f.get("status") in ("present", "verified")
    }
    absent = [fid for fid in required or [] if fid not in present_ids]
    if absent:
        errors.append(f"CRA report lacks required findings: {', '.join(absent)}")

    audits: list[dict[str, Any]] = []
    for label, audit_path in cargo_audit_specs:
        parsed_audit = parse_cargo_audit_report(audit_path, label)
        audits.append(parsed_audit)
        if parsed_audit["vulnerability_count"] > 0:
            ids = ", ".join(v["id"] for v in parsed_audit["vulnerabilities"])
            errors.append(
                f"cargo-audit ({label}) found {parsed_audit['vulnerability_count']} vulnerability(ies): {ids}"
            )

    summary_data = {
        "report": report,
        "sbom": sbom_info,
        "audits": audits,
        "failed_ids": failed_ids,
        "missing_ids": missing_ids,
        "strict": strict,
        "vex": vex,
    }
    return errors, summary_data


def render_markdown(summary_data: dict[str, Any], errors: list[str]) -> str:
    report = summary_data["report"]
    sbom = summary_data["sbom"]
    audits = summary_data["audits"]

    lines: list[str] = []
    lines.append("## Repose CRA Readiness & Supply-Chain Summary")
    lines.append("")
    if errors:
        lines.append(f"**Status:** FAILED ({len(errors)} blocking issue(s))")
    else:
        lines.append("**Status:** PASSED (0 vulnerabilities, 0 failed CRA checks)")
    lines.append("")

    if sbom["present"]:
        lines.append(
            f"- **CycloneDX SBOM:** v{sbom['spec_version']}, "
            f"`{sbom['component_count']}` locked packages, "
            f"`sha384:{sbom['sha384'][:24]}...` (matched `report.json`)"
        )
    if audits:
        for audit in audits:
            warn_count = len(audit["warnings"])
            lines.append(
                f"- **cargo-audit ({audit['label']}):** "
                f"`{audit['dependencies']}` crates scanned, "
                f"`{audit['vulnerability_count']}` vulnerabilities, "
                f"`{warn_count}` informational warning(s)"
            )
    lines.append("")

    vex = summary_data.get("vex")
    warnings = [w for audit in audits for w in audit["warnings"]]
    if vex is not None and warnings:
        lines.append("| Advisory | Package | Kind | VEX state |")
        lines.append("|---|---|---|---|")
        for w in warnings:
            state = vex.get(w["id"], "unanalysed")
            lines.append(f"| `{w['id']}` | `{w['package']} {w['version']}` | {w['kind']} | {state} |")
        lines.append("")

    findings = report.get("findings", [])
    if findings:
        lines.append("| Status | Finding | Evidence | Detail |")
        lines.append("|---|---|---|---|")
        for f in findings:
            status = STATUS_ICONS.get(str(f.get("status", "")), str(f.get("status", "")))
            fid = str(f.get("id", "")).replace("|", "\\|")
            ev = str(f.get("evidence", "")).replace("|", "\\|")
            detail = str(f.get("detail", "")).replace("|", "\\|")
            lines.append(f"| {status} | `{fid}` | `{ev}` | {detail} |")
        lines.append("")

    if errors:
        lines.append("### Blocking Issues")
        lines.append("")
        for err in errors:
            lines.append(f"- {err}")
        lines.append("")

    scope = report.get("scope")
    if scope:
        lines.append(f"> {scope}")
        lines.append("")

    return "\n".join(lines)


def parse_audit_spec(raw: str) -> tuple[str, pathlib.Path]:
    if "=" in raw:
        label, path_str = raw.split("=", 1)
        return label.strip(), pathlib.Path(path_str.strip())
    path = pathlib.Path(raw)
    return path.stem, path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", required=True, type=pathlib.Path, help="Path to CRA report.json")
    parser.add_argument("--sbom", type=pathlib.Path, default=None, help="Path to CycloneDX sbom.cdx.json")
    parser.add_argument(
        "--cargo-audit",
        action="append",
        default=[],
        help="Optional label=path to a `cargo audit --json` report (repeatable)",
    )
    parser.add_argument("--strict", action="store_true", help="Fail if any CRA finding is missing")
    parser.add_argument(
        "--require",
        action="append",
        default=[],
        help="Finding ID that must be `present` or `verified` (repeatable)",
    )
    parser.add_argument("--vex", type=pathlib.Path, default=None, help="Path to CycloneDX 1.6 VEX JSON")
    parser.add_argument(
        "--summary-out",
        type=pathlib.Path,
        default=None,
        help="Append Markdown summary to this file (e.g. $GITHUB_STEP_SUMMARY)",
    )
    args = parser.parse_args(argv)

    specs = [parse_audit_spec(item) for item in args.cargo_audit]
    try:
        errors, summary_data = validate_evidence(
            args.report,
            args.sbom,
            specs,
            strict=args.strict,
            required=args.require,
            vex_path=args.vex,
        )
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    markdown = render_markdown(summary_data, errors)
    print(markdown)
    if args.summary_out is not None:
        args.summary_out.parent.mkdir(parents=True, exist_ok=True)
        with args.summary_out.open("a", encoding="utf-8") as fh:
            fh.write(markdown)
            if not markdown.endswith("\n"):
                fh.write("\n")

    if errors:
        for err in errors:
            print(f"error: {err}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
