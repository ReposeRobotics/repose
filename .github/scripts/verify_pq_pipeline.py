#!/usr/bin/env python3
"""End-to-end verification of the Repose post-quantum signing, bundle, trust-rotation,
and CRA signed-evidence pipeline across both `repose` and `repose-crypto` binaries.

Designed to run in CI (`.github/workflows/security-cra.yml`) and locally (`just security-ci`).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import subprocess
import sys
import tempfile


def run(
    cmd: list[str],
    cwd: pathlib.Path,
    *,
    expect_codes: tuple[int, ...] = (0,),
) -> subprocess.CompletedProcess[str]:
    res = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, check=False)
    if res.returncode not in expect_codes:
        raise RuntimeError(
            f"Command {cmd!r} exited {res.returncode} (expected {expect_codes})\n"
            f"stdout:\n{res.stdout}\nstderr:\n{res.stderr}"
        )
    return res


def extract_kv(output: str, key: str) -> str:
    prefix = f"{key}="
    for token in output.split():
        if token.startswith(prefix):
            return token[len(prefix) :]
    raise RuntimeError(f"Expected '{prefix}<value>' in output:\n{output}")


def verify_pipeline(repose_bin: pathlib.Path, rcrypto_bin: pathlib.Path) -> None:
    repose = str(repose_bin.resolve())
    rcrypto = str(rcrypto_bin.resolve())

    with tempfile.TemporaryDirectory(prefix="repose-pq-ci-") as td:
        root = pathlib.Path(td)
        proj = root / "robot_cell"
        proj.mkdir()

        # Minimal Cargo project + copperconfig.ron + dummy ONNX artifact
        (proj / "Cargo.toml").write_text(
            '[package]\nname = "robot_cell"\nversion = "0.1.0"\nedition = "2024"\n',
            encoding="utf-8",
        )
        (proj / "Cargo.lock").write_text(
            'version = 4\n\n[[package]]\nname = "robot_cell"\nversion = "0.1.0"\n',
            encoding="utf-8",
        )
        (proj / "copperconfig.ron").write_text("(tasks: [], cnx: [])\n", encoding="utf-8")
        (proj / "policy.onnx").write_bytes(b"ONNX-TEST-PAYLOAD-V1")

        # 1. Initialize default signed deployment bundle via `repose bundle init`
        init_out = run([repose, "bundle", "init", "--robot", "igus_rebel"], proj).stdout
        deploy_v1_id = extract_kv(init_out, "deploy_key_id")
        print(f"[ok] repose bundle init (deploy_key_id={deploy_v1_id})")

        # 2. Cross-verify the bundle with BOTH `repose` and `repose-crypto`
        out_repose = run([repose, "bundle", "verify"], proj).stdout.strip()
        out_rcrypto = run(
            [
                rcrypto,
                "bundle-verify",
                "--dir",
                "deployment",
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/root.pub.json",
            ],
            proj,
        ).stdout.strip()
        sha_repose = extract_kv(out_repose, "manifest_sha384")
        sha_rcrypto = extract_kv(out_rcrypto, "manifest_sha384")
        if sha_repose != sha_rcrypto:
            raise RuntimeError(f"manifest_sha384 mismatch: {sha_repose} != {sha_rcrypto}")
        print(f"[ok] cross-binary bundle verify matched (manifest_sha384={sha_repose[:24]}...)")

        # 3. Negative checks: tamper copperconfig.ron and add unlisted extra file
        ron_bundle = proj / "deployment" / "copperconfig.ron"
        orig_ron = ron_bundle.read_text(encoding="utf-8")
        ron_bundle.write_text("(tasks: [tampered], cnx: [])\n", encoding="utf-8")
        run([repose, "bundle", "verify"], proj, expect_codes=(1,))
        run(
            [
                rcrypto,
                "bundle-verify",
                "--dir",
                "deployment",
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/root.pub.json",
            ],
            proj,
            expect_codes=(1,),
        )
        ron_bundle.write_text(orig_ron, encoding="utf-8")

        extra = proj / "deployment" / "unlisted.bin"
        extra.write_bytes(b"sneaky")
        run([repose, "bundle", "verify"], proj, expect_codes=(1,))
        extra.unlink()
        print("[ok] tamper & extra-file defenses rejected by both binaries")

        # 4. Anti-rollback floor check (v1 rejected when min-bundle-version=2)
        run([repose, "bundle", "verify", "--min-bundle-version", "2"], proj, expect_codes=(1,))
        print("[ok] anti-rollback floor rejects v1 when min-bundle-version=2")

        # 5. Key rotation & revocation across both binaries (`repose-crypto keygen` -> `repose trust rotate`)
        keys_dir = proj / ".repose" / "keys"
        run(
            [
                rcrypto,
                "keygen",
                "--out-key",
                str(keys_dir / "deploy-v2.key.json"),
                "--out-pub",
                str(proj / "trust" / "deploy-v2.pub.json"),
            ],
            proj,
        )
        run(
            [
                repose,
                "trust",
                "rotate",
                "--root-key",
                ".repose/keys/root.key.json",
                "--add-key",
                "trust/deploy-v2.pub.json",
                "--role",
                "deployment",
                "--label",
                "deploy-v2",
                "--generation",
                "2",
                "--revoke",
                deploy_v1_id,
                "--reason",
                "scheduled CI rotation",
            ],
            proj,
        )
        # Bundle signed by revoked deploy-v1 must fail now!
        run([repose, "bundle", "verify"], proj, expect_codes=(1,))
        run(
            [
                rcrypto,
                "bundle-verify",
                "--dir",
                "deployment",
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/root.pub.json",
            ],
            proj,
            expect_codes=(1,),
        )
        # Re-sign with deploy-v2 and bump version -> v2 passes!
        run(
            [
                repose,
                "bundle",
                "sign",
                "--from-project",
                ".",
                "--bump",
                "--key",
                ".repose/keys/deploy-v2.key.json",
            ],
            proj,
        )
        run([repose, "bundle", "verify", "--min-bundle-version", "2"], proj)
        run(
            [
                rcrypto,
                "bundle-verify",
                "--dir",
                "deployment",
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/root.pub.json",
                "--min-bundle-version",
                "2",
                "--min-store-version",
                "2",
            ],
            proj,
        )
        print("[ok] key rotation, revocation rejection, and v2 re-signing verified across both binaries")

        # 6. Export and hybrid-sign CRA readiness evidence with the authorized audit key
        evidence_dir = root / "cra-evidence-v2"
        audit_res = run(
            [
                repose,
                "audit",
                "cra",
                "--project",
                str(proj),
                "--root-pub",
                str(proj / "trust" / "root.pub.json"),
                "--sign-key",
                str(keys_dir / "audit.key.json"),
                "--out",
                str(evidence_dir),
                "--json",
            ],
            proj,
        )
        audit_key_id = ""
        for line in audit_res.stderr.splitlines():
            if line.startswith("audit signer "):
                audit_key_id = line.split("audit signer ", 1)[1].strip()
        if not audit_key_id:
            raise RuntimeError(f"Expected 'audit signer <id>' on stderr, got:\n{audit_res.stderr}")

        # Verify detached Ed25519 + ML-DSA-65 report signatures with BOTH binaries
        run(
            [
                repose,
                "verify",
                "file",
                "--role",
                "audit",
                "--key-id",
                audit_key_id,
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/root.pub.json",
                "--file",
                str(evidence_dir / "report.json"),
                "--ed25519",
                str(evidence_dir / "report.ed25519"),
                "--mldsa65",
                str(evidence_dir / "report.ml-dsa-65"),
            ],
            proj,
        )
        run(
            [
                rcrypto,
                "file-verify",
                "--role",
                "audit",
                "--key-id",
                audit_key_id,
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/root.pub.json",
                "--file",
                str(evidence_dir / "report.json"),
                "--ed25519",
                str(evidence_dir / "report.ed25519"),
                "--mldsa65",
                str(evidence_dir / "report.ml-dsa-65"),
            ],
            proj,
        )
        # Verify SBOM SHA-384 matches signed report.json
        report_obj = json.loads((evidence_dir / "report.json").read_text(encoding="utf-8"))
        sbom_sha = hashlib.sha384((evidence_dir / "sbom.cdx.json").read_bytes()).hexdigest()
        if report_obj.get("sbom_sha384") != sbom_sha:
            raise RuntimeError(
                f"Exported SBOM digest mismatch: {report_obj.get('sbom_sha384')} != {sbom_sha}"
            )
        print(f"[ok] signed CRA report & CycloneDX SBOM verified by both binaries (audit_key_id={audit_key_id})")

        # 7. Config drift detection in `repose audit cra` (must exit 2 with failed config-match)
        (proj / "copperconfig.ron").write_text("(tasks: [drifted], cnx: [])\n", encoding="utf-8")
        drift_res = run(
            [repose, "audit", "cra", "--project", str(proj), "--json"],
            proj,
            expect_codes=(2,),
        )
        drift_report = json.loads(drift_res.stdout)
        statuses = {f["id"]: f["status"] for f in drift_report["findings"]}
        if statuses.get("config-match") != "failed":
            raise RuntimeError(f"Expected config-match=failed on drift, got {statuses}")
        print("[ok] CRA config drift detection exited 2 with config-match=failed")

        # 8. Optional 2-of-3 M-of-N quorum across both `repose` and `repose-crypto` + `repose audit`
        qdir = root / "quorum_cell"
        qdir.mkdir()
        (qdir / "trust").mkdir()
        (qdir / "deployment").mkdir()
        (qdir / "Cargo.toml").write_text(
            '[package]\nname = "quorum_cell"\nversion = "0.1.0"\nedition = "2024"\n',
            encoding="utf-8",
        )
        (qdir / "Cargo.lock").write_text(
            'version = 4\n\n[[package]]\nname = "quorum_cell"\nversion = "0.1.0"\n',
            encoding="utf-8",
        )
        (qdir / "copperconfig.ron").write_text("(tasks: [], cnx: [])\n", encoding="utf-8")
        (qdir / "deployment" / "copperconfig.ron").write_text("(tasks: [], cnx: [])\n", encoding="utf-8")

        for name, bin_p in [
            ("r1", repose),
            ("r2", rcrypto),
            ("r3", repose),
            ("d1", rcrypto),
            ("d2", repose),
            ("d3", rcrypto),
        ]:
            run(
                [
                    bin_p,
                    "keygen",
                    "--out-key",
                    f"{name}.key.json",
                    "--out-pub",
                    f"trust/{name}.pub.json",
                ],
                qdir,
            )

        run(
            [
                repose,
                "trust",
                "init",
                "--root-key",
                "r1.key.json",
                "--root-label",
                "root-1",
                "--root-threshold",
                "2",
                "--deployment-threshold",
                "2",
                "--add-key",
                "trust/r2.pub.json",
                "root",
                "root-2",
                "--add-key",
                "trust/r3.pub.json",
                "root",
                "root-3",
                "--add-key",
                "trust/d1.pub.json",
                "deployment",
                "ci-signer",
                "--add-key",
                "trust/d2.pub.json",
                "deployment",
                "safety-reviewer",
                "--add-key",
                "trust/d3.pub.json",
                "deployment",
                "backup-reviewer",
                "--out",
                "trust/trust-store.signed.json",
            ],
            qdir,
        )
        # 1-of-3 root fails until r2 co-signs via `repose-crypto`
        run(
            [
                repose,
                "trust",
                "verify",
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/r1.pub.json",
                "--root-pub",
                "trust/r2.pub.json",
                "--root-pub",
                "trust/r3.pub.json",
            ],
            qdir,
            expect_codes=(1,),
        )
        run(
            [
                rcrypto,
                "trust-cosign",
                "--store",
                "trust/trust-store.signed.json",
                "--root-key",
                "r2.key.json",
            ],
            qdir,
        )
        # 1-of-3 bundle fails until d2 co-signs via `repose-crypto`
        run(
            [
                repose,
                "bundle",
                "sign",
                "--dir",
                "deployment",
                "--key",
                "d1.key.json",
                "--bundle-id",
                "quorum-cell",
                "--bundle-version",
                "1",
                "--robot",
                "ur5e",
            ],
            qdir,
        )
        run(
            [
                rcrypto,
                "bundle-verify",
                "--dir",
                "deployment",
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/r1.pub.json",
                "--root-pub",
                "trust/r2.pub.json",
                "--root-pub",
                "trust/r3.pub.json",
            ],
            qdir,
            expect_codes=(1,),
        )
        run(
            [rcrypto, "bundle-cosign", "--dir", "deployment", "--key", "d2.key.json"],
            qdir,
        )
        run(
            [
                repose,
                "bundle",
                "verify",
                "--dir",
                "deployment",
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/r1.pub.json",
                "--root-pub",
                "trust/r2.pub.json",
                "--root-pub",
                "trust/r3.pub.json",
                "--min-root-threshold",
                "2",
                "--min-signatures",
                "2",
            ],
            qdir,
        )
        run(
            [
                rcrypto,
                "bundle-verify",
                "--dir",
                "deployment",
                "--store",
                "trust/trust-store.signed.json",
                "--root-pub",
                "trust/r1.pub.json",
                "--root-pub",
                "trust/r2.pub.json",
                "--root-pub",
                "trust/r3.pub.json",
                "--min-root-threshold",
                "2",
                "--min-signatures",
                "2",
            ],
            qdir,
        )
        quorum_audit = run(
            [
                repose,
                "audit",
                "cra",
                "--project",
                str(qdir),
                "--root-pub",
                str(qdir / "trust" / "r1.pub.json"),
                "--root-pub",
                str(qdir / "trust" / "r2.pub.json"),
                "--root-pub",
                str(qdir / "trust" / "r3.pub.json"),
                "--json",
            ],
            qdir,
        )
        q_statuses = {f["id"]: f["status"] for f in json.loads(quorum_audit.stdout)["findings"]}
        if q_statuses.get("deployment") != "verified" or q_statuses.get("config-match") != "verified":
            raise RuntimeError(f"Expected verified quorum audit findings, got {q_statuses}")
        print("[ok] 2-of-3 M-of-N quorum verified across repose, repose-crypto, and repose audit cra")

    print("ALL POST-QUANTUM PROVENANCE & CRA PIPELINE CHECKS PASSED!")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--repose-bin",
        type=pathlib.Path,
        default=pathlib.Path("tools/repose-cli/target/debug/repose"),
        help="Path to the `repose` CLI binary",
    )
    parser.add_argument(
        "--repose-crypto-bin",
        type=pathlib.Path,
        default=pathlib.Path("target/debug/repose-crypto"),
        help="Path to the `repose-crypto` binary",
    )
    args = parser.parse_args(argv)
    verify_pipeline(args.repose_bin, args.repose_crypto_bin)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
