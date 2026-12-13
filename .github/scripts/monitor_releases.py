"""Rescan published dependency snapshots without building historical code."""

import hashlib
import io
import json
from pathlib import Path
import re
import subprocess
import tarfile
import tempfile
from urllib.request import urlopen

REPO = "ReposeRobotics/repose"
BASELINE = Path("compliance/cra/v0.10.0.lock")
VERSION = re.compile(r"v(\d+)\.(\d+)\.(\d+)")
LIMIT = 16 * 1024 * 1024


def fetch(url):
    with urlopen(url, timeout=45) as response:
        data = response.read(LIMIT + 1)
    if not data or len(data) > LIMIT:
        raise ValueError("Invalid registry response size")
    return data


def cli_lock(version, checksum):
    name = f"repose-cli-{version}"
    data = fetch(f"https://static.crates.io/crates/repose-cli/{name}.crate")
    if hashlib.sha256(data).hexdigest() != checksum:
        raise ValueError(f"Registry checksum mismatch for {name}")
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as archive:
        member = archive.getmember(f"{name}/Cargo.lock")
        if not member.isfile() or not 0 < member.size <= LIMIT:
            raise ValueError(f"Invalid lockfile for {name}")
        return archive.extractfile(member).read()


def release_tags():
    pages = json.loads(subprocess.check_output([
        "gh", "api", "--paginate", "--slurp", f"repos/{REPO}/releases?per_page=100"
    ]))
    tags = set()
    for page in pages:
        for release in page:
            if release["draft"] or release["prerelease"]:
                continue
            tag = release["tag_name"]
            match = VERSION.fullmatch(tag)
            if not match:
                raise ValueError(f"Unclassified stable release {tag!r}")
            if tuple(map(int, match.groups())) >= (0, 10, 0):
                tags.add(tag)
    if "v0.10.0" not in tags:
        raise ValueError("Missing baseline release")
    return sorted(tags)


def snapshots(directory):
    for tag in release_tags():
        if tag == "v0.10.0":
            yield f"{tag} reconstructed", BASELINE
            continue
        dest = directory / tag
        dest.mkdir()
        for name in ("workspace.lock", "repose-cli.lock"):
            path = dest / name
            subprocess.run(["gh", "release", "download", tag, "--repo", REPO,
                            "--pattern", name, "--dir", dest], check=True)
            subprocess.run(["gh", "attestation", "verify", path, "--repo", REPO,
                            "--source-ref", f"refs/tags/{tag}", "--signer-workflow",
                            f"{REPO}/.github/workflows/release.yml"], check=True)
            yield f"{tag} {name}", path

    versions = set()
    for line in fetch("https://index.crates.io/re/po/repose-cli").splitlines():
        entry = json.loads(line)
        version = entry["vers"]
        if not VERSION.fullmatch("v" + version):
            if "-" in version:
                continue
            raise ValueError("Invalid CLI version")
        versions.add(version)
        path = directory / f"cli-{version}.lock"
        path.write_bytes(cli_lock(version, entry["cksum"]))
        yield f"repose-cli {version}", path
    if not {"0.1.0", "0.1.1", "0.2.0"} <= versions:
        raise ValueError("Incomplete CLI registry index")


def audit(path):
    proc = subprocess.run(["cargo", "audit", "--json", "--file", path],
                          capture_output=True, timeout=180)
    if proc.returncode not in (0, 1):
        raise RuntimeError(f"cargo audit failed for {path.name} ({proc.returncode})")
    report = json.loads(proc.stdout)
    vulns = report["vulnerabilities"]
    entries = vulns["list"]
    if (not report["database"]["last-commit"] or not report["lockfile"]["dependency-count"]
            or len(entries) != vulns["count"] or bool(entries) != vulns["found"]
            or bool(entries) != bool(proc.returncode)):
        raise ValueError(f"Inconsistent audit for {path.name}")
    return report


def sarif(reports):
    results = []
    for label, report in reports.items():
        groups = [("error", report["vulnerabilities"]["list"])]
        groups.extend(("warning", items) for items in report["warnings"].values())
        for level, items in groups:
            for item in items:
                pkg = item["package"]
                advisory = item["advisory"]["id"]
                identity = f"{label} {pkg['name']} {pkg['version']} {advisory}"
                results.append({
                    "ruleId": advisory, "level": level,
                    "message": {"text": f"{identity} — {item['advisory']['title']}"},
                    "partialFingerprints": {
                        "primaryLocationLineHash": hashlib.sha256(identity.encode()).hexdigest()
                    },
                    "locations": [{"physicalLocation": {
                        "artifactLocation": {"uri": "compliance/cra/support.md"},
                        "region": {"startLine": 1}
                    }}],
                })
    rules = [{"id": key, "helpUri": f"https://rustsec.org/advisories/{key}.html"}
             for key in sorted({item["ruleId"] for item in results})]
    return {"version": "2.1.0", "runs": [{
        "tool": {"driver": {"name": "Repose release monitor", "rules": rules}},
        "results": results
    }]}


def main():
    reports = {}
    with tempfile.TemporaryDirectory() as tmp:
        for label, path in snapshots(Path(tmp)):
            reports[label] = audit(path)
            print(label, hashlib.sha256(path.read_bytes()).hexdigest(),
                  reports[label]["database"]["last-commit"])
    output = sarif(reports)
    Path("target").mkdir(exist_ok=True)
    Path("target/releases.sarif").write_text(json.dumps(output))
    print("Snapshots scanned", len(reports))


if __name__ == "__main__":
    main()
