import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile
import tempfile
import unittest
from unittest.mock import patch

import monitor_releases as monitor


class ReleaseMonitorTests(unittest.TestCase):
    @patch("monitor_releases.subprocess.check_output")
    def test_paginated_release_selection(self, command):
        def release(tag):
            return dict(tag_name=tag, draft=False, prerelease=False)

        command.return_value = json.dumps([
            [release("v0.11.0"), dict(release("v0.12.0"), draft=True)],
            [release("v0.10.0"), release("v0.9.9")],
        ])
        self.assertEqual(monitor.release_tags(), ["v0.10.0", "v0.11.0"])
        command.return_value = "[[]]"
        with self.assertRaises(ValueError):
            monitor.release_tags()

    @patch("monitor_releases.fetch")
    def test_registry_integrity(self, fetch):
        buf = io.BytesIO()
        with tarfile.open(fileobj=buf, mode="w:gz") as archive:
            member = tarfile.TarInfo("repose-cli-1.0.0/Cargo.lock")
            member.size = 4
            archive.addfile(member, io.BytesIO(b"lock"))
        fetch.return_value = buf.getvalue()
        digest = hashlib.sha256(buf.getvalue()).hexdigest()
        self.assertEqual(monitor.cli_lock("1.0.0", digest), b"lock")
        with self.assertRaises(ValueError):
            monitor.cli_lock("1.0.0", "wrong")

    @patch("monitor_releases.release_tags", return_value=["v0.11.0"])
    @patch("monitor_releases.subprocess.run")
    def test_verification_failure_stops_upload(self, run, tags):
        run.side_effect = [None, subprocess.CalledProcessError(1, "gh")]
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(subprocess.CalledProcessError):
                next(monitor.snapshots(Path(tmp)))
        self.assertIn("refs/tags/v0.11.0", run.call_args.args[0])
        self.assertTrue(run.call_args.kwargs["check"])

    @patch("monitor_releases.subprocess.run")
    def test_findings_and_inconsistent_scan(self, run):
        entry = dict(package=dict(name="test", version="1.0.0"),
                     advisory=dict(id="RUSTSEC-2000-0001", title="Example"))
        report = {"database": {"last-commit": "rev"}, "lockfile": {"dependency-count": 1},
                  "vulnerabilities": dict(found=True, count=1, list=[entry]),
                  "warnings": {"unmaintained": [entry]}}
        run.return_value = subprocess.CompletedProcess([], 1, json.dumps(report))
        result = monitor.audit(Path("test.lock"))
        results = monitor.sarif({"a": result, "b": result})["runs"][0]["results"]
        self.assertEqual([r["level"] for r in results], ["error", "warning"] * 2)
        self.assertNotEqual(results[0]["partialFingerprints"], results[2]["partialFingerprints"])
        run.return_value.returncode = 0
        with self.assertRaises(ValueError):
            monitor.audit(Path("test.lock"))
