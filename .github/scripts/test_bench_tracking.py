#!/usr/bin/env python3
"""Tests for bench_history, bench_stats, and bench_report.

Run: python3 -m unittest discover -s .github/scripts -v
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import bench_history  # noqa: E402
import bench_report  # noqa: E402
import bench_stats  # noqa: E402


def _make_snapshot(
    *,
    version: str,
    commit: str,
    generated_at: str,
    systems: list[dict],
) -> dict:
    return {
        "schema": 1,
        "version": version,
        "commit": commit,
        "generated_at": generated_at,
        "systems": systems,
    }


def _make_system(
    label: str,
    cpu: str,
    results: list[tuple[str, str, float]],
    *,
    commit: str = "aaaa1111bbbb2222",
    version: str = "0.8.2",
    generated_at: str = "2026-11-05T21:51:20Z",
) -> dict:
    return {
        "schema": 1,
        "label": label,
        "runner": "test-runner",
        "os": "TestOS",
        "arch": "arm64",
        "cpu": cpu,
        "rustc": "rustc 1.99.0",
        "commit": commit,
        "version": version,
        "generated_at": generated_at,
        "results": [
            {
                "group": g,
                "name": n,
                "fastest_ns": m * 0.95,
                "slowest_ns": m * 1.15,
                "median_ns": m,
                "mean_ns": m * 1.01,
                "samples": 100,
                "iters": 100,
            }
            for g, n, m in results
        ],
    }


class BenchHistoryTest(unittest.TestCase):
    def test_append_archive_dedup_and_sort(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            runs_dir = tmp_path / "runs"
            history = bench_history.load_history(tmp_path / "history.json")

            snap_late = _make_snapshot(
                version="0.10.0",
                commit="2222222222222222222222222222222222222222",
                generated_at="2026-11-30T19:16:58Z",
                systems=[
                    _make_system(
                        "macos-arm64",
                        "Apple M1 (Virtual)",
                        [
                            ("kinematics", "forward_kinematics", 300.0),
                            ("planning", "plan / AStar", 10_000_000.0),
                            ("safety", "safety_shield_clear", 1_500.0),
                        ],
                    )
                ],
            )
            snap_early = _make_snapshot(
                version="0.8.2",
                commit="1111111111111111111111111111111111111111",
                generated_at="2026-11-05T21:51:20Z",
                systems=[
                    _make_system(
                        "macos-arm64",
                        "Apple M1 (Virtual)",
                        [
                            ("kinematics", "forward_kinematics", 900.0),
                            ("planning", "plan / AStar", 20_000_000.0),
                        ],
                    )
                ],
            )

            # Append out of order; history must sort chronologically.
            bench_history.append_snapshot(
                history,
                snap_late,
                runs_dir=runs_dir,
                commit_date="2026-11-30T18:00:00Z",
                commit_subject="perf: optimize planning",
                tag="v0.10.0",
                trigger="push",
            )
            bench_history.append_snapshot(
                history,
                snap_early,
                runs_dir=runs_dir,
                commit_date="2026-11-05T21:00:00Z",
                commit_subject="ci: initial baseline",
                trigger="schedule",
            )
            # Re-appending the same run updates in place rather than duplicating.
            bench_history.append_snapshot(
                history,
                snap_late,
                runs_dir=runs_dir,
                commit_date="2026-11-30T18:00:00Z",
            )

            self.assertEqual(len(history["runs"]), 2)
            self.assertEqual(history["runs"][0]["version"], "0.8.2")
            self.assertEqual(history["runs"][1]["version"], "0.10.0")
            # Metadata preserved on update when omitted in second append.
            self.assertEqual(history["runs"][1]["tag"], "v0.10.0")
            self.assertEqual(history["runs"][1]["commit_subject"], "perf: optimize planning")
            self.assertEqual(history["runs"][1]["trigger"], "push")
            # Benchmark IDs use unambiguous `::` separator even with ` / ` in name.
            meds = history["runs"][1]["systems"]["macos-arm64"]["medians_ns"]
            self.assertIn("planning::plan / AStar", meds)
            self.assertEqual(meds["planning::plan / AStar"], 10_000_000.0)
            # Raw snapshots archived.
            self.assertTrue((runs_dir / f"{history['runs'][0]['id']}.json").exists())
            self.assertTrue((runs_dir / f"{history['runs'][1]['id']}.json").exists())

    def test_backfill_from_branch_enriches_git_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            code_repo = tmp_path / "code"
            data_repo = tmp_path / "data"
            code_repo.mkdir()
            data_repo.mkdir()

            def git(repo: Path, *args: str) -> str:
                return subprocess.check_output(
                    ["git", *args], cwd=str(repo), stderr=subprocess.DEVNULL
                ).decode().strip()

            # Initialize a fake code repo with 2 commits and a release tag.
            git(code_repo, "init", "-b", "master")
            git(code_repo, "config", "user.name", "Test")
            git(code_repo, "config", "user.email", "test@example.com")
            (code_repo / "file.txt").write_text("v1\n", encoding="utf-8")
            git(code_repo, "add", "file.txt")
            git(code_repo, "commit", "-m", "feat: baseline commit")
            sha1 = git(code_repo, "rev-parse", "HEAD")

            (code_repo / "file.txt").write_text("v2\n", encoding="utf-8")
            git(code_repo, "add", "file.txt")
            git(code_repo, "commit", "-m", "perf: 5x faster trajectory")
            git(code_repo, "tag", "v0.10.0")
            sha2 = git(code_repo, "rev-parse", "HEAD")

            # Initialize a fake benchmark-data branch with 2 historical snapshots.
            git(data_repo, "init", "-b", "benchmark-data")
            git(data_repo, "config", "user.name", "Bot")
            git(data_repo, "config", "user.email", "bot@example.com")
            snap1 = _make_snapshot(
                version="0.8.2",
                commit=sha1,
                generated_at="2026-11-05T10:00:00Z",
                systems=[_make_system("macos-arm64", "Apple M1", [("trajectory", "SCurve", 500_000.0)])],
            )
            (data_repo / "benchmarks.json").write_text(json.dumps(snap1), encoding="utf-8")
            git(data_repo, "add", "benchmarks.json")
            git(data_repo, "commit", "-m", f"benchmarks: {sha1}")

            snap2 = _make_snapshot(
                version="0.10.0",
                commit=sha2,
                generated_at="2026-11-30T10:00:00Z",
                systems=[_make_system("macos-arm64", "Apple M1", [("trajectory", "SCurve", 100_000.0)])],
            )
            (data_repo / "benchmarks.json").write_text(json.dumps(snap2), encoding="utf-8")
            git(data_repo, "add", "benchmarks.json")
            git(data_repo, "commit", "-m", f"benchmarks: {sha2}")

            history = bench_history.load_history(tmp_path / "history.json")
            imported = bench_history.backfill_from_branch(
                history,
                branch="benchmark-data",
                branch_repo=data_repo,
                repo_dir=code_repo,
                runs_dir=tmp_path / "runs",
            )
            self.assertEqual(imported, 2)
            self.assertEqual(len(history["runs"]), 2)
            self.assertEqual(history["runs"][0]["commit_subject"], "feat: baseline commit")
            self.assertIsNone(history["runs"][0]["tag"])
            self.assertEqual(history["runs"][1]["commit_subject"], "perf: 5x faster trajectory")
            self.assertEqual(history["runs"][1]["tag"], "v0.10.0")

            # Second backfill is idempotent (0 newly imported).
            imported_again = bench_history.backfill_from_branch(
                history,
                branch="benchmark-data",
                branch_repo=data_repo,
                repo_dir=code_repo,
                runs_dir=tmp_path / "runs",
            )
            self.assertEqual(imported_again, 0)
            self.assertEqual(len(history["runs"]), 2)


class BenchStatsAndReportTest(unittest.TestCase):
    def _sample_history(self) -> dict:
        history = bench_history.load_history(Path("/nonexistent/history.json"))
        snap1 = _make_snapshot(
            version="0.8.2",
            commit="1111111111111111111111111111111111111111",
            generated_at="2026-11-05T21:51:20Z",
            systems=[
                _make_system(
                    "linux-x64",
                    "AMD EPYC 9V45",
                    [("kinematics", "fk", 400.0), ("trajectory", "SCurve", 400_000.0)],
                ),
                _make_system(
                    "macos-arm64",
                    "Apple M1 (Virtual)",
                    [("kinematics", "fk", 600.0), ("trajectory", "SCurve", 400_000.0)],
                ),
            ],
        )
        snap2 = _make_snapshot(
            version="0.10.0",
            commit="2222222222222222222222222222222222222222",
            generated_at="2026-11-30T19:16:58Z",
            systems=[
                _make_system(
                    "linux-x64",
                    "AMD EPYC 7763",  # CPU swap!
                    [("kinematics", "fk", 500.0), ("trajectory", "SCurve", 100_000.0)],
                ),
                _make_system(
                    "macos-arm64",
                    "Apple M1 (Virtual)",  # Stable CPU!
                    [
                        ("kinematics", "fk", 300.0),  # 2.0x faster
                        ("trajectory", "SCurve", 50_000.0),  # 8.0x faster
                        ("safety", "shield", 1_800.0),  # new
                    ],
                ),
            ],
        )
        bench_history.append_snapshot(
            history,
            snap1,
            commit_date="2026-11-05T21:00:00Z",
            commit_subject="baseline",
        )
        bench_history.append_snapshot(
            history,
            snap2,
            commit_date="2026-11-30T19:00:00Z",
            commit_subject="perf: </script> safe subject",
            tag="v0.10.0",
        )
        return history

    def test_select_default_prefers_stable_cpu(self):
        history = self._sample_history()
        self.assertEqual(bench_stats.select_default_system(history), "macos-arm64")
        changes = bench_stats.system_cpu_changes(history["runs"], "linux-x64")
        self.assertEqual(len(changes), 1)
        self.assertEqual(changes[0]["from_cpu"], "AMD EPYC 9V45")
        self.assertEqual(changes[0]["to_cpu"], "AMD EPYC 7763")
        self.assertEqual(bench_stats.system_cpu_changes(history["runs"], "macos-arm64"), [])

    def test_compare_runs_math(self):
        history = self._sample_history()
        cmp_res = bench_stats.compare_runs(
            history["runs"][0], history["runs"][1], "macos-arm64"
        )
        # Geomean of 2.0x and 8.0x = sqrt(16) = 4.0x
        self.assertAlmostEqual(cmp_res["geomean_speedup"], 4.0, places=6)
        self.assertEqual(cmp_res["shared_count"], 2)
        self.assertEqual(cmp_res["from_count"], 2)
        self.assertEqual(cmp_res["to_count"], 3)
        self.assertFalse(cmp_res["cpu_changed"])
        self.assertEqual(cmp_res["rt_budget"]["under_1ms"], 3)
        self.assertEqual(cmp_res["rt_budget"]["under_1us"], 1)
        statuses = {r["name"]: r["status"] for r in cmp_res["rows"]}
        self.assertEqual(statuses, {"fk": "faster", "SCurve": "faster", "shield": "new"})

    def test_markdown_csv_and_html_xss_escape(self):
        history = self._sample_history()
        md = bench_stats.render_markdown_summary(history, system_label="macos-arm64")
        self.assertIn("4.00x", md)
        self.assertIn("8.00x", md)
        self.assertIn("`macos-arm64`", md)

        csv_text = bench_stats.render_csv(history, system_label="macos-arm64")
        self.assertIn("speedup_vs_first", csv_text.splitlines()[0])
        self.assertIn("8.0", csv_text)

        html = bench_report.render_html_report(history)
        self.assertNotIn("perf: </script>", html)
        self.assertIn(r"perf: <\/script> safe subject", html)
        self.assertIn("Repose Performance Trajectory", html)

    def test_single_run_and_empty_history_do_not_crash(self):
        empty = bench_history.load_history(Path("/nonexistent/empty.json"))
        self.assertIn("No benchmark runs", bench_stats.render_markdown_summary(empty))
        self.assertIn("Repose Performance Trajectory", bench_report.render_html_report(empty))

        single = self._sample_history()
        single["runs"] = single["runs"][:1]
        md = bench_stats.render_markdown_summary(single, system_label="macos-arm64")
        self.assertIn("1** recorded run", md)
        html = bench_report.render_html_report(single)
        self.assertIn("macos-arm64", html)


if __name__ == "__main__":
    unittest.main()
