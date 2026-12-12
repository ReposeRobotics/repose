#!/usr/bin/env python3
"""Maintain an append-only benchmark history (`history.json` + `runs/*.json`).

Subcommands:
    append          Append a merged schema-1 benchmarks.json snapshot to history.json.
    backfill-branch Import every historical benchmarks.json commit from a git branch.
    record-local    Run (or ingest) Divan benchmarks on the local machine and append.
    backfill-refs   Run cargo bench across git refs in temporary worktrees on one machine.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from bench_to_json import parse_divan  # noqa: E402

HISTORY_SCHEMA = 1
DEFAULT_REPO = "ReposeRobotics/repose"


def benchmark_id(group: str, name: str) -> str:
    """Return an unambiguous canonical ID for a (group, name) benchmark row."""
    return f"{group}::{name}" if group else name


def make_run_id(generated_at: str, commit: str) -> str:
    """Build a filesystem-safe, chronologically sortable run identifier."""
    ts = re.sub(r"[^0-9A-Za-zT-]", "-", generated_at.strip())
    short_sha = (commit or "unknown")[:8]
    return f"{ts}_{short_sha}"


def _run_git(args: list[str], cwd: Path) -> str | None:
    try:
        out = subprocess.check_output(
            ["git", *args], cwd=str(cwd), stderr=subprocess.DEVNULL
        )
    except (subprocess.CalledProcessError, FileNotFoundError):
        return None
    return out.decode("utf-8", errors="replace").strip()


def resolve_git_metadata(repo_dir: Path | None, commit: str) -> dict[str, Any]:
    """Look up commit_date, commit_subject, and v* tag for a commit in repo_dir."""
    if not repo_dir or not commit:
        return {"commit_date": "", "commit_subject": "", "tag": None}
    date = _run_git(["show", "-s", "--format=%cI", commit], repo_dir) or ""
    subject = _run_git(["show", "-s", "--format=%s", commit], repo_dir) or ""
    tags_raw = _run_git(["tag", "--points-at", commit, "--sort=-v:refname"], repo_dir)
    tag = None
    if tags_raw:
        tags = [t.strip() for t in tags_raw.splitlines() if t.strip()]
        v_tags = [t for t in tags if t.startswith("v")]
        tag = v_tags[0] if v_tags else tags[0]
    return {"commit_date": date, "commit_subject": subject, "tag": tag}


def detect_local_system(label: str | None = None) -> dict[str, str]:
    """Detect local OS, arch, CPU brand, and rustc version for local runs."""
    sys_name = platform.system().lower()
    os_slug = {"darwin": "macos", "linux": "linux", "windows": "windows"}.get(
        sys_name, sys_name or "unknown"
    )
    machine = platform.machine().lower()
    arch_slug = {
        "x86_64": "x64",
        "amd64": "x64",
        "aarch64": "arm64",
        "arm64": "arm64",
    }.get(machine, machine or "unknown")

    cpu = ""
    if os_slug == "macos":
        cpu = _run_cmd(["sysctl", "-n", "machdep.cpu.brand_string"]) or ""
    elif os_slug == "linux":
        lscpu = _run_cmd(["lscpu"]) or ""
        for line in lscpu.splitlines():
            if line.lower().startswith("model name:"):
                cpu = line.split(":", 1)[1].strip()
                break
        if not cpu and Path("/proc/cpuinfo").exists():
            for line in Path("/proc/cpuinfo").read_text(
                encoding="utf-8", errors="replace"
            ).splitlines():
                if line.lower().startswith("model name"):
                    cpu = line.split(":", 1)[1].strip()
                    break
    elif os_slug == "windows":
        cpu = (
            _run_cmd(
                [
                    "powershell",
                    "-NoProfile",
                    "-Command",
                    "(Get-CimInstance Win32_Processor | Select-Object -First 1).Name",
                ]
            )
            or platform.processor()
        )
    if not cpu:
        cpu = platform.processor()

    rustc = (_run_cmd(["rustc", "-vV"]) or "").splitlines()
    rustc_line = rustc[0].strip() if rustc else ""
    uname = " ".join(platform.uname())

    return {
        "label": label or f"local-{os_slug}-{arch_slug}",
        "runner": "local",
        "os": uname,
        "arch": machine,
        "cpu": cpu.strip(),
        "rustc": rustc_line,
    }


def _run_cmd(cmd: list[str], cwd: Path | None = None) -> str | None:
    try:
        out = subprocess.check_output(
            cmd,
            cwd=str(cwd) if cwd else None,
            stderr=subprocess.DEVNULL,
        )
    except (subprocess.CalledProcessError, FileNotFoundError):
        return None
    return out.decode("utf-8", errors="replace").strip()


def read_workspace_version(repo_dir: Path) -> str:
    cargo_toml = repo_dir / "Cargo.toml"
    if not cargo_toml.exists():
        return "0.0.0"
    in_pkg = False
    for line in cargo_toml.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("["):
            in_pkg = stripped == "[workspace.package]"
        elif in_pkg and stripped.startswith("version"):
            match = re.search(r'"([^"]+)"', stripped)
            if match:
                return match.group(1)
    return "0.0.0"


def load_history(path: Path, repository: str = DEFAULT_REPO) -> dict[str, Any]:
    if path.exists():
        data = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(data, dict) and "runs" in data:
            return data
    return {
        "schema": HISTORY_SCHEMA,
        "generated_at": "",
        "repository": repository,
        "systems": [],
        "benchmarks": [],
        "runs": [],
    }


def snapshot_to_run_entry(
    snapshot: dict[str, Any],
    *,
    runs_dir_rel: str = "runs",
    commit_date: str = "",
    commit_subject: str = "",
    tag: str | None = None,
    trigger: str = "",
    note: str = "",
    repo_dir: Path | None = None,
) -> dict[str, Any]:
    """Convert a merged schema-1 benchmarks.json dict into a compact history run."""
    commit = snapshot.get("commit", "")
    generated_at = snapshot.get("generated_at", "")
    version = snapshot.get("version", "")
    run_id = make_run_id(generated_at, commit)

    git_meta = resolve_git_metadata(repo_dir, commit)
    final_date = commit_date or git_meta["commit_date"]
    final_subject = commit_subject or git_meta["commit_subject"]
    final_tag = tag if tag is not None else git_meta["tag"]

    systems_map: dict[str, Any] = {}
    for sys_entry in snapshot.get("systems", []):
        label = sys_entry["label"]
        medians: dict[str, float] = {}
        for row in sys_entry.get("results", []):
            bid = benchmark_id(row.get("group", ""), row["name"])
            medians[bid] = row["median_ns"]
        systems_map[label] = {
            "runner": sys_entry.get("runner", ""),
            "arch": sys_entry.get("arch", ""),
            "cpu": sys_entry.get("cpu", ""),
            "rustc": sys_entry.get("rustc", ""),
            "medians_ns": dict(sorted(medians.items())),
        }

    return {
        "id": run_id,
        "file": f"{runs_dir_rel}/{run_id}.json" if runs_dir_rel else "",
        "version": version,
        "commit": commit,
        "short_commit": commit[:8],
        "commit_date": final_date,
        "commit_subject": final_subject,
        "tag": final_tag,
        "generated_at": generated_at,
        "trigger": trigger,
        "note": note,
        "systems": dict(sorted(systems_map.items())),
    }


def _split_benchmark_id(bid: str) -> tuple[str, str]:
    if "::" in bid:
        group, name = bid.split("::", 1)
        return group, name
    return "", bid


def _rebuild_indices(history: dict[str, Any]) -> None:
    """Sort runs chronologically and rebuild top-level systems and benchmarks lists."""
    history["runs"].sort(
        key=lambda r: (
            r.get("commit_date") or r.get("generated_at") or "",
            r.get("generated_at") or "",
            r.get("id") or "",
        )
    )
    systems_set: set[str] = set()
    bench_ids: set[str] = set()
    for run in history["runs"]:
        for label, sys_data in run.get("systems", {}).items():
            systems_set.add(label)
            bench_ids.update(sys_data.get("medians_ns", {}).keys())

    history["systems"] = sorted(systems_set)
    catalog = []
    for bid in sorted(bench_ids):
        group, name = _split_benchmark_id(bid)
        catalog.append({"id": bid, "group": group, "name": name})
    history["benchmarks"] = catalog
    if history["runs"]:
        history["generated_at"] = max(
            r.get("generated_at", "") for r in history["runs"]
        )


def append_snapshot(
    history: dict[str, Any],
    snapshot: dict[str, Any],
    *,
    runs_dir: Path | None = None,
    runs_dir_rel: str = "runs",
    commit_date: str = "",
    commit_subject: str = "",
    tag: str | None = None,
    trigger: str = "",
    note: str = "",
    repo_dir: Path | None = None,
    replace_existing: bool = True,
) -> tuple[dict[str, Any], bool]:
    """Append a snapshot into history and optionally archive the full JSON to runs_dir.

    Returns `(run_entry, added_or_updated)`.
    """
    entry = snapshot_to_run_entry(
        snapshot,
        runs_dir_rel=runs_dir_rel if runs_dir is not None else "",
        commit_date=commit_date,
        commit_subject=commit_subject,
        tag=tag,
        trigger=trigger,
        note=note,
        repo_dir=repo_dir,
    )
    if runs_dir is not None:
        runs_dir.mkdir(parents=True, exist_ok=True)
        archive_path = runs_dir / f"{entry['id']}.json"
        if replace_existing or not archive_path.exists():
            archive_path.write_text(
                json.dumps(snapshot, indent=2) + "\n", encoding="utf-8"
            )

    existing_idx = next(
        (i for i, r in enumerate(history["runs"]) if r.get("id") == entry["id"]),
        None,
    )
    changed = False
    if existing_idx is not None:
        if replace_existing:
            prev = history["runs"][existing_idx]
            # Preserve non-empty trigger/note/git metadata when updating.
            for key in ("commit_date", "commit_subject", "tag", "trigger", "note"):
                if not entry.get(key) and prev.get(key):
                    entry[key] = prev[key]
            history["runs"][existing_idx] = entry
            changed = True
    else:
        history["runs"].append(entry)
        changed = True

    _rebuild_indices(history)
    return entry, changed


def backfill_from_branch(
    history: dict[str, Any],
    *,
    branch: str,
    branch_repo: Path,
    repo_dir: Path | None = None,
    runs_dir: Path | None = None,
    runs_dir_rel: str = "runs",
) -> int:
    """Import every commit containing benchmarks.json on `branch` into `history`."""
    rev_list = _run_git(["rev-list", "--reverse", branch], branch_repo)
    if not rev_list:
        return 0
    imported = 0
    existing_ids = {r.get("id") for r in history["runs"]}
    for rev in rev_list.splitlines():
        rev = rev.strip()
        if not rev:
            continue
        blob = _run_git(["show", f"{rev}:benchmarks.json"], branch_repo)
        if not blob:
            continue
        try:
            snapshot = json.loads(blob)
        except json.JSONDecodeError:
            continue
        if not isinstance(snapshot, dict) or "systems" not in snapshot:
            continue
        run_id = make_run_id(
            snapshot.get("generated_at", ""), snapshot.get("commit", "")
        )
        already = run_id in existing_ids
        append_snapshot(
            history,
            snapshot,
            runs_dir=runs_dir,
            runs_dir_rel=runs_dir_rel,
            trigger="" if already else "backfill",
            repo_dir=repo_dir,
            replace_existing=already,
        )
        if not already:
            existing_ids.add(run_id)
            imported += 1
    return imported


def save_history(path: Path, history: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(history, indent=2) + "\n", encoding="utf-8")


def run_divan_local(repo_dir: Path) -> str:
    """Run library and policy benchmarks and return combined stdout+stderr."""
    command = ["cargo", "bench", "-p", "repose"]
    # Historical checkouts kept this benchmark in the umbrella crate.
    if (repo_dir / "components/tasks/repose_policy_rl/benches/policy_rl.rs").is_file():
        command.extend(["-p", "repose-policy-rl"])
    proc = subprocess.run(
        command,
        cwd=str(repo_dir),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        sys.stderr.write(proc.stdout)
        raise RuntimeError(f"cargo bench failed with exit code {proc.returncode}")
    return proc.stdout


def build_local_snapshot(
    divan_text: str,
    *,
    repo_dir: Path,
    label: str | None = None,
    generated_at: str | None = None,
) -> dict[str, Any]:
    results = parse_divan(divan_text)
    if not results:
        raise RuntimeError("no benchmark rows parsed from Divan output")
    sys_info = detect_local_system(label=label)
    commit = _run_git(["rev-parse", "HEAD"], repo_dir) or "unknown"
    version = read_workspace_version(repo_dir)
    ts = generated_at or dt.datetime.now(dt.timezone.utc).strftime(
        "%Y-%m-%dT%H:%M:%SZ"
    )
    system_payload = {
        "schema": 1,
        "label": sys_info["label"],
        "runner": sys_info["runner"],
        "os": sys_info["os"],
        "arch": sys_info["arch"],
        "cpu": sys_info["cpu"],
        "rustc": sys_info["rustc"],
        "commit": commit,
        "version": version,
        "generated_at": ts,
        "results": results,
    }
    return {
        "schema": 1,
        "version": version,
        "commit": commit,
        "generated_at": ts,
        "systems": [system_payload],
    }


def _cmd_append(args: argparse.Namespace) -> int:
    history_path = Path(args.history)
    snapshot = json.loads(Path(args.snapshot).read_text(encoding="utf-8"))
    history = load_history(history_path, repository=args.repository)
    runs_dir = Path(args.runs_dir) if args.runs_dir else None
    repo_dir = Path(args.repo_dir) if args.repo_dir else None

    entry, _ = append_snapshot(
        history,
        snapshot,
        runs_dir=runs_dir,
        commit_date=args.commit_date or "",
        commit_subject=args.commit_subject or "",
        tag=args.tag if args.tag else None,
        trigger=args.trigger or "",
        note=args.note or "",
        repo_dir=repo_dir,
    )
    save_history(history_path, history)
    print(
        f"recorded {entry['id']} (v{entry['version']}, {len(entry['systems'])} systems; "
        f"{len(history['runs'])} total runs)"
    )
    return 0


def _cmd_backfill_branch(args: argparse.Namespace) -> int:
    history_path = Path(args.history)
    history = load_history(history_path, repository=args.repository)
    runs_dir = Path(args.runs_dir) if args.runs_dir else None
    repo_dir = Path(args.repo_dir) if args.repo_dir else None
    branch_repo = Path(args.branch_repo)
    imported = backfill_from_branch(
        history,
        branch=args.branch,
        branch_repo=branch_repo,
        repo_dir=repo_dir,
        runs_dir=runs_dir,
    )
    save_history(history_path, history)
    print(
        f"backfilled {imported} run(s) from {args.branch} ({len(history['runs'])} total runs)"
    )
    return 0


def _cmd_record_local(args: argparse.Namespace) -> int:
    repo_dir = Path(args.repo_dir).resolve()
    history_path = Path(args.history)
    runs_dir = Path(args.runs_dir) if args.runs_dir else history_path.parent / "runs"

    if args.divan:
        divan_text = Path(args.divan).read_text(encoding="utf-8")
    else:
        print("Running `cargo bench -p repose -p repose-policy-rl`...", file=sys.stderr)
        divan_text = run_divan_local(repo_dir)

    snapshot = build_local_snapshot(divan_text, repo_dir=repo_dir, label=args.label)
    history = load_history(history_path, repository=args.repository)
    entry, _ = append_snapshot(
        history,
        snapshot,
        runs_dir=runs_dir,
        trigger="local",
        note=args.note or "",
        repo_dir=repo_dir,
    )
    save_history(history_path, history)
    print(
        f"recorded local run {entry['id']} (v{entry['version']}, "
        f"{len(snapshot['systems'][0]['results'])} benchmarks; {len(history['runs'])} total runs)"
    )
    return 0


def _cmd_backfill_refs(args: argparse.Namespace) -> int:
    repo_dir = Path(args.repo_dir).resolve()
    history_path = Path(args.history)
    runs_dir = Path(args.runs_dir) if args.runs_dir else history_path.parent / "runs"
    history = load_history(history_path, repository=args.repository)

    tmp_root = Path(tempfile.mkdtemp(prefix="repose-bench-backfill-"))
    try:
        for ref in args.refs:
            sha = _run_git(["rev-parse", "--verify", f"{ref}^{{commit}}"], repo_dir)
            if not sha:
                msg = f"error: unknown git ref '{ref}'"
                if args.keep_going:
                    print(msg, file=sys.stderr)
                    continue
                print(msg, file=sys.stderr)
                return 1

            wt_dir = tmp_root / f"wt-{sha[:10]}"
            print(f"=== Benchmarking {ref} ({sha[:8]}) ===", file=sys.stderr)
            add = subprocess.run(
                ["git", "worktree", "add", "--detach", str(wt_dir), sha],
                cwd=str(repo_dir),
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                text=True,
                check=False,
            )
            if add.returncode != 0:
                print(f"error creating worktree for {ref}: {add.stderr}", file=sys.stderr)
                if args.keep_going:
                    continue
                return 1
            try:
                divan_text = run_divan_local(wt_dir)
                snapshot = build_local_snapshot(
                    divan_text, repo_dir=wt_dir, label=args.label
                )
                entry, _ = append_snapshot(
                    history,
                    snapshot,
                    runs_dir=runs_dir,
                    trigger="backfill-local",
                    note=f"ref:{ref}",
                    repo_dir=repo_dir,
                )
                save_history(history_path, history)
                print(
                    f"recorded {ref} -> {entry['id']} "
                    f"({len(snapshot['systems'][0]['results'])} benchmarks)"
                )
            except RuntimeError as exc:
                print(f"error benchmarking {ref}: {exc}", file=sys.stderr)
                if not args.keep_going:
                    return 1
            finally:
                subprocess.run(
                    ["git", "worktree", "remove", "--force", str(wt_dir)],
                    cwd=str(repo_dir),
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                )
    finally:
        shutil.rmtree(tmp_root, ignore_errors=True)
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p_app = sub.add_parser("append", help="Append a merged benchmarks.json snapshot")
    p_app.add_argument("history", help="Path to history.json")
    p_app.add_argument("snapshot", help="Path to merged benchmarks.json")
    p_app.add_argument("--runs-dir", default="", help="Directory to archive raw snapshots")
    p_app.add_argument("--repo-dir", default="", help="Git checkout for commit metadata")
    p_app.add_argument("--commit-date", default="")
    p_app.add_argument("--commit-subject", default="")
    p_app.add_argument("--tag", default="")
    p_app.add_argument("--trigger", default="")
    p_app.add_argument("--note", default="")
    p_app.add_argument("--repository", default=DEFAULT_REPO)
    p_app.set_defaults(func=_cmd_append)

    p_bf = sub.add_parser(
        "backfill-branch", help="Import historical benchmarks.json commits from a git branch"
    )
    p_bf.add_argument("history", help="Path to history.json")
    p_bf.add_argument("--branch", required=True, help="Git ref/branch containing benchmarks.json")
    p_bf.add_argument("--branch-repo", default=".", help="Git repo containing --branch")
    p_bf.add_argument("--repo-dir", default=".", help="Main git repo for commit metadata")
    p_bf.add_argument("--runs-dir", default="", help="Directory to archive raw snapshots")
    p_bf.add_argument("--repository", default=DEFAULT_REPO)
    p_bf.set_defaults(func=_cmd_backfill_branch)

    p_loc = sub.add_parser(
        "record-local", help="Run (or ingest) benchmarks locally and record to history"
    )
    p_loc.add_argument("history", help="Path to history.json")
    p_loc.add_argument("--runs-dir", default="")
    p_loc.add_argument("--repo-dir", default=".")
    p_loc.add_argument("--label", default=None, help="Override local system label")
    p_loc.add_argument("--divan", default="", help="Pre-recorded Divan text output")
    p_loc.add_argument("--note", default="")
    p_loc.add_argument("--repository", default=DEFAULT_REPO)
    p_loc.set_defaults(func=_cmd_record_local)

    p_refs = sub.add_parser(
        "backfill-refs",
        help="Benchmark multiple git refs sequentially on one machine using detached worktrees",
    )
    p_refs.add_argument("history", help="Path to history.json")
    p_refs.add_argument("refs", nargs="+", help="Git refs (tags, branches, SHAs) to benchmark")
    p_refs.add_argument("--runs-dir", default="")
    p_refs.add_argument("--repo-dir", default=".")
    p_refs.add_argument("--label", default=None, help="Override local system label")
    p_refs.add_argument("--keep-going", action="store_true", help="Continue if a ref fails to build")
    p_refs.add_argument("--repository", default=DEFAULT_REPO)
    p_refs.set_defaults(func=_cmd_backfill_refs)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
