#!/usr/bin/env python3
"""Generate interactive HTML trajectory reports, Markdown summaries, and CSV exports.

Usage:
    bench_report.py history.json --html report.html --markdown SUMMARY.md
    bench_report.py --from-branch origin/benchmark-data --html report.html --print-markdown
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from bench_history import (  # noqa: E402
    DEFAULT_REPO,
    _run_git,
    backfill_from_branch,
    load_history,
    save_history,
)
from bench_stats import render_csv, render_markdown_summary  # noqa: E402

TEMPLATE_PATH = SCRIPT_DIR / "report_template.html"
PLACEHOLDER = "__BENCH_HISTORY_JSON__"


def render_html_report(
    history: dict[str, Any], template_path: Path = TEMPLATE_PATH
) -> str:
    """Embed history.json into the self-contained HTML trajectory template."""
    template = template_path.read_text(encoding="utf-8")
    if PLACEHOLDER not in template:
        raise ValueError(f"template {template_path} is missing {PLACEHOLDER}")
    # Escape `</` and Unicode line separators so embedded JSON is safe inside <script>.
    payload = (
        json.dumps(history, separators=(",", ":"))
        .replace("</", "<\\/")
        .replace("\u2028", "\\u2028")
        .replace("\u2029", "\\u2029")
    )
    return template.replace(PLACEHOLDER, payload, 1)


def load_history_from_branch(
    branch: str, *, branch_repo: Path, repo_dir: Path, repository: str = DEFAULT_REPO
) -> dict[str, Any]:
    """Load history.json from `branch` if present and backfill any benchmarks.json commits."""
    history: dict[str, Any] = {
        "schema": 1,
        "generated_at": "",
        "repository": repository,
        "systems": [],
        "benchmarks": [],
        "runs": [],
    }
    blob = _run_git(["show", f"{branch}:history.json"], branch_repo)
    if blob:
        try:
            parsed = json.loads(blob)
            if isinstance(parsed, dict) and "runs" in parsed:
                history = parsed
        except json.JSONDecodeError:
            pass
    backfill_from_branch(
        history,
        branch=branch,
        branch_repo=branch_repo,
        repo_dir=repo_dir,
        runs_dir=None,
    )
    return history


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "history",
        nargs="?",
        default="",
        help="Path to history.json (optional if --from-branch is specified)",
    )
    parser.add_argument(
        "--from-branch",
        default="",
        help="Read history.json / backfill benchmarks.json directly from a git branch",
    )
    parser.add_argument("--branch-repo", default=".", help="Repo containing --from-branch")
    parser.add_argument("--repo-dir", default=".", help="Main git repo for commit metadata")
    parser.add_argument("--repository", default=DEFAULT_REPO)
    parser.add_argument("--system", default=None, help="Target system for Markdown/CSV")
    parser.add_argument("--from-idx", type=int, default=0, help="Baseline run index for Markdown")
    parser.add_argument("--to-idx", type=int, default=-1, help="Current run index for Markdown")
    parser.add_argument("--html", default="", help="Write interactive HTML dashboard here")
    parser.add_argument("--markdown", default="", help="Write Markdown summary here")
    parser.add_argument("--csv", default="", help="Write long-format CSV here")
    parser.add_argument("--history-out", default="", help="Write normalized history.json here")
    parser.add_argument(
        "--print-markdown",
        action="store_true",
        help="Print Markdown trajectory summary to stdout",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.from_branch:
        history = load_history_from_branch(
            args.from_branch,
            branch_repo=Path(args.branch_repo),
            repo_dir=Path(args.repo_dir),
            repository=args.repository,
        )
    elif args.history:
        history = load_history(Path(args.history), repository=args.repository)
    else:
        parser.error("provide either a history.json path or --from-branch")

    if args.history_out:
        save_history(Path(args.history_out), history)

    if args.html:
        html_path = Path(args.html)
        html_path.parent.mkdir(parents=True, exist_ok=True)
        html_path.write_text(render_html_report(history), encoding="utf-8")

    md = ""
    if args.markdown or args.print_markdown:
        md = render_markdown_summary(
            history,
            system_label=args.system,
            from_idx=args.from_idx,
            to_idx=args.to_idx,
        )
    if args.markdown:
        md_path = Path(args.markdown)
        md_path.parent.mkdir(parents=True, exist_ok=True)
        md_path.write_text(md + "\n", encoding="utf-8")
    if args.print_markdown:
        sys.stdout.write(md + "\n")

    if args.csv:
        csv_path = Path(args.csv)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        csv_path.write_text(
            render_csv(history, system_label=args.system), encoding="utf-8"
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
