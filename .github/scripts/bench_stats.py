#!/usr/bin/env python3
"""Analytics, comparisons, Markdown summaries, and CSV exports for benchmark history."""

from __future__ import annotations

import csv
import io
import math
from typing import Any

PREFERRED_SYSTEM_ORDER = (
    "macos-arm64",
    "windows-arm64",
    "linux-arm64",
    "macos-x64",
    "linux-x64",
    "windows-x64",
)


def format_ns(ns: float | None) -> str:
    """Format a nanosecond latency with human-friendly SI units."""
    if ns is None or math.isnan(ns):
        return "—"
    if ns < 1_000.0:
        return f"{ns:.1f} ns" if ns < 100.0 else f"{ns:.0f} ns"
    if ns < 1_000_000.0:
        us = ns / 1_000.0
        return f"{us:.2f} µs" if us < 10.0 else (f"{us:.1f} µs" if us < 100.0 else f"{us:.0f} µs")
    if ns < 1_000_000_000.0:
        ms = ns / 1_000_000.0
        return f"{ms:.2f} ms" if ms < 10.0 else (f"{ms:.1f} ms" if ms < 100.0 else f"{ms:.0f} ms")
    return f"{ns / 1_000_000_000.0:.2f} s"


def format_speedup(ratio: float | None) -> str:
    """Format a speedup multiplier (baseline / current; >1.0 means faster)."""
    if ratio is None or ratio <= 0 or math.isnan(ratio):
        return "—"
    if ratio >= 10.0:
        return f"{ratio:.1f}x"
    return f"{ratio:.2f}x"


def format_delta_pct(pct: float | None) -> str:
    """Format a signed percentage latency change (negative means faster)."""
    if pct is None or math.isnan(pct):
        return "—"
    sign = "+" if pct > 0 else ""
    return f"{sign}{pct:.1f}%"


def geometric_mean(values: list[float]) -> float | None:
    """Compute geometric mean of strictly positive numbers."""
    positives = [v for v in values if v is not None and v > 0 and not math.isnan(v)]
    if not positives:
        return None
    return math.exp(sum(math.log(v) for v in positives) / len(positives))


def split_benchmark_id(bid: str) -> tuple[str, str]:
    if "::" in bid:
        group, name = bid.split("::", 1)
        return group, name
    return "", bid


def run_label(run: dict[str, Any]) -> str:
    """Return a short human label for a run (preferring tag, then vVersion @ short_sha)."""
    tag = run.get("tag")
    version = run.get("version", "")
    short_sha = run.get("short_commit") or run.get("commit", "")[:8]
    if tag:
        return tag
    if version and short_sha:
        return f"v{version} ({short_sha})"
    return short_sha or run.get("id", "unknown")


def runs_for_system(history: dict[str, Any], system_label: str) -> list[dict[str, Any]]:
    return [
        run
        for run in history.get("runs", [])
        if system_label in run.get("systems", {})
    ]


def system_cpu_changes(runs: list[dict[str, Any]], system_label: str) -> list[dict[str, Any]]:
    """Return transitions where the recorded CPU brand changed between runs."""
    changes: list[dict[str, Any]] = []
    prev_cpu: str | None = None
    prev_run: dict[str, Any] | None = None
    for run in runs:
        sys_data = run.get("systems", {}).get(system_label)
        if not sys_data:
            continue
        cpu = (sys_data.get("cpu") or "").strip()
        if cpu and prev_cpu and cpu != prev_cpu and prev_run is not None:
            changes.append(
                {
                    "from_run_id": prev_run["id"],
                    "to_run_id": run["id"],
                    "from_label": run_label(prev_run),
                    "to_label": run_label(run),
                    "from_cpu": prev_cpu,
                    "to_cpu": cpu,
                }
            )
        if cpu:
            prev_cpu = cpu
            prev_run = run
    return changes


def select_default_system(history: dict[str, Any]) -> str | None:
    """Choose the best default system for trajectory charts (prefers stable CPU + coverage)."""
    systems = history.get("systems", [])
    if not systems:
        return None
    runs = history.get("runs", [])

    def score(label: str) -> tuple[int, int, int, int]:
        sys_runs = runs_for_system(history, label)
        has_cpu_info = any(
            (r["systems"][label].get("cpu") or "").strip() for r in sys_runs
        )
        stable = len(system_cpu_changes(sys_runs, label)) == 0
        try:
            pref = len(PREFERRED_SYSTEM_ORDER) - PREFERRED_SYSTEM_ORDER.index(label)
        except ValueError:
            # Local single-machine runs take highest preference when present.
            pref = len(PREFERRED_SYSTEM_ORDER) + (2 if label.startswith("local-") else 0)
        return (len(sys_runs), int(stable and has_cpu_info), int(stable), pref)

    return max(systems, key=score)


def compare_runs(
    run_a: dict[str, Any],
    run_b: dict[str, Any],
    system_label: str,
    *,
    neutral_threshold: float = 0.05,
) -> dict[str, Any]:
    """Compare benchmark medians for `system_label` from `run_a` (baseline) to `run_b` (current)."""
    sys_a = run_a.get("systems", {}).get(system_label, {})
    sys_b = run_b.get("systems", {}).get(system_label, {})
    med_a: dict[str, float] = sys_a.get("medians_ns", {})
    med_b: dict[str, float] = sys_b.get("medians_ns", {})

    all_ids = sorted(set(med_a.keys()) | set(med_b.keys()))
    rows: list[dict[str, Any]] = []
    shared_speedups: list[float] = []
    group_speedups: dict[str, list[float]] = {}

    for bid in all_ids:
        group, name = split_benchmark_id(bid)
        va = med_a.get(bid)
        vb = med_b.get(bid)
        speedup: float | None = None
        delta_pct: float | None = None
        if va is not None and vb is not None and va > 0 and vb > 0:
            speedup = va / vb
            delta_pct = ((vb - va) / va) * 100.0
            shared_speedups.append(speedup)
            group_speedups.setdefault(group, []).append(speedup)
            if delta_pct <= -neutral_threshold * 100.0:
                status = "faster"
            elif delta_pct >= neutral_threshold * 100.0:
                status = "slower"
            else:
                status = "unchanged"
        elif va is None and vb is not None:
            status = "new"
        else:
            status = "removed"

        rows.append(
            {
                "id": bid,
                "group": group,
                "name": name,
                "from_ns": va,
                "to_ns": vb,
                "speedup": speedup,
                "delta_pct": delta_pct,
                "status": status,
            }
        )

    groups = [
        {
            "group": g,
            "shared_count": len(vals),
            "geomean_speedup": geometric_mean(vals),
        }
        for g, vals in sorted(group_speedups.items())
    ]

    shared_rows = [r for r in rows if r["speedup"] is not None]
    top_wins = sorted(
        [r for r in shared_rows if r["status"] == "faster"],
        key=lambda r: r["speedup"],
        reverse=True,
    )
    top_regressions = sorted(
        [r for r in shared_rows if r["status"] == "slower"],
        key=lambda r: r["speedup"],
    )

    current_vals = [v for v in med_b.values() if v is not None and v > 0]
    rt_budget = {
        "total": len(current_vals),
        "under_1us": sum(1 for v in current_vals if v < 1_000.0),
        "under_100us": sum(1 for v in current_vals if v < 100_000.0),
        "under_1ms": sum(1 for v in current_vals if v < 1_000_000.0),
    }

    from_cpu = (sys_a.get("cpu") or "").strip()
    to_cpu = (sys_b.get("cpu") or "").strip()

    return {
        "system": system_label,
        "from_run": run_a,
        "to_run": run_b,
        "from_cpu": from_cpu,
        "to_cpu": to_cpu,
        "cpu_changed": bool(from_cpu and to_cpu and from_cpu != to_cpu),
        "shared_count": len(shared_speedups),
        "from_count": len(med_a),
        "to_count": len(med_b),
        "geomean_speedup": geometric_mean(shared_speedups),
        "groups": groups,
        "rows": rows,
        "top_wins": top_wins,
        "top_regressions": top_regressions,
        "rt_budget": rt_budget,
    }


def render_markdown_summary(
    history: dict[str, Any],
    *,
    system_label: str | None = None,
    from_idx: int = 0,
    to_idx: int = -1,
    include_full_table: bool = True,
) -> str:
    """Render an executive + engineering Markdown trajectory report."""
    system = system_label or select_default_system(history)
    if not system:
        return "# Repose Benchmark Trajectory\n\nNo benchmark runs recorded yet.\n"

    sys_runs = runs_for_system(history, system)
    if not sys_runs:
        return f"# Repose Benchmark Trajectory ({system})\n\nNo runs found for `{system}`.\n"

    n_runs = len(sys_runs)
    idx_a = from_idx if from_idx >= 0 else max(0, n_runs + from_idx)
    idx_b = to_idx if to_idx >= 0 else max(0, n_runs + to_idx)
    idx_a = min(idx_a, n_runs - 1)
    idx_b = min(idx_b, n_runs - 1)

    run_a = sys_runs[idx_a]
    run_b = sys_runs[idx_b]
    cmp_overall = compare_runs(run_a, run_b, system)
    cpu_changes = system_cpu_changes(sys_runs, system)
    latest_cpu = cmp_overall["to_cpu"] or "unknown CPU"

    lines: list[str] = []
    lines.append("# Repose Benchmark Performance Trajectory")
    lines.append("")
    lines.append(
        f"- **System:** `{system}` ({latest_cpu})"
    )
    lines.append(
        f"- **Span:** `{run_label(run_a)}` ({(run_a.get('commit_date') or run_a.get('generated_at', ''))[:10]}) "
        f"→ `{run_label(run_b)}` ({(run_b.get('commit_date') or run_b.get('generated_at', ''))[:10]}) "
        f"across **{n_runs}** recorded run(s)"
    )
    lines.append(
        f"- **Benchmarked operations:** {cmp_overall['from_count']} → **{cmp_overall['to_count']}** "
        f"({cmp_overall['rt_budget']['under_1ms']}/{cmp_overall['rt_budget']['total']} under 1 ms, "
        f"{cmp_overall['rt_budget']['under_1us']} sub-microsecond)"
    )
    if cmp_overall["geomean_speedup"] is not None and idx_a != idx_b:
        gm = cmp_overall["geomean_speedup"]
        direction = "faster" if gm >= 1.0 else "slower"
        lines.append(
            f"- **Overall trajectory (geomean over {cmp_overall['shared_count']} shared benchmarks):** "
            f"**{format_speedup(gm)}** ({direction})"
        )
    if cpu_changes:
        lines.append(
            f"- **Hardware note:** runner CPU changed {len(cpu_changes)} time(s) on `{system}` "
            f"({', '.join(c['from_cpu'] + ' → ' + c['to_cpu'] for c in cpu_changes)})."
        )
    lines.append("")

    if idx_a != idx_b and cmp_overall["groups"]:
        lines.append("## Subsystem Trajectory (Baseline → Latest)")
        lines.append("")
        lines.append("| Subsystem | Shared Ops | Geomean Speedup |")
        lines.append("|---|---:|---:|")
        for g in sorted(
            cmp_overall["groups"],
            key=lambda x: x["geomean_speedup"] or 0.0,
            reverse=True,
        ):
            lines.append(
                f"| `{g['group']}` | {g['shared_count']} | **{format_speedup(g['geomean_speedup'])}** |"
            )
        lines.append("")

    if idx_a != idx_b and cmp_overall["top_wins"]:
        lines.append("## Headline Speedups")
        lines.append("")
        lines.append("| Benchmark | Baseline | Latest | Speedup | Delta |")
        lines.append("|---|---:|---:|---:|---:|")
        for row in cmp_overall["top_wins"][:8]:
            lines.append(
                f"| `{row['group']} / {row['name']}` | {format_ns(row['from_ns'])} | "
                f"{format_ns(row['to_ns'])} | **{format_speedup(row['speedup'])}** | "
                f"{format_delta_pct(row['delta_pct'])} |"
            )
        lines.append("")

    if n_runs >= 2 and idx_b > 0 and idx_a != idx_b - 1:
        prev_run = sys_runs[idx_b - 1]
        step_cmp = compare_runs(prev_run, run_b, system)
        lines.append(
            f"## Latest Change Impact (`{run_label(prev_run)}` → `{run_label(run_b)}`)"
        )
        lines.append("")
        subject = run_b.get("commit_subject")
        if subject:
            lines.append(f"> {subject}")
            lines.append("")
        lines.append(
            f"Geomean across {step_cmp['shared_count']} shared benchmarks: "
            f"**{format_speedup(step_cmp['geomean_speedup'])}** "
            f"(+{sum(1 for r in step_cmp['rows'] if r['status'] == 'new')} new benchmark(s))."
        )
        if step_cmp["top_wins"]:
            top3 = ", ".join(
                f"`{r['name']}` ({format_speedup(r['speedup'])})"
                for r in step_cmp["top_wins"][:3]
            )
            lines.append(f"- Top gains: {top3}")
        if step_cmp["top_regressions"]:
            reg3 = ", ".join(
                f"`{r['name']}` ({format_delta_pct(r['delta_pct'])})"
                for r in step_cmp["top_regressions"][:3]
            )
            lines.append(f"- Notable slowdowns (>5%): {reg3}")
        lines.append("")

    if include_full_table:
        lines.append("## Full Benchmark Comparison")
        lines.append("")
        lines.append("| Group | Benchmark | Baseline | Latest | Speedup | Delta |")
        lines.append("|---|---|---:|---:|---:|---:|")
        for row in cmp_overall["rows"]:
            lines.append(
                f"| `{row['group']}` | `{row['name']}` | {format_ns(row['from_ns'])} | "
                f"{format_ns(row['to_ns'])} | {format_speedup(row['speedup'])} | "
                f"{format_delta_pct(row['delta_pct'])} |"
            )
        lines.append("")

    return "\n".join(lines)


def render_csv(history: dict[str, Any], *, system_label: str | None = None) -> str:
    """Render tidy long-format CSV of all recorded medians and speedup vs first-seen."""
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow(
        [
            "run_id",
            "generated_at",
            "commit_date",
            "version",
            "tag",
            "commit",
            "commit_subject",
            "trigger",
            "system",
            "cpu",
            "group",
            "benchmark",
            "median_ns",
            "speedup_vs_first",
        ]
    )
    first_seen: dict[tuple[str, str], float] = {}
    for run in history.get("runs", []):
        systems = run.get("systems", {})
        labels = [system_label] if system_label else sorted(systems.keys())
        for label in labels:
            sys_data = systems.get(label)
            if not sys_data:
                continue
            cpu = sys_data.get("cpu", "")
            for bid, median in sorted(sys_data.get("medians_ns", {}).items()):
                group, name = split_benchmark_id(bid)
                key = (label, bid)
                if key not in first_seen and median and median > 0:
                    first_seen[key] = median
                base = first_seen.get(key)
                speedup = (
                    round(base / median, 4)
                    if (base and median and median > 0)
                    else ""
                )
                writer.writerow(
                    [
                        run.get("id", ""),
                        run.get("generated_at", ""),
                        run.get("commit_date", ""),
                        run.get("version", ""),
                        run.get("tag") or "",
                        run.get("commit", ""),
                        run.get("commit_subject", ""),
                        run.get("trigger", ""),
                        label,
                        cpu,
                        group,
                        name,
                        median,
                        speedup,
                    ]
                )
    return buf.getvalue()
