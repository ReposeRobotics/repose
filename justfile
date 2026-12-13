# Default local PR gate: format, lint (std + no_std), and test (std + no_std + doctests).
default: pr-check

# Full local verification gate matching copper-rs workflow.
pr-check: fmt lint test semver-check

# Format all Rust sources in the workspace and the standalone `repose` CLI.
fmt:
    cargo fmt --all
    cargo fmt --manifest-path tools/repose-cli/Cargo.toml

# Check formatting and run clippy with warnings denied on both std and no_std surfaces.
lint:
    cargo fmt --all -- --check
    cargo fmt --manifest-path tools/repose-cli/Cargo.toml -- --check
    cargo clippy --manifest-path tools/repose-cli/Cargo.toml --all-targets -- --deny warnings
    cargo clippy --workspace --all-targets --features std -- --deny warnings
    cargo clippy --workspace --lib --no-default-features -- --deny warnings
    cargo clippy --workspace --all-targets --features std,cu29/reflect -- --deny warnings

# Run unit tests (std + no_std) with nextest, doctests, and benchmark script tests.
test:
    cargo test --manifest-path tools/repose-cli/Cargo.toml
    cargo nextest run --workspace --features std
    cargo nextest run --workspace --no-default-features
    cargo test --workspace --doc --features std
    cargo nextest run --workspace --features std,cu29/reflect
    python3 -m unittest discover -s .github/scripts

# Run the determinism scenarios (FK/IK, collision, every planner, trajectory timing) in separate
# processes and fail if any process prints a different hash. Each process also runs every scenario twice.
determinism runs="5":
    #!/usr/bin/env bash
    set -euo pipefail
    cargo build -q -p repose --example determinism --features std
    bin="${CARGO_TARGET_DIR:-target}/debug/examples/determinism"
    tmp="$(mktemp -d)"
    trap 'rm -rf "$tmp"' EXIT
    pids=()
    i=1
    while [ "$i" -le "{{runs}}" ]; do
        "$bin" > "$tmp/run-$i" &
        pids+=($!)
        i=$((i + 1))
    done
    i=1
    while [ "$i" -le "{{runs}}" ]; do
        if ! wait "${pids[$((i - 1))]}"; then
            echo "determinism: run $i exited with an error"
            exit 1
        fi
        i=$((i + 1))
    done
    cat "$tmp/run-1"
    i=2
    while [ "$i" -le "{{runs}}" ]; do
        if ! diff "$tmp/run-1" "$tmp/run-$i"; then
            echo "determinism: run $i differs from run 1"
            exit 1
        fi
        i=$((i + 1))
    done
    echo "determinism: {{runs}} runs, $(wc -l < "$tmp/run-1" | tr -d ' ') scenarios, identical"

# Run the simulator-free library examples; each fails if its checks do not hold.
examples:
    cargo run -q -p repose --example kinematics --features std
    cargo run -q -p repose --example collision --features std
    cargo run -q -p repose --example planning --features std

# Build every library crate except the simulator for bare-metal targets (no OS, `core` + `alloc` only):
# 64-bit Arm and Cortex-M. Guards the `no_std` surface that a qualified toolchain (Ferrocene) would build.
bare-metal:
    cargo build --workspace --lib --no-default-features --exclude repose-mujoco-sim --exclude repose-policy-rl --exclude repose-incident --target aarch64-unknown-none --target thumbv7em-none-eabihf

# Run the divan benchmarks (kinematics, dynamics, collision, planning, trajectory, controller, policy-rl, safety); CI runs them under CodSpeed.
bench:
    cargo bench -p repose -p repose-kinematics -p repose-policy-rl

# Build and run the CodSpeed IK benchmarks for repose-kinematics (needs cargo-codspeed).
# Locally this only validates the benches; CI reports measurements to CodSpeed.
bench-ik:
    cargo codspeed build -p repose-kinematics
    cargo codspeed run -p repose-kinematics

# Build an interactive HTML trajectory report, Markdown summary, and CSV from the benchmark-data branch (or a local history.json).
bench-report out="target/bench-report" source="origin/benchmark-data":
    #!/usr/bin/env bash
    set -euo pipefail
    mkdir -p "{{out}}"
    if [ -f "{{source}}" ]; then
        python3 .github/scripts/bench_report.py "{{source}}" \
            --html "{{out}}/report.html" \
            --markdown "{{out}}/SUMMARY.md" \
            --csv "{{out}}/history.csv" \
            --print-markdown
    else
        python3 .github/scripts/bench_report.py \
            --from-branch "{{source}}" \
            --html "{{out}}/report.html" \
            --markdown "{{out}}/SUMMARY.md" \
            --csv "{{out}}/history.csv" \
            --history-out "{{out}}/history.json" \
            --print-markdown
    fi
    echo "report written to {{out}}/report.html"

# Run library and policy benchmarks locally, append to history, and regenerate the report.
bench-record out="target/bench-history" note="":
    #!/usr/bin/env bash
    set -euo pipefail
    mkdir -p "{{out}}"
    python3 .github/scripts/bench_history.py record-local "{{out}}/history.json" \
        --runs-dir "{{out}}/runs" \
        --note "{{note}}"
    python3 .github/scripts/bench_report.py "{{out}}/history.json" \
        --html "{{out}}/report.html" \
        --markdown "{{out}}/SUMMARY.md" \
        --csv "{{out}}/history.csv" \
        --print-markdown
    echo "report written to {{out}}/report.html"

# Benchmark multiple git refs on this machine in temporary worktrees for an apples-to-apples trajectory
# (e.g. `just bench-backfill v0.8.2 v0.8.3 v0.10.0 HEAD`). Writes history and report to target/bench-backfill/.
bench-backfill +refs:
    #!/usr/bin/env bash
    set -euo pipefail
    out="target/bench-backfill"
    mkdir -p "$out"
    python3 .github/scripts/bench_history.py backfill-refs "$out/history.json" \
        --runs-dir "$out/runs" \
        {{refs}}
    python3 .github/scripts/bench_report.py "$out/history.json" \
        --html "$out/report.html" \
        --markdown "$out/SUMMARY.md" \
        --csv "$out/history.csv" \
        --print-markdown
    echo "report written to $out/report.html"

# Fuzz the repose-kinematics IK target locally (needs cargo-fuzz + nightly).
# Extra args go to libFuzzer, e.g. `just fuzz-ik -- -runs=10000`.
fuzz-ik *args:
    cargo +nightly fuzz run ik --fuzz-dir components/libs/repose_kinematics/fuzz -- {{args}}

# Print the current public API for review (needs cargo-public-api + pinned nightly; see copper-workflow).
# Pre-1.0 this is advisory; at 1.0, diff its output against the previous release before tagging.
api-check:
    cargo public-api -p repose-kinematics
    cargo public-api -p repose-collision
    cargo public-api -p repose-crypto
    cargo public-api -p repose-incident
    cargo public-api -p repose-robot-description
    cargo public-api -p repose-trajectory
    cargo public-api -p repose-controller
    cargo public-api -p repose-io
    cargo public-api -p repose-motion-planning
    cargo public-api -p repose-joint-rrt-star
    cargo public-api -p repose-mujoco-sim
    cargo public-api -p repose-policy-rl
    cargo public-api -p repose-safety
    cargo public-api -p repose

# Check every library crate for SemVer breaks against the latest release tag (needs cargo-semver-checks).
# Part of pr-check. Breaks are allowed once CHANGELOG.md has a `### Breaking` section under Unreleased
# (the next release is then a minor); SEMVER_RELEASE_TYPE overrides. Crates absent from the baseline are skipped.
semver-check baseline=`git describe --tags --abbrev=0 --match 'v*'`:
    #!/usr/bin/env bash
    set -euo pipefail
    release_type="${SEMVER_RELEASE_TYPE:-}"
    # A `### Breaking` section under Unreleased means the next release is a minor (pre-1.0).
    if [ -z "$release_type" ] && awk '/^## \[Unreleased\]/{u=1;next} /^## \[/{u=0} u && /^### Breaking/{f=1} END{exit !f}' CHANGELOG.md; then
        # The checker's categories describe API compatibility, not the numeric
        # component bumped for a pre-1.0 release. Documented breaking changes
        # are a breaking API release (our next 0.x minor).
        release_type=major
        echo "semver-check: CHANGELOG declares breaking API changes for the next pre-1.0 minor"
    fi
    args=()
    for pkg in $(cargo metadata --no-deps --format-version 1 | jq -r '.packages[].name'); do
        if git grep -q "^name = \"$pkg\"" "{{baseline}}" -- '*Cargo.toml'; then
            args+=(-p "$pkg")
        else
            echo "semver-check: skipping $pkg (not in {{baseline}})"
        fi
    done
    if [ ${#args[@]} -eq 0 ]; then exit 0; fi
    # Share one target directory across all per-crate placeholder builds so external
    # dependencies compile once instead of twice per crate (current + baseline).
    export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$PWD/target}"
    case "$CARGO_TARGET_DIR" in
        /*) ;;
        *) export CARGO_TARGET_DIR="$PWD/$CARGO_TARGET_DIR" ;;
    esac
    # One invocation so the baseline is checked out once and shares the target cache.
    cargo semver-checks check-release "${args[@]}" --baseline-rev "{{baseline}}" ${release_type:+--release-type "$release_type"}

# Bump the shared workspace version and commit, on a release branch (needs cargo-release; see docs/versioning.md).
# Dry run by default; pass --execute to apply. Never tags, pushes or publishes.
release level *args:
    cargo release {{level}} --workspace {{args}}

# Dry-run packaging for every crate without publishing (publish = false must be flipped first at 1.0).
release-dry-run:
    cargo publish --dry-run -p repose-kinematics
    cargo publish --dry-run -p repose-collision
    cargo publish --dry-run -p repose-crypto
    cargo publish --dry-run -p repose-incident
    cargo publish --dry-run -p repose-robot-description
    cargo publish --dry-run -p repose-trajectory
    cargo publish --dry-run -p repose-controller
    cargo publish --dry-run -p repose-io
    cargo publish --dry-run -p repose-motion-planning
    cargo publish --dry-run -p repose-joint-rrt-star
    cargo publish --dry-run -p repose-mujoco-sim
    cargo publish --dry-run -p repose-policy-rl
    cargo publish --dry-run -p repose-safety
    cargo publish --dry-run -p repose

# Verify strict no_std compatibility across shared crates.
nostd-ci:
    cargo check --workspace --no-default-features
    cargo clippy --workspace --lib --no-default-features -- --deny warnings
    cargo nextest run --workspace --no-default-features

# Run the security, CRA readiness evidence, CycloneDX 1.6 SBOM, and post-quantum E2E CI pipeline locally.
# Needs `cargo-audit` installed (`cargo install cargo-audit`).
security-ci:
    #!/usr/bin/env bash
    set -euo pipefail
    tmp="$(mktemp -d)"
    had_compliance_dir=0
    [ -d compliance/cra ] && had_compliance_dir=1
    cleanup() {
        rm -rf "$tmp" tools/repose-cli/Cargo.lock
        if [ "$had_compliance_dir" -eq 0 ]; then
            rm -rf compliance/cra
            rmdir compliance 2>/dev/null || true
        else
            rm -f compliance/cra/cargo-audit.json
        fi
    }
    trap cleanup EXIT

    cargo generate-lockfile
    mkdir -p compliance/cra
    ws_rc=0
    cargo audit --json > compliance/cra/cargo-audit.json || ws_rc=$?

    cargo generate-lockfile --manifest-path tools/repose-cli/Cargo.toml
    cli_rc=0
    cargo audit --json --file tools/repose-cli/Cargo.lock > "$tmp/repose-cli-cargo-audit.json" || cli_rc=$?

    cargo build -q -p repose-crypto --features std --bin repose-crypto
    cargo build -q --manifest-path tools/repose-cli/Cargo.toml

    cra_rc=0
    ./tools/repose-cli/target/debug/repose audit cra \
        --project . \
        --out "$tmp/cra-evidence" \
        --json > "$tmp/cra-stdout.json" || cra_rc=$?

    python3 .github/scripts/cra_ci_summary.py \
        --report "$tmp/cra-evidence/report.json" \
        --sbom "$tmp/cra-evidence/sbom.cdx.json" \
        --cargo-audit workspace=compliance/cra/cargo-audit.json \
        --cargo-audit repose-cli="$tmp/repose-cli-cargo-audit.json" \
        --require scope \
        --require risk \
        --require defaults \
        --require disclosure \
        --require support \
        --require updates \
        --require reporting \
        --require testing \
        --require technical-file

    if [ "$ws_rc" -ne 0 ] || [ "$cli_rc" -ne 0 ] || [ "$cra_rc" -ne 0 ]; then
        echo "security-ci: failed (ws_audit=$ws_rc, cli_audit=$cli_rc, cra=$cra_rc)" >&2
        exit 1
    fi

    python3 .github/scripts/verify_pq_pipeline.py

# Create a worktree for a new branch off origin/master at <main checkout>/../repose-wt/<last path segment>.
# Works from any worktree. The branch has no upstream until its first `git push -u origin <branch>`.
wt branch:
    #!/usr/bin/env bash
    set -euo pipefail
    main=$(dirname "$(git rev-parse --path-format=absolute --git-common-dir)")
    dir="$(dirname "$main")/repose-wt/{{file_name(branch)}}"
    git fetch origin master
    git worktree add --no-track -b "{{branch}}" "$dir" origin/master
    echo "cd $dir"

# Remove clean worktrees (and their local branches) whose work is on master: the branch is an ancestor of
# origin/master, or its PR was merged with exactly the local tip (squash merges). Anything else is kept.
wt-clean:
    #!/usr/bin/env bash
    set -euo pipefail
    git fetch --prune origin
    git worktree list --porcelain -z | while IFS= read -r -d '' line; do
        case "$line" in
            "worktree "*) path="${line#worktree }" ;;
            "branch refs/heads/"*) branch="${line#branch refs/heads/}" ;;
            "")
                if [ -n "${branch:-}" ] && [ "$branch" != master ]; then
                    tip=$(git rev-parse "refs/heads/$branch")
                    merged=$(gh pr list --state merged --head "$branch" --json headRefOid --jq ".[] | select(.headRefOid == \"$tip\") | .headRefOid" 2>/dev/null || true)
                    if git merge-base --is-ancestor "$tip" origin/master || [ -n "$merged" ]; then
                        echo "removing $path ($branch)"
                        git worktree remove "$path" && git branch -D "$branch" || echo "  kept: worktree has local changes"
                    fi
                fi
                path=""; branch="" ;;
        esac
    done
    git worktree prune

# Tag origin/master vX.Y.Z from the workspace version and push the tag (after the release PR is merged).
tag:
    #!/usr/bin/env bash
    set -euo pipefail
    [ "$(git branch --show-current)" = master ] || { echo "run on master"; exit 1; }
    [ -z "$(git status --porcelain --untracked-files=no)" ] || { echo "working tree is dirty"; exit 1; }
    git pull --ff-only origin master
    [ "$(git rev-parse HEAD)" = "$(git rev-parse origin/master)" ] || { echo "HEAD is not origin/master"; exit 1; }
    version=$(cargo metadata --no-deps --format-version 1 | jq -r '.packages[] | select(.name == "repose") | .version')
    git tag -a "v$version" -m "Repose v$version"
    git push origin "v$version"
