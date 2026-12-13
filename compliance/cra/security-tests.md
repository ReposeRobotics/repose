# Repose security testing

Annex I Part II (3) asks for regular tests and reviews of security. This file
lists what runs today and where to find the results. Results live in CI logs
and release assets, not in this file.

| Test | When | Where | Result location |
| --- | --- | --- | --- |
| `cargo audit` (RustSec) on the workspace and `repose-cli` lockfiles | Every push to `master` and `v0.*`, PRs touching code, weekly | [`security-cra.yml`](../../.github/workflows/security-cra.yml) | `cra-evidence-sbom` artifact, release `cargo-audit.json` and `cli-audit.json` |
| Daily RustSec check of released lockfiles | Daily | [`release-monitor.yml`](../../.github/workflows/release-monitor.yml) | Workflow logs. See [support](support.md) |
| CRA evidence collection and SBOM validation | Same as `cargo audit` | `security-cra.yml`, [`cra_ci_summary.py`](../../.github/scripts/cra_ci_summary.py) | Job summary, `report.json`, `sbom.cdx.json` |
| Post-quantum trust store, bundle, rotation and signed evidence end to end | Same as `cargo audit` | [`verify_pq_pipeline.py`](../../.github/scripts/verify_pq_pipeline.py) | Job logs |
| Unit, integration and doc tests (`std`, `no_std`, `reflect`) including crypto rejection tests | Every PR (`just pr-check`) | [`ci.yml`](../../.github/workflows/ci.yml) | Job logs |
| Allocation tests for the real-time path | Every PR | `tests/alloc.rs`, `tests/no_alloc.rs` in the affected crates | Job logs |
| Fuzzing of the IK solver (`ik` target) | PRs and scheduled batches | [ClusterFuzzLite](../../.clusterfuzzlite), `cflite_pr.yml`, `cflite_batch.yml` | Workflow logs |
| AI-assisted code review | PRs | [`ai-review.yml`](../../.github/workflows/ai-review.yml) | PR comments |
| Human review | Every PR to protected branches | Branch protection | PR history |

## Known gaps

- No fuzz targets yet for URDF/SRDF import, RON config, ONNX loading or
  bundle manifests. Tracked as R-005 in the [risk assessment](risk-assessment.md).
- No external penetration test. Decision open.
- Transport security is tested in `repose-bridges`, not here.
