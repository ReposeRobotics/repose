# {{project}} security tests

Annex I Part II(3) requires regular tests and reviews. Record what ran for
the release being assessed and link the evidence.

- Release or commit: TODO(repose-cra)
- Date: TODO(repose-cra)

| Test | Tool or method | Result | Evidence |
| --- | --- | --- | --- |
| Known vulnerabilities in dependencies | `cargo audit` (current advisory database) | TODO(repose-cra) | `compliance/cra/cargo-audit.json` |
| Deployment signature and anti-rollback | `repose bundle verify`, tampered-bundle negative test | TODO(repose-cra) | TODO(repose-cra) |
| Unit and integration tests | `cargo test` | TODO(repose-cra) | CI run link |
| Input validation of external interfaces | TODO(repose-cra): fuzzing or malformed-input tests | TODO(repose-cra) | TODO(repose-cra) |
| Network exposure | TODO(repose-cra): port scan of the target host | TODO(repose-cra) | TODO(repose-cra) |
| Code review of security-relevant changes | Pull request review | TODO(repose-cra) | TODO(repose-cra) |

## Open findings

| Finding | Severity | Decision | Owner | Due |
| --- | --- | --- | --- | --- |
| TODO(repose-cra): "none" or list | | | | |
