# {{project}} cybersecurity risk assessment

Required by Art. 13(2). Keep it current for the whole support period and
include it in the technical documentation. Risk IDs stay stable so tests,
issues and release notes can refer to them.

## Intended purpose and environment

- Intended purpose and reasonably foreseeable use: TODO(repose-cra)
- Operating environment (cell network, host OS, remote access): TODO(repose-cra)
- Expected time in use: TODO(repose-cra)
- Assets to protect (motion commands, models, configuration, keys, logs, production data): TODO(repose-cra)

## Trust boundaries

| Boundary | What crosses it | Control |
| --- | --- | --- |
| Build and CI to target host | Binaries, `deployment/` bundle, models | Signed bundle verified with `repose bundle verify` against an independently provisioned root key |
| Application to robot controller | Setpoints, status | TODO(repose-cra): network isolation, authentication, controller-side limits |
| Application to operators and remote tools | Commands, logs, incident exports | TODO(repose-cra) |
| Third-party code | Cargo crates, Repose, non-Rust components | `cargo audit` in CI, SBOM, Repose advisories |

## Rating

Likelihood and impact on a 1–5 scale. Score = likelihood × impact. Re-score
after verifying the controls that are enabled in the shipped configuration.

## Risks

| ID | Scenario | L | I | Controls | Residual | Owner |
| --- | --- | --- | --- | --- | --- | --- |
| R1 | Tampered configuration or model deployed to the host | TODO(repose-cra) | TODO(repose-cra) | Signed `deployment/` bundle, anti-rollback version floor, `model_verification` | TODO(repose-cra) | TODO(repose-cra) |
| R2 | Unauthenticated peer sends commands on the controller network | TODO(repose-cra) | TODO(repose-cra) | TODO(repose-cra) | TODO(repose-cra) | TODO(repose-cra) |
| R3 | Known vulnerability in a dependency | TODO(repose-cra) | TODO(repose-cra) | `cargo audit` gate, Repose advisories, update process | TODO(repose-cra) | TODO(repose-cra) |
| R4 | Signing key compromise | TODO(repose-cra) | TODO(repose-cra) | Offline root key, rotation and revocation in the trust store | TODO(repose-cra) | TODO(repose-cra) |

Software guardrails such as the Repose safety shield are not functional
safety. Assess physical safety of the machine separately and keep certified
safety controllers independent of this software.

## Acceptance

- Residual risk accepted by: TODO(repose-cra)
- Date and product version: TODO(repose-cra)
- Next review: TODO(repose-cra)
