# Repose cybersecurity risk assessment

**Draft for v0.11 · 2026-12-13 · No risks accepted**

Start with the questions below. Replace each `TBD` as decisions are made.
Copy the risk template for new scenarios. Keep existing IDs stable so tests,
issues and release notes can refer to them.

## Decisions for the project owner

| Question | Current answer |
| --- | --- |
| Who distributes Repose? | Personal project today. Commercial plans under consideration. |
| What will be sold, by whom and in which markets? | TBD |
| Which exact release, commit, features and platforms are covered? | v0.11 development branch. Final build and platforms TBD. |
| How long will installations remain in use? | TBD, including offline industrial installations |
| How long will security fixes be provided and how will users receive them? | TBD |
| Who owns this review and who can accept residual risk? | TBD |
| When is the next review? | TBD, revisit before release and commercial distribution |

Assess the library, CLI and any future commercial offering separately when
deciding the publisher's role and CRA applicability. This draft records
engineering risks. It does not establish conformity or approval for deployment.

## Scope and trust boundaries

Repose provides Rust libraries and tasks for robot manipulation, planning,
policy inference and control. Its CLI helps developers create applications,
prepare deployments and collect evidence. The working scenario is an engineer
building on a workstation or CI runner and deploying to an industrial host.
Also consider simulation, shared development machines, disconnected updates
and long-lived installations restored from backups.

| Boundary | Assets crossing it | Assumption to verify |
| --- | --- | --- |
| Registry and CI to developer | Source, dependencies, release assets | The developer can verify origin and identify the exact build. |
| Workstation to runtime host | Models, configuration, trust stores, bundles | The host has an independently provisioned trust anchor and protected version state. |
| Application to robot interface | Commands and feedback | The integrator authenticates peers and handles stale or missing data. |
| Runtime to analysis tools | Logs, keyframes, incident exports | Access, retention, integrity checks and deletion are configured. |

Consider accidental misconfiguration, a compromised dependency or build
account, an unauthorized network peer and a local user able to replace files.
Review consequences for people, equipment, production and data. A verified
signature alone cannot establish that a motion or model is safe. Assess the
integrated machine and its independent safeguards separately.

## How to rate a risk

Estimate likelihood over the expected service life and the highest credible
impact. Multiply the two numbers. Score again after verifying the controls
enabled in the assessed configuration. Leave unknown values open.

| Score | Likelihood | Impact |
| --- | --- | --- |
| 1 | Rare, several exceptional conditions | Negligible disruption |
| 2 | Unlikely, privileged access required | Local recovery with little downtime |
| 3 | Plausible in normal use | Production interruption or limited disclosure |
| 4 | Likely under common conditions | Extended outage or serious data loss |
| 5 | Expected repeatedly | Potential injury, major damage or widespread compromise |

Suggested bands are 1–4 low, 5–9 medium, 10–16 high and 17–25 critical.
These are working priorities. Escalate possible injury or loss of command
integrity for human review regardless of score. Document why each rating fits.
An optional control only counts where enabled and tested.

## Risk register

All entries are open. Evidence links identify where to start verification.
Attach dated results from the assessed release before reducing a score.

### R-001 · Policy model substitution

A modified ONNX file could change commanded motion. A digest stored beside a
replaceable file can be replaced too. Verify a signature against a separately
trusted key before loading the model.

- **Initial estimate** — 3 × 5 = 15 if another account can write model files
  and policy output can influence physical motion. Confirm both assumptions.
- **Evidence** — [Policy tests](../../components/tasks/repose_policy_rl/src/tests.rs),
  especially `signed_model_is_verified_before_loading_and_read_is_bounded`.
- **Next action** — Identify every model entry point. In an isolated test,
  confirm that the selected production profile rejects a modified model and
  an untrusted signer before inference.
- **Residual risk** — TBD. A trusted signer could approve an unsuitable model.
- **Owner / due date / decision** — TBD / TBD / open.

### Other scenarios to review

Expand any row into a section like R-001 when documenting the decision.
All rows below have unassigned owners, dates and scores until reviewed.

| ID | Scenario and consequence | Existing control or evidence lead | Next action |
| --- | --- | --- | --- |
| R-002 | Changed configuration alters robot behavior | [Bundle verification](../../components/libs/repose_crypto/src/manifest.rs) | Confirm the application consumes the verified bytes and rejects mismatched configuration. |
| R-003 | A stolen signing key authorizes malicious releases | [Revocation and optional quorum](../../components/libs/repose_crypto/tests/integration.rs) | Record key custody, threshold and independence. Rehearse recovery with test keys. |
| R-004 | An affected dependency remains in an installed version | [Dependency scanning](../../.github/workflows/security-cra.yml) | Compare the actual shipped lockfile with current advisories and record exposure. |
| R-005 | Malformed input exhausts memory or delays startup | [Bounded reads](../../components/libs/repose_crypto/src/verification.rs) | Measure parser memory and time for ONNX, URDF and RON inputs within file limits. |
| R-006 | Deleted or changed logs obscure an incident | [Hash chains and checkpoints](../../components/libs/repose_crypto/src/hash_chain.rs) | Test truncation against an independently retained checkpoint. |
| R-007 | Restoring an old deployment reintroduces a fixed defect | [Bundle version floor](../../components/libs/repose_crypto/src/manifest.rs) | Verify the minimum accepted version survives restart and backup recovery. |
| R-008 | Compromised CI publishes altered artifacts | [Release workflow](../../.github/workflows/release.yml) | Review signing permissions and verify each distributed artifact against its provenance. |
| R-009 | Unauthorized or stale commands reach an actuator | Transport and application controls depend on the integration | Document supported transports and test peer identity, freshness and disconnect behavior in simulation. |
| R-010 | Shared incident data exposes proprietary operations | Host access policy TBD | List collected fields, minimize exports and verify retention, deletion and access restrictions. |
| R-011 | Repeated reconnects or excessive traffic disrupt adjacent systems | Deployment limits TBD | Measure traffic and recovery under simulated outages. Document rate limits. |
| R-012 | Unsafe initial settings or reset restore obsolete trust data | CLI defaults and host provisioning TBD | Test a clean install and recovery. Check permissions, disabled features and retained secrets. |

## New risk template

### R-XXX · Short title

- **Component, affected versions and deployment profile** — TBD
- **What could happen, under what conditions, and who is affected?** — TBD
- **Initial likelihood × impact and rationale** — TBD
- **Controls enabled by default and optional safeguards** — TBD
- **Test, release evidence, result and date** — TBD
- **Remaining exposure, residual score and rationale** — TBD
- **Treatment and next action** — TBD
- **Annex I references or reason for exclusion** — TBD
- **Owner, due date and tracking link** — TBD
- **Decision, reviewer, date and review trigger** — Open

## CRA review checklist

Use [Article 13 and Annex I of Regulation (EU) 2024/2847](https://eur-lex.europa.eu/eli/reg/2024/2847/oj/eng)
when assessing an in-scope distribution. These are review prompts. Replace
each open entry with applicability, rationale, implementation and evidence.
Explain any exclusion for the specific product and use case.

| Annex I | Review topic | Starting risks | Decision |
| --- | --- | --- | --- |
| I.1 | Security appropriate to exposure and service life | All | Open |
| I.2(a) | Known exploitable vulnerabilities | R-004 | Open |
| I.2(b) | Secure defaults and reset | R-012 | Open |
| I.2(c) | Updates, notification and user control | R-004, R-007 | Open |
| I.2(d) | Access controls and unauthorized access reporting | R-003, R-009 | Open |
| I.2(e) | Confidentiality in storage and transit | R-009, R-010 | Open |
| I.2(f) | Integrity and corruption reporting | R-001, R-002, R-006, R-008 | Open |
| I.2(g) | Data minimization | R-010 | Open |
| I.2(h) | Availability and recovery | R-005, R-011 | Open |
| I.2(i) | Impact on connected systems | R-011 | Open |
| I.2(j) | Minimize exposed interfaces | R-009, R-012 | Open |
| I.2(k) | Limit consequences of exploitation | R-003, R-005 | Open |
| I.2(l) | Security event recording and user control | R-006, R-010 | Open |
| I.2(m) | Secure removal and transfer of user data and settings | R-010, R-012 | Open |
| II.1–4 | Inventory, remediation, testing and disclosure of fixed vulnerabilities | R-004, R-008 | Open |
| II.5–8 | Coordinated disclosure, reporting contact and secure update delivery | R-003, R-004, R-007 | Open |

## Review history

Revisit after significant changes to interfaces, deployment assumptions,
commercial terms, dependencies or incidents, and throughout the support period.
Keep sensitive incident details in private records. Link sanitized evidence here.

| Date | Version | Reviewer | Decision and follow-up |
| --- | --- | --- | --- |
| 2026-12-13 | v0.11 draft | Pending | Initial scenarios recorded. Validate assumptions, assign owners and attach test results. |
