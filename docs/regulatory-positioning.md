# Regulatory Positioning & Responsibility Boundary

This document defines where **Repose** sits inside a regulated European robotics cell and allocates technical responsibilities across the **OEM / System Integrator**, the **Certified Hardware Safety System (Safety PLC / OEM Safety Controller)**, and **Repose** under:

- **EU Machinery Regulation (EU) 2023/1230** — fully applicable **20 January 2027**
- **EU AI Act (Regulation (EU) 2024/1689)** — Annex III high-risk obligations from August 2026; **Annex I machinery safety-component high-risk obligations from 2 August 2027**
- **EU Cyber Resilience Act (CRA, Regulation (EU) 2024/2847)** — Article 14 vulnerability/incident reporting from **11 September 2026**; full Annex I essential requirements from **11 December 2027**

> **Architectural boundary:** Repose is **not** a safety PLC, **not** a hardware safety controller, and **not** a certified functional-safety component (ISO 13849-1 PL d/e, IEC 61508 SIL 2/3, or Machinery Regulation Annex I safety component). Every physical deployment must retain a certified OEM robot safety controller and/or external safety PLC owning all functional-safety functions.

---

## 1. Three-Layer Cell Architecture

Repose sits **above** the certified hardware safety boundary as the deterministic motion-control, operational AI-supervision, and auditability software layer:

```text
┌─────────────────────────────────────────────────────────────────────────┐
│ Layer 3: Governance, Compliance Evidence & Release Gating               │
│   Annex IV technical file · CRA SBOM / CVE handling · fleet triage      │
│   Counterfactual checkpoint gating (repose-incident) · immutable store  │
└───────────────────────────────────▲─────────────────────────────────────┘
                                    │ logs, manifests, digests
┌───────────────────────────────────┴─────────────────────────────────────┐
│ Layer 2: Repose (Deterministic Motion, Operational Supervision & Logs)  │
│   Kinematics · collision · planning · trajectories · CuControllerTask   │
│   Learned policy execution (repose-policy-rl) + Simplex mux handover    │
│   Operational guardrail (CuSafetyShieldTask — non-safety-rated)         │
│   Deterministic Copper (cu29) execution & replayable flight logs        │
└───────────────────────────────────▲─────────────────────────────────────┘
                                    │ non-safety motion commands & status
═══════════════════════ CERTIFIED SAFETY BOUNDARY ═════════════════════════
                                    │
┌───────────────────────────────────┴─────────────────────────────────────┐
│ Layer 1: Certified Hardware Safety System (OUTSIDE REPOSE)              │
│   OEM Robot Safety Controller / Category 3 PL d Safety PLC              │
│   STO · SS1 · SLS · physical E-stop · light curtains · safety zones     │
│   Dual-channel OSSD I/O · manual reset interlocks · torque cut-off      │
└─────────────────────────────────────────────────────────────────────────┘
```

### Why this boundary matters

1. **No safety-PLC replacement burden:** Industrial customers already procure certified hardware safety controllers (e.g., OEM robot safety boards, Pilz/Siemens safety PLCs, certified light curtains). Functional-safety certification (Category 3 / PL d / SIL 2) belongs in dedicated dual-channel hardware, not in a general-purpose motion and AI stack.
2. **Operational compliance edge where safety PLCs stop:** A hardware safety PLC protects people by cutting power *after* a limit is breached. It causes costly unplanned stops, cannot contain or gracefully hand back learned policies before tripping hardware limits, cannot replay control cycles deterministically, and does not generate EU AI Act record-keeping, root-cause blame, counterfactual regression gates, or CRA software supply-chain evidence.
3. **Clear legal classification:** Keeping functional safety strictly in Layer 1 prevents ordinary non-safety motion software from inadvertently taking on safety-component liability while giving integrators and OEMs the deterministic, inspectable, and auditable software evidence their compliance files require.

### Terminology: operational guardrail vs. functional safety

The `repose-safety` crate (`CuSafetyShieldTask`) is a **software operational guardrail**. Its job is to filter commanded setpoints against kinematic limits, obstacle clearance, TCP workspace fences, speed caps, and braking lookahead in order to contain misbehaving planners or policies, prevent nuisance trips of the hardware safety controller, and emit structured per-cycle audit telemetry (`CuSafetyReport`). It is **not** a safety-rated function under ISO 13849-1, ISO 10218-1/2, or IEC 61508 and must never be used as the sole means of human protection.

---

## 2. Responsibility Matrix

### 2.1 EU Machinery Regulation (EU) 2023/1230 (applicable 20 Jan 2027)

| Clause / Obligation | OEM / System Integrator | Hardware Safety PLC / OEM Safety Controller | Repose (Layer 2 & 3 Software) | Repose Status |
|---|---|---|---|---|
| **Risk assessment, CE marking & Declaration of Conformity** (Art. 10, Annex III General Principles, Annex V) | Owns cell-level ISO 12100 risk assessment, ISO 10218-2 integration, CE marking, and Notified Body engagement where applicable | Supplies certified safety-function ratings (PL d / SIL 2, PFH_D, MTTF_D) | Supplies software architecture documentation, deterministic test artifacts, and operational telemetry inputs to the technical file | Partial — positioning documented here; formal customer Annex IV templates planned |
| **Hardware safety functions, E-stop, STO/SS1/SLS & manual reset** (Annex III §1.2.1, §1.2.3, §1.2.4) | Designs and validates physical safeguarding, E-stop circuits, and manual reset buttons | Enforces STO, SS1, SLS, safe torque cut-off, stop priority, and non-auto-restart after E-stop | Respects hardware stop state (`CuRobotStatus`), transitions to operational hold, and avoids nuisance hardware trips via `CuSafetyShieldTask` | Gaps tracked — latched operational holds, `EmergencyStop` non-auto-resume, and `CuSessionTracker` stop preemption in progress |
| **Operating mode selection** (Manual / Reduced Speed / Auto, Annex III §1.2.5) | Installs mode selector switch and defines per-mode operational limits | Enforces hardware SLS / enabling-device interlocks in manual/teach modes | Applies mode-appropriate speed/workspace profiles once surfaced through `repose-robot-interface` | Planned — operating-mode contract not yet in `repose-robot-interface` |
| **Control system reliability & deterministic behavior** (Annex III §1.2.1) | Validates end-to-end cell timing, hardware-in-the-loop (HIL) behavior, and real-time OS (`PREEMPT_RT`) configuration | Guarantees deterministic fail-safe cut-off within certified hardware reaction time | Provides zero-`unsafe`, `no_std`, allocation-free hot-path control primitives, pure-Rust `libm`, seeded `ChaCha8` (`CuRng`), and typed SI units | Shipped in core; expanding release-mode determinism, fixed-size versioned keyframes, and `CuSceneRevision` contract |
| **Protection against corruption & software identification** (Annex III §1.1.9, §1.2.1) | Controls physical/network access to the cell controller and deployment configuration | Protects safety PLC firmware/parameters with safety checksums and physical/credential locks | Records software version, RON config digest, and tamper-evident logs | Planned — signed tags/configs, log hash-chaining, and config/version digests in logs |
| **Technical documentation & log evidence** (Annex IV) | Compiles and retains the cell technical file for 10 years | Provides OEM safety manuals and test certificates | Exports structured Copper flight logs, incident manifests, and verification reports | Partial — Copper logging & `repose-incident` JSON exist; schema versioning, UTC anchors, and tamper-evidence planned |

### 2.2 EU AI Act (Regulation (EU) 2024/1689) (Annex I high-risk: 2 Aug 2027)

| Article / Obligation | OEM / System Integrator / Deployer | Hardware Safety PLC / OEM Safety Controller | Repose (Layer 2 & 3 Software) | Repose Status |
|---|---|---|---|---|
| **High-Risk classification & conformity assessment** (Art. 6, Annex I) | Determines whether the AI system is a safety component or covered product and completes conformity assessment | Keeps primary functional safety outside the AI path (preventing learned models from serving as safety functions) | Enforces architectural separation between learned policies (`repose-policy-rl`), operational guardrails (`repose-safety`), and classical fallback (`CuAuditedSetpointMuxTask`) | Partial — primitives shipped; closed-loop shield-to-mux fallback and real ONNX Simplex reference app in progress |
| **Risk management & runtime guardrails** (Art. 9) | Defines operational design domain (ODD), hazard tolerances, and acceptance thresholds | Enforces hard physical envelope independent of AI output | Enforces observation/action bounds, step/workspace/collision guardrails, and bumpless fallback to classical trajectories | Partial — scalar bounds & shield shipped; non-bypassable velocity/braking checks, per-feature OOD envelopes, and chatter detection planned |
| **Data & model governance / provenance** (Art. 10) | Owns training datasets, bias/coverage evaluation, and model approval workflow | Not applicable | Verifies ONNX model cryptographic digest & metadata at startup and records model identity in runtime logs | Gaps tracked — currently optional FNV-1a-64 (unlogged); migrating to mandatory/logged SHA-256 (+ optional signature) |
| **Technical documentation & transparency** (Arts. 11, 13, Annex IV) | Authors system-level Annex IV file and operator instructions for use | Supplies hardware safety limits and stopping curves | Supplies deterministic replay traces, guardrail configuration specs, and structured incident/diff reports | Planned — Annex IV documentation templates and model-card metadata ingestion |
| **Automatic record-keeping & retention** (Arts. 12, 19) | Provisions storage, backup, and ≥6-month retention policy (Art. 19) for operational logs | Logs safety-PLC fault trips independently | Records per-cycle Copper logs (`.copper`), incident windows (`CuIncidentRecord`), blame attribution (`CuIncidentBlame`), and checkpoint diffs (`CuCheckpointDiff`) | Partial — recording & offline triage shipped; fixing blame misattribution, adding UTC/PTP epoch anchors, schema versions, and cryptographic integrity |
| **Human oversight & stop/override** (Art. 14) | Trains operators, defines escalation procedures, and wires physical stop/override controls | Guarantees physical E-stop and enabling-device authority at all times | Provides explicit software operator-override/hold states and manual-reset latches before resuming AI control | Planned — operator override hook and latched manual-reset handover |
| **Accuracy, robustness & regression gating** (Art. 15) | Sets task accuracy KPIs and validates policies in simulation and on target hardware | Bounds physical consequence of any policy error | Provides `CuCheckpointDiff` counterfactual gating, deterministic simulation replay, and bounded ONNX runtime integration | Partial — `CuCheckpointDiff` shipped; tightening gate invariants, adding inference deadline watchdog, and real multi-layer ONNX determinism tests |

### 2.3 EU Cyber Resilience Act (Regulation (EU) 2024/2847) (Art. 14: 11 Sept 2026; full: 11 Dec 2027)

| Requirement | OEM / System Integrator | Hardware Safety PLC / OEM Safety Controller | Repose (Layer 2 & 3 Software) | Repose Status |
|---|---|---|---|---|
| **Memory safety & secure-by-default engineering** (Annex I Part I) | Hardens host OS, firewall, network segmentation (IEC 62443), and physical ports | Runs vendor-hardened safety firmware on isolated safety bus | Pure Rust core with zero `unsafe` across all 14 workspace crates and `repose-cli`, strict `#[serde(deny_unknown_fields)]`, XXE-safe XML parsing, bounded framing | Shipped in core; enforcing workspace `#![forbid(unsafe_code)]`, fixing `CuTrajectoryPayload` decode bound and `repose-mujoco-sim` DoS/`thaw()` bugs |
| **Authentication, encryption & access control** (Annex I Part I(2)(d)-(f)) | Manages factory PKI, network isolation, operator accounts, and role-based access | Enforces hardware safety authentication / password locks | Adds authenticated/encrypted transport options (mTLS) and operator/session provenance on bridge contracts | Planned — current sim/interface bridges are plaintext/unauthenticated |
| **Software, model & log integrity** (Annex I Part I(2)(f),(l)) | Verifies deployed binary/config/model signatures on target cells | Verifies signed safety-PLC project checksums | Signs release tags/artifacts (SLSA/Sigstore), verifies SHA-256 model digests, and hash-chains/signs audit logs | Planned — tags/releases/logs currently unsigned |
| **SBOM & supply-chain security** (Art. 13, Annex I Part II(1)) | Aggregates component SBOMs into product-level SBOM for the delivered machine | Provides vendor firmware SBOM | Emits CycloneDX/SPDX SBOMs per release, tracks lockfiles for binaries/releases, runs `cargo-deny`/`cargo-audit` in CI, pins CI actions and CLI templates | Planned — permissive `Apache-2.0` runtime deps today; SBOM, `cargo-deny`, `cargo-audit`, SHA-pinned CI, and pinned CLI templates in progress |
| **Vulnerability handling, CVD & ENISA/CSIRT reporting** (Art. 14, Annex I Part II) | Operates product-level PSIRT and reports actively exploited vulnerabilities on the delivered machine within 24h / 72h | Vendor handles safety-PLC CVEs | Publishes `SECURITY.md`, coordinated vulnerability disclosure process, security advisories, and CVE/patch notifications for supported releases | Planned — `SECURITY.md`, CVD/ENISA SOP, and declared support/EOL policy not yet published |
| **Support period & security updates** (Art. 13(8), Annex II) | Defines machine support lifecycle and deploys validated patches during maintenance windows | Applies vendor safety firmware updates per safety validation rules | Publishes explicit support period, SemVer upgrade guarantees (`v1.0.0+`), and signed patch releases | Planned — currently pre-1.0 (`v0.10.0`); formal LTS/support policy planned for `v1.0.0` |

---

## 3. Summary: Shipped Today vs. Compliance Roadmap

### Verified foundations shipped today (`v0.10.0`)

- **Memory & panic safety:** Zero `unsafe` in production code across all 14 workspace crates and `tools/repose-cli`; zero `.unwrap()`, `.expect()`, or `panic!` in audited runtime crates.
- **Deterministic real-time core:** `#![cfg_attr(not(feature = "std"), no_std)]`, compile-time const-generic capacities, in-place `&mut` outputs, pure-Rust `libm` math, per-job seeded `ChaCha8` (`CuRng`), and typed SI units (`cu29::units`).
- **Auditable building blocks:** `CuSafetyShieldTask` with `CuSafetyReport`, `CuAuditedSetpointMuxTask` with `CuSetpointMuxReport`, `CuPlanningScene` with monotonic `CuSceneRevision`, `CuControllerTask`, `repose-policy-rl`, and `repose-incident`.
- **Clean runtime licensing:** `Apache-2.0` across workspace crates with permissive runtime dependencies.

### Required before regulated EU production deployment

1. **Operational guardrail & control hardening:** Non-bypassable velocity/braking checks in `CuSafetyShieldTask`, latched operational holds with explicit reset, `EmergencyStop` non-auto-resume, `CuSessionTracker` stop preemption, `max_effort` torque saturation, `CuSceneRevision` execution contract, and fixed-size versioned `Freezable` keyframes.
2. **Real AI auditability:** Real multi-layer ONNX policy Simplex demo, mandatory/logged SHA-256 model digests, `repose-incident` root-cause attribution fixes, UTC/PTP epoch anchors, schema versions, cryptographic hash-chaining/signing on logs and manifests, and Annex IV documentation templates.
3. **CRA supply-chain & security operations:** `SECURITY.md` + CVD/ENISA 24h/72h SOP, declared support/EOL period, CycloneDX/SPDX SBOMs, `cargo-deny` + `cargo-audit`, SHA-pinned CI workflows, signed release tags/SLSA provenance, mTLS/auth on bridge contracts, and expanded fuzzing with SARIF upload.
4. **Physical hardware validation:** End-to-end validation on physical industrial arms with identified inertial models and `PREEMPT_RT` Linux latency/WCET measurements.

---

## 4. Non-Legal Disclaimer

This document describes Repose's technical architecture, engineering boundaries, and compliance-enabling capabilities. It is **not** legal advice and does not constitute a conformity assessment, EC/EU type-examination, or CE marking. Legal classification under Regulation (EU) 2023/1230, Regulation (EU) 2024/1689, and Regulation (EU) 2024/2847 depends on the complete integrated machine and its intended use, and remains the responsibility of the machinery manufacturer, system integrator, and their Notified Body.
