# Migrating to Repose 0.11

Update all Repose crate dependencies together.

## repose-safety: operational guardrails

`CuSafetyShieldTask` closes several ways an unsafe setpoint could pass. Most
RON configs need no change; the shield is simply stricter.

| Before | After |
|---|---|
| `CuSafetyShieldParams { .. }` written out in full | add the new fields, or end with `..Default::default()` |
| exhaustive `match` on `CuSafetyVerdict` | add `HeldRobotFault` and `HeldLatched` |
| exhaustive `match` on `CuSafetyWitness` | add `EmergencyStop` and `RobotFault { code }` |

New config keys (all optional):

```ron
config: {
    "chain": "igus_rebel",
    "collision_model": "igus_rebel",
    "cycle_period": 0.01,            // control period: enables finite-difference velocity checks
    "max_joint_acceleration": 10.0,  // rad/s² (revolute) or m/s² (prismatic), every joint
    "sweep_resolution": 0.05,        // default; `None` checks only segment endpoints
    "hold_release": "automatic",     // or "on_idle" / "manual"
}
```

Behavior changes to expect:

- **Velocity used for `max_tcp_speed` and `braking_horizon`.** The shield takes
  the largest of the commanded, measured (`CuJointStatePayload::velocities`),
  and finite-difference velocities. A robot still coasting toward an obstacle
  is now held even when the setpoint commands zero velocity.
- **Swept checks.** The segment from the last accepted configuration to the
  setpoint, and the braking segment `q -> q + v * braking_horizon`, are checked
  every `sweep_resolution` instead of only at their endpoints. A single-cycle
  step longer than `64 * sweep_resolution` (3.2 rad at the default) is held as
  `HeldJointLimits`. Set `"sweep_resolution": None` for the old endpoint-only
  behavior.
- **Robot faults.** `EmergencyStop` or `Fault(code)` in the measured state
  yields `HeldRobotFault` with a non-motion `Idle` setpoint at the measured
  positions. After recovery the shield re-anchors on the measured state.
- **Latched holds.** With `"hold_release": "on_idle"` a hold persists until
  upstream stops requesting motion (no setpoint, `Idle`, or
  `ErrorEmptyTrajectory`). With `"manual"` it persists until the application
  calls `CuSafetyShieldTask::reset_hold()`. While latched the verdict is
  `HeldLatched` with the witness of the violation that engaged the latch.
- **Idle setpoints.** `Idle` / `ErrorEmptyTrajectory` setpoints leave the
  shield with zero velocity and acceleration. Non-finite or wrong-unit values
  are replaced by the last safe configuration and reported as
  `HeldJointLimits`.
- **`require_scene`.** A missing scene now reports `HeldMissingScene` on every
  cycle, including idle ones. The output still carries no motion.

Keyframes of `CuSafetyShieldTask` recorded by 0.10 do not thaw in 0.11: the
frozen state now includes the latch. Message logs still decode. Replay from
the start of a log instead of from a keyframe.

## Controller fault handling

A controller that reports `Fault` stays in that state across idle cycles,
mode changes, and replay. This includes an empty trajectory sent to cancel
the follower. Arrange for the application to call `controller.reset_fault()`
after resolving the fault and replacing any unwanted setpoint. The next
cycle checks its inputs again. A continuing fault can immediately latch again.

Add `max_effort: None` to exhaustive `CuControllerParams` literals to retain
the previous unlimited output. Literals using `..Default::default()` and RON
configs that omit the key already use that setting. For a symmetric limit,
use `max_effort: Some(4.0)` in Rust or `"max_effort": 4.0` in RON. This
example caps each joint at ±4 N·m for revolute joints or ±4 N for prismatic
joints. The cap applies to the combined feedback and feedforward command
and to gravity compensation plus damping during a hold or fault.

Regenerate controller keyframes before replay. The controller now saves the
effort limit after its rate limiter history. Joint command payloads retain
their existing encoding.

## Post-quantum model provenance, trust anchors, and deployment bundles

`repose-policy-rl` and `repose-incident` now build on the shared `repose-crypto`
crate (`repose::crypto`):

- Replace legacy numeric FNV `model_hash` pins with 96-character SHA-384 hex
  digests (`CuSha384Digest` / `CuModelHash`).
- Set `model_verification` explicitly (`"hash_only"` default, `"ed25519"`, or
  `"hybrid_required"` for Ed25519 + NIST FIPS 204 ML-DSA-65).
- `CuModelIdentity` is now `repose_crypto::CuArtifactIdentity` and adds
  `signer_key_id: Option<CuKeyId>`.
- For production deployments, avoid relying on verification keys embedded inside
  untrusted RON files: provision a pinned root anchor and root-signed
  `CuSignedTrustStore`, assemble a signed `deployment/` bundle with
  `repose-crypto bundle-sign` (or `CuDeploymentBundleBuilder`), verify it at
  startup with `CuVerifiedDeploymentBundle::verify`, and construct tasks via
  `CuPolicyTask::from_verified_bundle`, `CuChunkPolicyTask::from_verified_bundle`,
  and `CuRobotDescription::from_verified_bundle_srdf` / `_urdf`.
- `CuIncidentSummary` and `CuCheckpointDiff` carry optional deployment
  provenance digests (`bundle_digest`, `config_digest`,
  `robot_description_digest`, `build_digest`, `log_chain_head`,
  `model_signer_key_id`) and can be hybrid-signed and verified via `.sign(...)`
  and `::verify_signed(...)`.
- Policy actions, chunks, keyframes, and incident samples have new encodings;
  regenerate logs and keyframes for 0.11.
