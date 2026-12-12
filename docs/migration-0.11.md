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
