//! Unit tests for [`CuActionChunkTask`] and [`CuActionChunkParams`].

use super::CuActionChunkMode;
use super::CuActionChunkParams;
use super::CuActionChunkTask;
use crate::CuCartesianActionParams;
use crate::CuCartesianActionTask;
use crate::CuJointActionKind;
use crate::CuJointActionParams;
use crate::CuJointActionTask;
use crate::payload::CuPolicyAction;
use crate::payload::CuPolicyActionChunk;
use crate::payload::CuPolicyStatus;
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::AngularVelocity;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Time;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use repose_kinematics::CuChainSpec;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::CuRobotPreset;
use repose_kinematics::CuRobotStatus;
use repose_trajectory::CuFollowStatus;

fn step<const H: usize, const ACT: usize>(
    task: &mut CuActionChunkTask<H, ACT>,
    chunk: Option<CuPolicyActionChunk<H, ACT>>,
) -> CuPolicyAction<ACT> {
    let (ctx, _clock) = CuContext::new_mock_clock();
    let mut msg = CuMsg::new(chunk);
    msg.tov = Tov::Time(CuTime::from_nanos(123_456));
    let mut out = CuMsg::<CuPolicyAction<ACT>>::default();
    task.process(&ctx, &msg, &mut out).unwrap();
    assert_eq!(out.tov, Tov::Time(CuTime::from_nanos(123_456)));
    out.payload().unwrap().clone()
}

fn fresh<const H: usize, const ACT: usize>(
    values: [[f32; ACT]; H],
) -> Option<CuPolicyActionChunk<H, ACT>> {
    Some(CuPolicyActionChunk {
        model_identity: None,
        values,
        status: CuPolicyStatus::Fresh,
    })
}

#[test]
fn act_temporal_ensembling_matches_reference_matrix_exactly() {
    // Verify online ring-buffer accumulation against ACT's explicit
    // `all_time_actions[t, t:t+H]` history table for H = 4, ACT = 2 across
    // dense, sparse, and draining steps.
    const H: usize = 4;
    const STEPS: usize = 9;
    let decay = 0.25f64;

    let mut task = CuActionChunkTask::<H, 2>::from_params(CuActionChunkParams {
        mode: CuActionChunkMode::TemporalEnsemble { decay },
        ..CuActionChunkParams::default()
    })
    .unwrap();

    let arrivals: [Option<[[f32; 2]; H]>; STEPS] = [
        Some([[1.0, -1.0], [2.0, -2.0], [3.0, -3.0], [4.0, -4.0]]),
        Some([[2.5, -1.5], [3.5, -2.5], [4.5, -3.5], [5.5, -4.5]]),
        None, // sparse gap: no new chunk at t = 2
        Some([[4.2, -3.2], [5.2, -4.2], [6.2, -5.2], [7.2, -6.2]]),
        Some([[6.0, -5.0], [7.0, -6.0], [8.0, -7.0], [9.0, -8.0]]),
        None,
        None,
        None,
        None, // drains past horizon at t = 8
    ];

    // Reference table: populated[gen_t][target_t]
    let mut table = [[[0.0f64; 2]; STEPS + H]; STEPS];
    let mut populated = [[false; STEPS + H]; STEPS];

    for t in 0..STEPS {
        let chunk = arrivals[t].and_then(fresh);
        if let Some(raw) = arrivals[t] {
            for s in 0..H {
                table[t][t + s] = raw[s].map(f64::from);
                populated[t][t + s] = true;
            }
        }
        let actual = step(&mut task, chunk);

        let mut preds: Vec<[f64; 2]> = Vec::new();
        for gen_t in 0..=t {
            if populated[gen_t][t] {
                preds.push(table[gen_t][t]);
            }
        }
        if preds.is_empty() {
            assert_eq!(actual.status, CuPolicyStatus::Idle);
            assert_eq!(actual.values, [0.0, 0.0]);
        } else {
            assert_eq!(actual.status, CuPolicyStatus::Fresh);
            let weights: Vec<f64> = (0..preds.len())
                .map(|i| (-decay * (i as f64)).exp())
                .collect();
            let w_sum: f64 = weights.iter().sum();
            for d in 0..2 {
                let expected = (preds
                    .iter()
                    .zip(weights.iter())
                    .map(|(p, w)| p[d] * w)
                    .sum::<f64>()
                    / w_sum) as f32;
                assert!(
                    (actual.values[d] - expected).abs() <= 1e-6,
                    "step {t} dim {d}: actual {} vs expected {expected}",
                    actual.values[d]
                );
            }
        }
    }
}

#[test]
fn decay_sign_orders_older_vs_newer_predictions() {
    let older = fresh([[0.0], [0.0]]);
    let newer = fresh([[10.0], [10.0]]);

    let run_pair = |decay: f64| -> f32 {
        let mut task = CuActionChunkTask::<2, 1>::from_params(CuActionChunkParams {
            mode: CuActionChunkMode::TemporalEnsemble { decay },
            ..CuActionChunkParams::default()
        })
        .unwrap();
        let _ = step(&mut task, older.clone());
        step(&mut task, newer.clone()).values[0]
    };

    let favor_old = run_pair(1.0);
    let uniform = run_pair(0.0);
    let favor_new = run_pair(-1.0);
    assert!((uniform - 5.0).abs() < 1e-6);
    assert!(favor_old < uniform, "{favor_old} should be < {uniform}");
    assert!(favor_new > uniform, "{favor_new} should be > {uniform}");
}

#[test]
fn replace_mode_discards_old_tail_and_respects_execution_horizon() {
    let mut task = CuActionChunkTask::<4, 1>::from_params(CuActionChunkParams {
        mode: CuActionChunkMode::Replace,
        step_decimation: 1,
        execution_horizon: Some(2),
    })
    .unwrap();

    // Execute 1 step of chunk A, then replace with chunk B before exhaustion.
    assert_eq!(
        step(&mut task, fresh([[1.0], [2.0], [3.0], [4.0]])),
        CuPolicyAction {
            model_identity: None,
            values: [1.0],
            status: CuPolicyStatus::Fresh
        }
    );
    assert_eq!(
        step(&mut task, fresh([[10.0], [20.0], [30.0], [40.0]])),
        CuPolicyAction {
            model_identity: None,
            values: [10.0],
            status: CuPolicyStatus::Fresh
        }
    );
    // Step 2 of chunk B executes (Held upstream == no new chunk).
    let held = Some(CuPolicyActionChunk {
        model_identity: None,
        values: [[99.0]; 4],
        status: CuPolicyStatus::Held,
    });
    assert_eq!(
        step(&mut task, held),
        CuPolicyAction {
            model_identity: None,
            values: [20.0],
            status: CuPolicyStatus::Fresh
        }
    );
    // Step 3 of chunk B is blocked by execution_horizon = 2 -> Idle starvation!
    assert_eq!(
        step(&mut task, None),
        CuPolicyAction {
            model_identity: None,
            values: [0.0],
            status: CuPolicyStatus::Idle
        }
    );
    // A later chunk resumes cleanly.
    assert_eq!(
        step(&mut task, fresh([[7.0], [8.0], [9.0], [10.0]])),
        CuPolicyAction {
            model_identity: None,
            values: [7.0],
            status: CuPolicyStatus::Fresh
        }
    );
}

#[test]
fn step_decimation_holds_between_steps_with_cartesian_and_joint_deltas() {
    // 3 control cycles per chunk step: cycle 0 is Fresh (applies delta),
    // cycles 1 and 2 are Held (downstream delta tasks hold target without
    // re-applying the delta!).
    let mut chunker = CuActionChunkTask::<2, 6>::from_params(CuActionChunkParams {
        mode: CuActionChunkMode::Replace,
        step_decimation: 3,
        execution_horizon: None,
    })
    .unwrap();

    let mut joint_task = CuJointActionTask::<6, 6>::from_params(CuJointActionParams {
        chain: Some(CuChainSpec::Preset(CuRobotPreset::IgusRebel)),
        kind: CuJointActionKind::PositionDelta,
        scale: [0.1; 6],
        ..CuJointActionParams::default()
    })
    .unwrap();

    let mut cart_task = CuCartesianActionTask::<6, 6>::from_params(CuCartesianActionParams {
        chain: Some(CuChainSpec::Preset(CuRobotPreset::IgusRebel)),
        period: Some(Time::new::<second>(0.06)),
        translation_scale: Length::new::<meter>(0.01),
        rotation_scale: Angle::new::<radian>(0.05),
        ..CuCartesianActionParams::default()
    })
    .unwrap();

    let state = CuMsg::new(Some(CuJointStatePayload::<6> {
        status: CuRobotStatus::Ready,
        positions: [0.0, 0.4, 0.8, 0.0, 0.6, 0.0]
            .map(|r| CuJointPosition::Revolute(Angle::new::<radian>(r))),
        velocities: [CuJointVelocity::Revolute(AngularVelocity::new::<radian_per_second>(0.0)); 6],
    }));
    let (ctx, _clock) = CuContext::new_mock_clock();

    let incoming = fresh([
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ]);
    let mut statuses = Vec::new();
    let mut joint0_targets = Vec::new();
    let mut cart_targets = Vec::new();

    for cycle in 0..7 {
        let action = step(
            &mut chunker,
            if cycle == 0 { incoming.clone() } else { None },
        );
        statuses.push(action.status);
        let act_msg = CuMsg::new(Some(action));

        let mut j_out = (CuMsg::default(), CuMsg::default());
        joint_task
            .process(&ctx, &(&act_msg, &state), &mut j_out)
            .unwrap();
        joint0_targets.push((
            j_out.0.payload().unwrap().status,
            j_out.0.payload().unwrap().positions[0].si_value(),
        ));

        let mut c_out = (CuMsg::default(), CuMsg::default());
        cart_task
            .process(&ctx, &(&act_msg, &state), &mut c_out)
            .unwrap();
        cart_targets.push((
            c_out.0.payload().unwrap().status,
            c_out.0.payload().unwrap().positions,
        ));
    }

    use CuPolicyStatus::{Fresh, Held, Idle};
    assert_eq!(statuses, vec![Fresh, Held, Held, Fresh, Held, Held, Idle]);
    // Joint 0 target on cycles 0, 1, 2 is +0.1 rad (held, NOT +0.2/+0.3!),
    // on cycles 3, 4, 5 is +0.2 rad, and on cycle 6 (Idle) holds measured 0.0.
    for c in 0..3 {
        assert_eq!(joint0_targets[c].0, CuFollowStatus::Running);
        assert!((joint0_targets[c].1 - 0.1).abs() < 1e-12);
        assert_eq!(cart_targets[c].0, CuFollowStatus::Running);
        assert_eq!(cart_targets[c].1, cart_targets[0].1);
    }
    for c in 3..6 {
        assert_eq!(joint0_targets[c].0, CuFollowStatus::Running);
        assert!((joint0_targets[c].1 - 0.2).abs() < 1e-12);
        assert_eq!(cart_targets[c].0, CuFollowStatus::Running);
        assert_eq!(cart_targets[c].1, cart_targets[3].1);
    }
    assert_eq!(joint0_targets[6].0, CuFollowStatus::Idle);
    assert!((joint0_targets[6].1 - 0.0).abs() < 1e-12);
    assert_eq!(cart_targets[6].0, CuFollowStatus::Idle);
}

#[test]
fn fault_and_idle_flush_buffered_horizon_immediately() {
    let mut task = CuActionChunkTask::<3, 2>::from_params(CuActionChunkParams::default()).unwrap();

    assert_eq!(
        step(&mut task, fresh([[1.0, 2.0], [3.0, 4.0], [5.0, 6.0]])).status,
        CuPolicyStatus::Fresh
    );
    // Non-finite value in a future step of a new chunk faults immediately,
    // clears the buffer, and stays latched across None / Held cycles.
    assert_eq!(
        step(&mut task, fresh([[1.0, 2.0], [3.0, 4.0], [f32::NAN, 6.0]])),
        CuPolicyAction {
            model_identity: None,
            values: [0.0, 0.0],
            status: CuPolicyStatus::Fault
        }
    );
    assert_eq!(step(&mut task, None).status, CuPolicyStatus::Fault);
    assert_eq!(
        step(
            &mut task,
            Some(CuPolicyActionChunk {
                model_identity: None,
                values: [[0.0; 2]; 3],
                status: CuPolicyStatus::Held
            })
        )
        .status,
        CuPolicyStatus::Fault
    );

    // Explicit Idle clears the latched fault.
    assert_eq!(
        step(
            &mut task,
            Some(CuPolicyActionChunk {
                model_identity: None,
                values: [[0.0; 2]; 3],
                status: CuPolicyStatus::Idle
            })
        ),
        CuPolicyAction {
            model_identity: None,
            values: [0.0, 0.0],
            status: CuPolicyStatus::Idle
        }
    );
    assert_eq!(step(&mut task, None).status, CuPolicyStatus::Idle);

    // Upstream Idle mid-chunk flushes remaining buffered steps on the spot.
    assert_eq!(
        step(&mut task, fresh([[1.0, 2.0], [3.0, 4.0], [5.0, 6.0]])).values,
        [1.0, 2.0]
    );
    assert_eq!(
        step(
            &mut task,
            Some(CuPolicyActionChunk {
                model_identity: None,
                values: [[0.0; 2]; 3],
                status: CuPolicyStatus::Idle
            })
        )
        .status,
        CuPolicyStatus::Idle
    );
    assert_eq!(step(&mut task, None).status, CuPolicyStatus::Idle);
}

#[test]
fn freezable_round_trips_mid_ensemble_and_mid_step() {
    let params = CuActionChunkParams {
        mode: CuActionChunkMode::TemporalEnsemble { decay: 0.05 },
        step_decimation: 2,
        execution_horizon: Some(3),
    };
    let mut live = CuActionChunkTask::<4, 2>::from_params(params).unwrap();

    let _ = step(
        &mut live,
        fresh([[1.0, 2.0], [3.0, 4.0], [5.0, 6.0], [7.0, 8.0]]),
    );
    let _ = step(&mut live, None); // completes step 0
    let _ = step(
        &mut live,
        fresh([[2.0, 3.0], [4.0, 5.0], [6.0, 7.0], [8.0, 9.0]]),
    ); // mid-step (step_cycle == 1) with overlapping ensemble weights!

    let mut buf = [0u8; 512];
    let mut enc = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut buf),
        bincode::config::standard(),
    );
    live.freeze(&mut enc).unwrap();
    let written = enc.into_writer().bytes_written();

    let mut restored = CuActionChunkTask::<4, 2>::from_params(params).unwrap();
    let mut dec = bincode::de::DecoderImpl::new(
        bincode::de::read::SliceReader::new(&buf[..written]),
        bincode::config::standard(),
        (),
    );
    restored.thaw(&mut dec).unwrap();

    for _ in 0..8 {
        assert_eq!(step(&mut live, None), step(&mut restored, None));
    }
}

#[test]
fn invalid_params_and_capacities_are_rejected() {
    assert!(CuActionChunkTask::<0, 2>::from_params(CuActionChunkParams::default()).is_err());
    assert!(CuActionChunkTask::<2, 0>::from_params(CuActionChunkParams::default()).is_err());
    for bad in [
        CuActionChunkParams {
            step_decimation: 0,
            ..CuActionChunkParams::default()
        },
        CuActionChunkParams {
            execution_horizon: Some(0),
            ..CuActionChunkParams::default()
        },
        CuActionChunkParams {
            execution_horizon: Some(5),
            ..CuActionChunkParams::default()
        },
        CuActionChunkParams {
            mode: CuActionChunkMode::TemporalEnsemble { decay: f64::NAN },
            ..CuActionChunkParams::default()
        },
        CuActionChunkParams {
            mode: CuActionChunkMode::TemporalEnsemble { decay: -1000.0 },
            ..CuActionChunkParams::default()
        },
    ] {
        assert!(
            CuActionChunkTask::<4, 2>::from_params(bad).is_err(),
            "{bad:?}"
        );
    }
}

#[test]
fn params_read_from_ron_and_reject_typos() {
    let cfg: ComponentConfig = ron::from_str(
        r#"#![enable(unwrap_newtypes)] {
            "mode": {"temporal_ensemble": {"decay": 0.02}},
            "step_decimation": 4,
            "execution_horizon": 8,
        }"#,
    )
    .unwrap();
    let task = CuActionChunkTask::<16, 7>::new(Some(&cfg), ()).unwrap();
    assert_eq!(
        task.params(),
        &CuActionChunkParams {
            mode: CuActionChunkMode::TemporalEnsemble { decay: 0.02 },
            step_decimation: 4,
            execution_horizon: Some(8),
        }
    );

    let replace_cfg: ComponentConfig =
        ron::from_str(r#"#![enable(unwrap_newtypes)] {"mode": "replace"}"#).unwrap();
    let replace_task = CuActionChunkTask::<16, 7>::new(Some(&replace_cfg), ()).unwrap();
    assert_eq!(replace_task.params().mode, CuActionChunkMode::Replace);

    let typo: ComponentConfig =
        ron::from_str(r#"#![enable(unwrap_newtypes)] {"step_decimaton": 2}"#).unwrap();
    assert!(CuActionChunkTask::<16, 7>::new(Some(&typo), ()).is_err());
}

#[test]
fn mid_step_async_arrival_holds_current_step_and_ensembles_next() {
    let mut task = CuActionChunkTask::<3, 1>::from_params(CuActionChunkParams {
        mode: CuActionChunkMode::TemporalEnsemble { decay: 0.0 },
        step_decimation: 3,
        execution_horizon: Some(1),
    })
    .unwrap();

    // Cycle 0: chunk A arrives -> emits step 0 (Fresh).
    assert_eq!(
        step(&mut task, fresh([[10.0], [20.0], [30.0]])),
        CuPolicyAction {
            model_identity: None,
            values: [10.0],
            status: CuPolicyStatus::Fresh
        }
    );
    // Cycle 1 (mid-step, step_cycle == 1): async chunk B arrives! Current
    // 3-cycle step keeps Held (never double-applies a delta), and resets
    // execution_horizon budget so the next step boundary executes cleanly.
    assert_eq!(
        step(&mut task, fresh([[100.0], [40.0], [50.0]])),
        CuPolicyAction {
            model_identity: None,
            values: [10.0],
            status: CuPolicyStatus::Held
        }
    );
    // Cycle 2: finishes holding step 0.
    assert_eq!(
        step(&mut task, None),
        CuPolicyAction {
            model_identity: None,
            values: [10.0],
            status: CuPolicyStatus::Held
        }
    );
    // Cycle 3: emits step 1 with uniform average of A[1]=20 and B[1]=40 -> 30.0!
    assert_eq!(
        step(&mut task, None),
        CuPolicyAction {
            model_identity: None,
            values: [30.0],
            status: CuPolicyStatus::Fresh
        }
    );
    assert_eq!(step(&mut task, None).status, CuPolicyStatus::Held);
    assert_eq!(step(&mut task, None).status, CuPolicyStatus::Held);
    // Cycle 6: execution_horizon = 1 after chunk B is now reached -> Idle!
    assert_eq!(step(&mut task, None).status, CuPolicyStatus::Idle);
}

#[test]
fn switching_models_discards_predictions_before_ensembling() {
    let mut task = CuActionChunkTask::<2, 1>::from_params(CuActionChunkParams {
        mode: CuActionChunkMode::TemporalEnsemble { decay: 0.0 },
        ..Default::default()
    })
    .unwrap();
    let chunk = |id, values| {
        Some(CuPolicyActionChunk {
            model_identity: Some(crate::CuModelIdentity {
                sha384: crate::CuModelHash([id; 48]),
                ..Default::default()
            }),
            status: CuPolicyStatus::Fresh,
            values,
        })
    };
    step(&mut task, chunk(1, [[1.0], [2.0]]));
    let out = step(&mut task, chunk(2, [[8.0], [9.0]]));
    assert_eq!(out.values, [8.0]);
    assert_eq!(
        out.model_identity,
        Some(crate::CuModelIdentity {
            sha384: crate::CuModelHash([2; 48]),
            ..Default::default()
        })
    );
    assert_eq!(step(&mut task, None).model_identity, out.model_identity);
}
