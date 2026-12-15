//! Plan collision-checked paths using the planner selected in copperconfig.ron.
use crate::runner::{Step, Step::*};

pub fn steps<const N: usize>() -> Vec<Step<N>> {
    let mut goal = [0.0; N];
    goal[..4].copy_from_slice(&[15.0, 10.0, 25.0, -35.0]);
    vec![JPlanned(goal), Wait(0.5), JPlanned([0.0; N])]
}
