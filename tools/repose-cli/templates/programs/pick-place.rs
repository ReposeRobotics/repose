//! Simulated transfer path. Pauses stand in for closing and opening a gripper.
use crate::runner::{Step, Step::*};

pub fn steps<const N: usize>() -> Vec<Step<N>> {
    let pose = |base, shoulder| {
        let mut joints = [0.0; N];
        joints[..4].copy_from_slice(&[base, shoulder, 35.0, -45.0]);
        JAbsolut(joints)
    };
    vec![
        pose(-15.0, 10.0),
        pose(-15.0, 22.0),
        Wait(0.5),
        pose(-15.0, 10.0),
        pose(15.0, 10.0),
        pose(15.0, 22.0),
        Wait(0.5),
        pose(15.0, 10.0),
    ]
}
