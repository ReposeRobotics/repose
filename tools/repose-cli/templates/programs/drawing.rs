//! Trace a 1 cm square in the simulated arm's vertical X-Z plane.
use crate::runner::{Step, Step::*};

pub fn steps<const N: usize>() -> Vec<Step<N>> {
    let mut ready = [0.0; N];
    ready[1..4].copy_from_slice(&[10.0, 45.0, -55.0]);
    let side = 0.01;
    vec![
        JAbsolut(ready),
        TCPRelative([-side, 0.0, 0.0]),
        TCPRelative([0.0, 0.0, -side]),
        TCPRelative([side, 0.0, 0.0]),
        TCPRelative([0.0, 0.0, side]),
    ]
}
