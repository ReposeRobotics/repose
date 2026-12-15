//! Bend the simulated elbow first, then move the tool in metres.
use crate::runner::{Step, Step::*};

pub fn steps<const N: usize>() -> Vec<Step<N>> {
    let mut ready = [0.0; N];
    ready[1..4].copy_from_slice(&[10.0, 45.0, -55.0]);
    vec![
        JAbsolut(ready),
        TCPRelative([0.0, 0.0, 0.008]),
        Wait(0.5),
        TCPRelative([0.0, 0.0, -0.008]),
    ]
}
