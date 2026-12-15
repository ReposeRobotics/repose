//! Rotate the simulated base left and right. Joint offsets are degrees.
use crate::runner::{Step, Step::*};

pub fn steps<const N: usize>() -> Vec<Step<N>> {
    let base = |degrees| JRelative(std::array::from_fn(|i| if i == 0 { degrees } else { 0.0 }));
    vec![base(15.0), Wait(0.5), base(-30.0), Wait(0.5), base(15.0)]
}
