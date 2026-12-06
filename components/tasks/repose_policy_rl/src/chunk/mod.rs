//! Action-chunk execution (`CuActionChunkTask`) and chunked ONNX inference
//! (`CuChunkPolicyTask`).
//!
//! Modern imitation, diffusion, and vision-language-action policies predict an
//! `H`-step horizon chunk (`[1, H, ACT]`) at 5–50 Hz rather than a single
//! step. [`CuChunkPolicyTask`] runs such an ONNX model on `tract-onnx` (and an
//! external VLA bridge or custom task can publish [`CuPolicyActionChunk`]
//! directly); [`CuActionChunkTask`] buffers or temporally ensembles overlapping
//! chunks with zero hot-path allocations and emits one [`CuPolicyAction`] per
//! control cycle for [`crate::CuJointActionTask`],
//! [`crate::CuCartesianActionTask`], and [`crate::CuGripperActionTask`].

mod buffer;
mod params;
mod policy;
#[cfg(test)]
mod tests;

#[cfg(doc)]
use crate::payload::CuPolicyAction;
#[cfg(doc)]
use crate::payload::CuPolicyActionChunk;

pub use buffer::CuActionChunkTask;
pub use params::CuActionChunkMode;
pub use params::CuActionChunkParams;
pub use params::CuChunkPolicyParams;
pub use params::DEFAULT_ENSEMBLE_DECAY;
pub use policy::CuChunkPolicyTask;
