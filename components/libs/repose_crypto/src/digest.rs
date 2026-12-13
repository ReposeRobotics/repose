//! Fixed-size SHA-384 content digests and streaming `no_std` hasher.

use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use serde::Deserialize;
use serde::Serialize;
use sha2::Digest;
use sha2::Sha384;
use subtle::ConstantTimeEq;

extern crate alloc;
use alloc::string::String;
use core::fmt;

/// Byte length of a SHA-384 digest (48 bytes / 96 hex digits).
pub const SHA384_LEN: usize = 48;

/// Fixed-size SHA-384 digest carried in Copper payloads, manifests, keyframes,
/// and black-box log hash chains.
///
/// Serialized as a 96-character lowercase hexadecimal string in RON and JSON,
/// and as raw 48 bytes in bincode.
///
/// # Example
/// ```rust
/// use repose_crypto::CuSha384Digest;
///
/// let digest = CuSha384Digest::from_bytes(b"repose");
/// let hex = digest.to_hex();
/// assert_eq!(hex.len(), 96);
/// let parsed = CuSha384Digest::from_hex(&hex)?;
/// assert!(digest.ct_matches(&parsed));
/// # Ok::<(), cu29::CuError>(())
/// ```
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    Encode,
    Decode,
    Serialize,
    Deserialize,
    Reflect,
)]
#[serde(transparent)]
pub struct CuSha384Digest(#[serde(with = "hex::serde")] pub [u8; SHA384_LEN]);

impl Default for CuSha384Digest {
    fn default() -> Self {
        Self([0; SHA384_LEN])
    }
}

impl CuSha384Digest {
    /// All-zero genesis / absent digest sentinel.
    pub const ZERO: Self = Self([0; SHA384_LEN]);

    /// Computes the SHA-384 digest of `bytes`.
    pub fn from_bytes(bytes: &[u8]) -> Self {
        Self(Sha384::digest(bytes).into())
    }

    /// Parses a 96-character hexadecimal SHA-384 digest string.
    pub fn from_hex(input: &str) -> CuResult<Self> {
        let mut out = [0u8; SHA384_LEN];
        hex::decode_to_slice(input.trim(), &mut out)
            .map_err(|_| CuError::from("repose-crypto: invalid SHA-384 hex digest"))?;
        Ok(Self(out))
    }

    /// Encodes the digest as a 96-character lowercase hexadecimal string.
    pub fn to_hex(&self) -> String {
        hex::encode(self.0)
    }

    /// Borrows the raw 48 digest bytes.
    pub const fn as_bytes(&self) -> &[u8; SHA384_LEN] {
        &self.0
    }

    /// Constant-time equality comparison against another digest.
    pub fn ct_matches(&self, other: &Self) -> bool {
        self.0.ct_eq(&other.0).into()
    }

    /// Returns `true` when every byte is zero (constant time).
    pub fn is_zero(&self) -> bool {
        self.0.ct_eq(&[0u8; SHA384_LEN]).into()
    }
}

impl fmt::Display for CuSha384Digest {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for byte in self.0 {
            write!(f, "{byte:02x}")?;
        }
        Ok(())
    }
}

/// Incremental `no_std` SHA-384 hasher with length-prefixed domain framing helpers.
#[derive(Clone)]
pub struct CuSha384Hasher {
    inner: Sha384,
}

impl Default for CuSha384Hasher {
    fn default() -> Self {
        Self::new()
    }
}

impl CuSha384Hasher {
    /// Starts a fresh SHA-384 computation.
    pub fn new() -> Self {
        Self {
            inner: Sha384::new(),
        }
    }

    /// Starts a SHA-384 computation prefixed with `domain` and a NUL separator.
    pub fn with_domain(domain: &[u8]) -> Self {
        let mut hasher = Self::new();
        hasher.update(domain);
        hasher.update(&[0u8]);
        hasher
    }

    /// Absorbs raw bytes into the digest state.
    pub fn update(&mut self, bytes: &[u8]) {
        self.inner.update(bytes);
    }

    /// Absorbs a little-endian `u64` length prefix followed by `bytes`.
    pub fn update_len_prefixed(&mut self, bytes: &[u8]) {
        self.inner.update((bytes.len() as u64).to_le_bytes());
        self.inner.update(bytes);
    }

    /// Absorbs a little-endian `u64`.
    pub fn update_u64(&mut self, value: u64) {
        self.inner.update(value.to_le_bytes());
    }

    /// Absorbs a single byte tag.
    pub fn update_u8(&mut self, value: u8) {
        self.inner.update([value]);
    }

    /// Finalizes and returns the [`CuSha384Digest`].
    pub fn finalize(self) -> CuSha384Digest {
        CuSha384Digest(self.inner.finalize().into())
    }
}
