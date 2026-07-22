//! Crate error type.

/// Errors produced by protocol parsing and calibration math.
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum ProtoError {
    /// A byte buffer had the wrong length for what it claims to be.
    #[error("bad length: expected {expected} bytes, got {got}")]
    BadLength {
        /// The length the format requires.
        expected: usize,
        /// The length actually supplied.
        got: usize,
    },
    /// A UVC payload or probe/commit header was malformed.
    #[error("bad header: {0}")]
    BadHeader(String),
    /// The calibration blob failed validation.
    #[error("bad calibration blob: {0}")]
    BadBlob(String),
    /// The numeric distortion-inversion fit failed to converge.
    #[error("distortion inversion fit diverged")]
    FitDiverged,
}
