//! Crate error type.

/// Errors produced while building geometry from calibration data.
#[derive(thiserror::Error, Debug)]
#[non_exhaustive]
pub enum GeomError {
    /// An error bubbled up from protocol-level calibration math
    /// (blob parsing, distortion inversion).
    #[error(transparent)]
    Proto(#[from] freeleap_proto::ProtoError),
    /// Invalid input dimensions or parameters.
    #[error("bad input: {0}")]
    BadInput(String),
}
