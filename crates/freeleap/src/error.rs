//! Core error type.

/// Errors produced by the core library.
///
/// [`Error::Timeout`] is the one *retryable* variant: stream and grabber
/// loops should continue on it and abort on anything else.
/// [`Error::Disconnected`] means the device went away and is always fatal.
#[derive(thiserror::Error, Debug)]
#[non_exhaustive]
pub enum Error {
    /// Protocol-level parse/encode failure (wraps [`freeleap_proto::ProtoError`]).
    #[error("protocol error: {0}")]
    Proto(#[from] freeleap_proto::ProtoError),
    /// File or OS I/O failure (recordings, replay containers).
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    /// USB transport failure.
    #[error("USB error: {0}")]
    Usb(String),
    /// A bounded wait elapsed — retryable, the stream may simply be slow.
    #[error("operation timed out")]
    Timeout,
    /// The device went away — fatal, stop the loop.
    #[error("device disconnected")]
    Disconnected,
    /// The requested operation is not available on this backend/build.
    #[error("unsupported: {0}")]
    Unsupported(&'static str),
    /// No supported device was found.
    #[error("no supported device found")]
    NoDevice,
}
