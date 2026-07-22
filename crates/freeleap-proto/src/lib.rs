//! # freeleap-proto
//!
//! Pure protocol logic for the original Leap Motion Controller
//! (VID `0xf182`, PID `0x0003`).
//!
//! Everything in this crate parses or encodes bytes — there is no I/O and no
//! USB dependency, so the entire protocol surface is unit-testable on any
//! machine. Protocol ground truth is the repository's `PROTOCOL.md`.
//!
//! Module map:
//!
//! * [`ids`] — VID/PID constants and device-model identification
//! * [`modes`] — the six fixed video modes
//! * [`uvc`] — minimal UVC 1.0 constants and the probe/commit block
//! * [`stream`] — bulk payload parsing and frame reassembly
//! * [`frame`] — deinterleaving and the embedded metadata line
//! * [`controls`] — typed encoding of the vendor controls
//! * [`calib`] — factory calibration blob parsing and stereo math
//! * [`testgen`] — synthetic fixtures (behind the `testgen` feature)
//!
//! ## Example
//!
//! ```
//! use freeleap_proto::controls::Control;
//! use freeleap_proto::modes::DEFAULT_MODE;
//!
//! // The vendor multiplexes exposure onto the UVC zoom-absolute control.
//! let w = Control::ExposureUs(2500).encode();
//! assert_eq!((w.unit_id, w.selector, w.value), (2, 0x0B, 2500));
//!
//! assert_eq!(DEFAULT_MODE.fps(), 50.0);
//! assert_eq!(DEFAULT_MODE.interleaved_frame_len(), 752 * 480 * 2);
//! ```
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod calib;
pub mod controls;
pub mod error;
pub mod frame;
pub mod ids;
pub mod modes;
pub mod stream;
#[cfg(any(test, feature = "testgen"))]
pub mod testgen;
pub mod uvc;

pub use error::ProtoError;
