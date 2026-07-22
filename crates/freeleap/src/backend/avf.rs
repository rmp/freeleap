//! macOS AVFoundation cooperative backend — **stub**.
//!
//! On macOS the system `UVCService` holds UVC devices, so the raw
//! [`usb`](super::usb) backend needs root. A cooperative backend going
//! through AVFoundation (letting the OS keep the device and consuming the
//! stream as a camera) is on the roadmap; the types exist behind the `avf`
//! feature so callers can compile against them today, but every operation
//! returns [`Error::Unsupported`]. Rationale and platform reality are
//! documented in `docs/platform-macos.md`.

use crate::{Backend, DeviceHandle, DeviceInfo, Error};

const AVF_UNSUPPORTED: &str =
    "avf backend not yet implemented; use sudo with the usb backend or a replay file";

/// Placeholder AVFoundation backend. Enumerating or opening always fails
/// with [`Error::Unsupported`].
#[derive(Default)]
pub struct AvfBackend {
    _priv: (),
}

impl AvfBackend {
    /// Create the stub backend.
    pub fn new() -> Self {
        AvfBackend::default()
    }
}

impl Backend for AvfBackend {
    fn enumerate(&self) -> Result<Vec<DeviceInfo>, Error> {
        Err(Error::Unsupported(AVF_UNSUPPORTED))
    }

    fn open(&self, _info: &DeviceInfo) -> Result<Box<dyn DeviceHandle>, Error> {
        Err(Error::Unsupported(AVF_UNSUPPORTED))
    }
}
