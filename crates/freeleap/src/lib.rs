//! # freeleap
//!
//! Core library of the freeleap driver for the original Leap Motion
//! Controller: transport backends, device control, and frame streaming.
//!
//! Protocol logic (byte parsing/encoding) lives in [`freeleap_proto`],
//! re-exported here as [`proto`]. This crate adds the I/O around it:
//!
//! * [`backend::usb`] — live hardware via `nusb` (bulk UVC streaming,
//!   vendor controls, calibration knock)
//! * [`backend::replay`] — plays `.flr` recordings so every consumer works
//!   without hardware; [`backend::replay::Recorder`] writes them
//! * [`Device::start`] — spawns a stream thread that feeds a
//!   [`proto::stream::PayloadParser`] and delivers deinterleaved
//!   [`proto::frame::StereoFrame`]s to a [`FrameListener`]
//! * [`SyncFrameGrabber`] — polling adapter over a bounded, drop-oldest
//!   channel
//!
//! ## Example (hardware-free, against a recording)
//!
//! ```no_run
//! use std::path::Path;
//! use std::time::Duration;
//! use freeleap::backend::replay::ReplayBackend;
//! use freeleap::{Context, SyncFrameGrabber};
//!
//! fn main() -> Result<(), freeleap::Error> {
//!     let backend = ReplayBackend::open(Path::new("fixtures/tiny.flr"))?;
//!     let mode = backend.mode();
//!     let ctx = Context::with_backend(Box::new(backend));
//!     let mut dev = ctx.open_first()?;
//!     let calib = dev.read_calibration()?;
//!     println!("baseline: {} mm", calib.baseline_mm);
//!
//!     let (listener, grabber) = SyncFrameGrabber::pair(4);
//!     let handle = dev.start(mode, listener)?;
//!     let frame = grabber.next_frame(Duration::from_secs(2))?;
//!     println!("{}x{}, exposure {}", frame.width, frame.height, frame.meta.exposure);
//!     handle.stop();
//!     Ok(())
//! }
//! ```
#![deny(missing_docs)]

pub use freeleap_proto as proto;

pub mod backend;
mod device;
mod error;
mod grabber;
#[cfg(feature = "hotplug")]
mod hotplug;
#[cfg(test)]
pub(crate) mod mock;
#[cfg(test)]
mod tests;

pub use backend::replay::{Recorder, ReplayBackend};
pub use backend::{Backend, ControlPath, DeviceHandle, StreamPath};
pub use device::{Device, FrameListener, StreamHandle};
pub use error::Error;
pub use grabber::SyncFrameGrabber;
#[cfg(feature = "hotplug")]
pub use hotplug::{HotplugEvent, HotplugWatch};

use std::path::Path;
use std::sync::Arc;

/// Identity of an attached (or replayed) device, as reported by a
/// [`Backend`]. `backend_id` is the backend-specific stable key used to
/// re-find the device when opening it.
#[derive(Clone, Debug)]
pub struct DeviceInfo {
    /// Classified device model (only [`proto::ids::DeviceModel::Lmc`] can stream).
    pub model: proto::ids::DeviceModel,
    /// USB vendor id.
    pub vid: u16,
    /// USB product id.
    pub pid: u16,
    /// USB serial number string, when the device reports one.
    pub serial: Option<String>,
    /// Human-readable bus location ("bus 1 addr 4", "replay", …).
    pub bus_info: String,
    /// Backend-specific stable identifier (`usb:<bus>:<addr>`,
    /// `replay:<path>`).
    pub backend_id: String,
}

/// Entry point: holds the chosen [`Backend`] and enumerates/opens devices.
pub struct Context {
    backend: Arc<dyn Backend>,
}

impl Context {
    /// Create a context using the default live-USB backend
    /// ([`backend::usb::UsbBackend`]).
    pub fn new() -> Result<Self, Error> {
        Ok(Context {
            backend: Arc::new(backend::usb::UsbBackend::new()),
        })
    }

    /// Create a context with the backend best suited to the current
    /// platform for live hardware:
    ///
    /// * **macOS** (with the `avf` feature) — the AVFoundation cooperative
    ///   backend ([`backend::avf::AvfBackend`]), because the system
    ///   `UVCService` prevents the USB backend from claiming the device.
    /// * **everywhere else** — the USB backend ([`Context::new`]).
    ///
    /// Prefer this over [`Context::new`] in end-user applications.
    pub fn auto() -> Result<Self, Error> {
        #[cfg(all(target_os = "macos", feature = "avf"))]
        {
            Ok(Context::with_backend(Box::new(
                backend::avf::AvfBackend::new(),
            )))
        }
        #[cfg(not(all(target_os = "macos", feature = "avf")))]
        {
            Context::new()
        }
    }

    /// Create a context over an explicit backend implementation.
    pub fn with_backend(b: Box<dyn Backend>) -> Self {
        Context {
            backend: Arc::from(b),
        }
    }

    /// Convenience: a context whose single "device" replays the `.flr`
    /// recording at `path` (see [`backend::replay::ReplayBackend`]).
    pub fn replay(path: &Path) -> Result<Self, Error> {
        Ok(Self::with_backend(Box::new(
            backend::replay::ReplayBackend::open(path)?,
        )))
    }

    /// Enumerate devices known to the backend.
    pub fn devices(&self) -> Result<Vec<DeviceInfo>, Error> {
        self.backend.enumerate()
    }

    /// Open a specific enumerated device.
    pub fn open(&self, info: &DeviceInfo) -> Result<Device, Error> {
        let handle = self.backend.open(info)?;
        let (control, stream) = handle.split();
        Ok(Device::new(info.clone(), control, stream))
    }

    /// Open the first *supported* device (original LMC), or
    /// [`Error::NoDevice`].
    pub fn open_first(&self) -> Result<Device, Error> {
        let devices = self.devices()?;
        let info = devices
            .iter()
            .find(|d| d.model.is_supported())
            .ok_or(Error::NoDevice)?;
        self.open(info)
    }

    /// The backend, shared. Used by the hotplug watcher thread.
    #[cfg(feature = "hotplug")]
    pub(crate) fn backend_arc(&self) -> Arc<dyn Backend> {
        Arc::clone(&self.backend)
    }
}
