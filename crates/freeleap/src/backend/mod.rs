//! Transport backends and the traits that isolate them.
//!
//! The two USB pipes — control transfers and the bulk stream endpoint — are
//! independent and must never share a lock: a [`DeviceHandle`] is **split**
//! into a [`ControlPath`] and a [`StreamPath`] so that
//! [`Device::set_control`](crate::Device::set_control) and
//! [`Device::read_calibration`](crate::Device::read_calibration) keep working
//! while the stream half lives on the reader thread.

#[cfg(feature = "avf")]
pub mod avf;
pub mod replay;
pub mod usb;

use std::time::Duration;

use crate::proto::controls::ControlWrite;
use crate::proto::modes::VideoMode;
use crate::proto::uvc::ProbeCommit;
use crate::{DeviceInfo, Error};

/// A device transport: something that can list devices and open them.
pub trait Backend: Send + Sync {
    /// List devices this backend can see.
    fn enumerate(&self) -> Result<Vec<DeviceInfo>, Error>;
    /// Open a device previously returned by [`Backend::enumerate`].
    fn open(&self, info: &DeviceInfo) -> Result<Box<dyn DeviceHandle>, Error>;
}

/// An opened device, not yet split into its two pipes.
pub trait DeviceHandle: Send {
    /// Split into the two independent pipes. [`crate::Device`] calls this
    /// once at open and keeps the [`ControlPath`];
    /// [`crate::Device::start`] moves the [`StreamPath`] to the stream
    /// thread ([`crate::StreamHandle::stop`] joins the thread and hands the
    /// `StreamPath` back to the `Device` so streaming can be restarted).
    fn split(self: Box<Self>) -> (Box<dyn ControlPath>, Box<dyn StreamPath>);
}

/// The control pipe: vendor control writes/reads and stream negotiation.
/// Never blocked by an in-flight bulk read on the [`StreamPath`].
pub trait ControlPath: Send {
    /// Issue one `SET_CUR` control write.
    fn control_out(&mut self, w: ControlWrite) -> Result<(), Error>;
    /// Issue one `GET_CUR` control read of `len` bytes from
    /// `(unit_id, selector)` on the VideoControl interface.
    fn control_in(&mut self, unit_id: u8, selector: u8, len: u16) -> Result<Vec<u8>, Error>;
    /// Run the UVC probe/commit negotiation for `mode` and return the
    /// negotiated block.
    fn negotiate(&mut self, mode: &VideoMode) -> Result<ProbeCommit, Error>;
    /// Firmware settling time between the calibration-knock address write
    /// and the data read (PROTOCOL.md §5). Live hardware needs ≥ 4 ms;
    /// synthetic backends override this to zero.
    fn knock_settle_time(&self) -> Duration {
        Duration::from_millis(4)
    }
}

/// The bulk stream pipe.
pub trait StreamPath: Send {
    /// Blocking read of one bulk chunk into `buf`; returns the byte count.
    /// Called in a loop on the stream thread. "Blocking" means waiting on
    /// the next *completed* transfer of an always-full submission queue,
    /// not a one-shot read (see [`usb`]). Returns [`Error::Timeout`] when
    /// nothing completed within `timeout` (retryable).
    fn read_stream(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error>;
    /// Tear down streaming state so a later stream can be started afresh.
    fn stop_stream(&mut self) -> Result<(), Error>;
}

/// Raw class-control access to the VideoStreaming interface, as needed by
/// the probe/commit sequence. Factored out so the negotiation logic is
/// unit-testable without hardware.
pub(crate) trait VsControl {
    /// `SET_CUR` of `data` to the given VS control selector.
    fn set_cur(&mut self, selector: u8, data: &[u8]) -> Result<(), Error>;
    /// `GET_CUR` of `len` bytes from the given VS control selector.
    fn get_cur(&mut self, selector: u8, len: u16) -> Result<Vec<u8>, Error>;
}

/// The UVC 1.0 bulk-stream negotiation (PROTOCOL.md §3): SET probe with the
/// request, GET probe to read the device's answer, SET commit with the
/// answer. Returns the negotiated block (its `dwMaxPayloadTransferSize`
/// sizes the reader's transfer buffers).
pub(crate) fn negotiate_on(vs: &mut dyn VsControl, mode: &VideoMode) -> Result<ProbeCommit, Error> {
    use crate::proto::uvc::selector::{VS_COMMIT_CONTROL, VS_PROBE_CONTROL};
    let probe = ProbeCommit::for_mode(mode);
    vs.set_cur(VS_PROBE_CONTROL, &probe.to_bytes())?;
    let answer = vs.get_cur(VS_PROBE_CONTROL, 26)?;
    let negotiated = ProbeCommit::from_bytes(&answer)?;
    vs.set_cur(VS_COMMIT_CONTROL, &negotiated.to_bytes())?;
    Ok(negotiated)
}
