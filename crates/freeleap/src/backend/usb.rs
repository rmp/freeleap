//! Live-hardware backend over [`nusb`].
//!
//! ## Platform requirements
//!
//! * **macOS**: the system `UVCService`/`AppleCameraInterface` holds UVC
//!   devices; claiming the interfaces for raw access generally requires
//!   running as **root** (`sudo`). Without it, [`Backend::open`] fails with
//!   a permission/busy error. A cooperative AVFoundation backend is planned
//!   (see `backend::avf`).
//! * **Windows**: the device (whole device, not one interface) must be
//!   rebound to **WinUSB**, e.g. with Zadig — see
//!   `platform/windows/README.md`. While rebound it stops being a normal
//!   camera.
//! * **Linux**: install `platform/linux/70-freeleap.rules` for unprivileged
//!   access; the kernel `uvcvideo` driver is detached automatically on open.
//!
//! ## Streaming model
//!
//! After commit, the bulk IN endpoint `0x83` is driven with a queue of
//! `QUEUE_DEPTH` transfers kept in flight at all times: all are submitted
//! on stream start and each buffer is resubmitted immediately after its
//! completion is reaped. The queue must never go empty — at ~288 Mbps a gap
//! with no pending transfer makes the device NAK and overflow its FIFO,
//! losing payloads. [`StreamPath::read_stream`] waits (with timeout) for the
//! next completion, copies the bytes out, and resubmits.

use std::time::Duration;

use nusb::transfer::{Buffer, Bulk, ControlIn, ControlOut, ControlType, In, Recipient};
use nusb::{Endpoint, Interface, MaybeFuture};

use crate::proto::controls::ControlWrite;
use crate::proto::ids::DeviceModel;
use crate::proto::modes::VideoMode;
use crate::proto::uvc::{ProbeCommit, STREAM_ENDPOINT, VC_INTERFACE, VS_INTERFACE};
use crate::{Backend, ControlPath, DeviceHandle, DeviceInfo, Error, StreamPath};

use super::{negotiate_on, VsControl};

/// Transfers kept in flight on the bulk endpoint (spec: 4–8).
const QUEUE_DEPTH: usize = 6;
/// Timeout for individual control transfers.
const CONTROL_TIMEOUT: Duration = Duration::from_millis(500);

fn usb_err(e: nusb::Error) -> Error {
    if e.kind() == nusb::ErrorKind::Disconnected {
        Error::Disconnected
    } else {
        Error::Usb(e.to_string())
    }
}

fn transfer_err(e: nusb::transfer::TransferError) -> Error {
    match e {
        nusb::transfer::TransferError::Disconnected => Error::Disconnected,
        other => Error::Usb(other.to_string()),
    }
}

fn backend_id(d: &nusb::DeviceInfo) -> String {
    format!("usb:{}:{}", d.bus_id(), d.device_address())
}

fn to_info(d: &nusb::DeviceInfo) -> DeviceInfo {
    DeviceInfo {
        model: DeviceModel::from_ids(d.vendor_id(), d.product_id()),
        vid: d.vendor_id(),
        pid: d.product_id(),
        serial: d.serial_number().map(str::to_owned),
        bus_info: format!("bus {} addr {}", d.bus_id(), d.device_address()),
        backend_id: backend_id(d),
    }
}

/// The default live-USB backend (see the module docs for platform notes).
#[derive(Default)]
pub struct UsbBackend {
    _priv: (),
}

impl UsbBackend {
    /// Create the backend. Cheap; no USB traffic until enumeration.
    pub fn new() -> Self {
        UsbBackend::default()
    }
}

impl Backend for UsbBackend {
    fn enumerate(&self) -> Result<Vec<DeviceInfo>, Error> {
        let list = nusb::list_devices().wait().map_err(usb_err)?;
        Ok(list
            .filter(|d| {
                !matches!(
                    DeviceModel::from_ids(d.vendor_id(), d.product_id()),
                    DeviceModel::Unknown(..)
                )
            })
            .map(|d| to_info(&d))
            .collect())
    }

    fn open(&self, info: &DeviceInfo) -> Result<Box<dyn DeviceHandle>, Error> {
        if !info.model.is_supported() {
            return Err(Error::Unsupported(
                "only the original Leap Motion Controller (f182:0003) can be opened",
            ));
        }
        let nusb_info = nusb::list_devices()
            .wait()
            .map_err(usb_err)?
            .find(|d| backend_id(d) == info.backend_id)
            .ok_or(Error::NoDevice)?;
        let device = nusb_info.open().wait().map_err(usb_err)?;
        // Detach the kernel UVC driver (Linux) and claim both interfaces:
        // 0 = VideoControl (vendor controls, calibration knock),
        // 1 = VideoStreaming (probe/commit + bulk endpoint 0x83).
        //
        // On macOS, UVCAssistant (a system extension) holds these interfaces
        // exclusively. Kill it and retry — the race window is tight because
        // the kill and re-claim happen in the same process.
        let (vc, vs) = match claim_both(&device) {
            Ok(pair) => pair,
            #[cfg(target_os = "macos")]
            Err(_) => {
                log::info!("interface busy; killing UVCAssistant and retrying…");
                for attempt in 0..20 {
                    let _ = std::process::Command::new("killall")
                        .args(["-9", "UVCAssistant"])
                        .output();
                    // Tight loop: just enough for the kernel to tear down
                    // the dead process's IOKit clients, but not enough for
                    // launchd to respawn UVCAssistant.
                    std::thread::sleep(Duration::from_millis(5));
                    if let Ok(pair) = claim_both(&device) {
                        log::info!("claimed interfaces on attempt {}", attempt + 1);
                        return Ok(Box::new(UsbHandle { vc: pair.0, vs: pair.1 }));
                    }
                }
                return Err(Error::Usb(
                    "could not claim USB interfaces — macOS UVCAssistant holds \
                     them exclusively. Run as root (sudo) so freeleap can \
                     evict it, or stop any other process using the camera."
                        .to_owned(),
                ));
            }
            #[cfg(not(target_os = "macos"))]
            Err(e) => return Err(e),
        };
        Ok(Box::new(UsbHandle { vc, vs }))
    }
}

fn claim_both(device: &nusb::Device) -> Result<(Interface, Interface), Error> {
    let vc = device
        .detach_and_claim_interface(VC_INTERFACE)
        .wait()
        .map_err(usb_err)?;
    let vs = device
        .detach_and_claim_interface(VS_INTERFACE)
        .wait()
        .map_err(usb_err)?;
    Ok((vc, vs))
}

/// An opened LMC with both UVC interfaces claimed.
struct UsbHandle {
    vc: Interface,
    vs: Interface,
}

impl DeviceHandle for UsbHandle {
    fn split(self: Box<Self>) -> (Box<dyn ControlPath>, Box<dyn StreamPath>) {
        // `nusb::Interface` is internally reference-counted, so the control
        // half can keep using the VS interface for probe/commit while the
        // stream half owns the endpoint. The two pipes share no lock.
        let control = UsbControlPath {
            vc: self.vc,
            vs: self.vs.clone(),
        };
        let stream = UsbStreamPath {
            vs: self.vs,
            endpoint: None,
            transfer_size: 0,
        };
        (Box::new(control), Box::new(stream))
    }
}

/// Control half: vendor controls on interface 0, probe/commit on interface 1.
struct UsbControlPath {
    vc: Interface,
    vs: Interface,
}

impl ControlPath for UsbControlPath {
    fn control_out(&mut self, w: ControlWrite) -> Result<(), Error> {
        // VC-interface unit/terminal control addressing (PROTOCOL.md §4):
        // wValue = selector << 8, wIndex = (unit_id << 8) | interface 0.
        self.vc
            .control_out(
                ControlOut {
                    control_type: ControlType::Class,
                    recipient: Recipient::Interface,
                    request: crate::proto::uvc::request::SET_CUR,
                    value: u16::from(w.selector) << 8,
                    index: u16::from(w.unit_id) << 8 | u16::from(VC_INTERFACE),
                    data: &w.value.to_le_bytes(),
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(transfer_err)
    }

    fn control_in(&mut self, unit_id: u8, selector: u8, len: u16) -> Result<Vec<u8>, Error> {
        self.vc
            .control_in(
                ControlIn {
                    control_type: ControlType::Class,
                    recipient: Recipient::Interface,
                    request: crate::proto::uvc::request::GET_CUR,
                    value: u16::from(selector) << 8,
                    index: u16::from(unit_id) << 8 | u16::from(VC_INTERFACE),
                    length: len,
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(transfer_err)
    }

    fn negotiate(&mut self, mode: &VideoMode) -> Result<ProbeCommit, Error> {
        struct VsIo<'a>(&'a Interface);
        impl VsControl for VsIo<'_> {
            fn set_cur(&mut self, selector: u8, data: &[u8]) -> Result<(), Error> {
                log::debug!("vs set_cur selector={selector:#x} len={}", data.len());
                self.0
                    .control_out(
                        ControlOut {
                            control_type: ControlType::Class,
                            recipient: Recipient::Interface,
                            request: crate::proto::uvc::request::SET_CUR,
                            value: u16::from(selector) << 8,
                            index: u16::from(VS_INTERFACE),
                            data,
                        },
                        CONTROL_TIMEOUT,
                    )
                    .wait()
                    .map_err(transfer_err)
            }
            fn get_cur(&mut self, selector: u8, len: u16) -> Result<Vec<u8>, Error> {
                let data = self.0
                    .control_in(
                        ControlIn {
                            control_type: ControlType::Class,
                            recipient: Recipient::Interface,
                            request: crate::proto::uvc::request::GET_CUR,
                            value: u16::from(selector) << 8,
                            index: u16::from(VS_INTERFACE),
                            length: len,
                        },
                        CONTROL_TIMEOUT,
                    )
                    .wait()
                    .map_err(transfer_err)?;
                log::debug!("vs get_cur selector={selector:#x} => {} bytes: {:02x?}", data.len(), &data[..data.len().min(26)]);
                Ok(data)
            }
        }
        let result = negotiate_on(&mut VsIo(&self.vs), mode);
        match &result {
            Ok(pc) => log::debug!(
                "negotiate ok: frame_index={} interval={} max_frame={} max_payload={}",
                pc.frame_index, pc.frame_interval, pc.max_video_frame_size, pc.max_payload_transfer_size
            ),
            Err(e) => log::debug!("negotiate failed: {e}"),
        }
        result
    }
}

/// Stream half: owns the bulk IN endpoint and its transfer queue.
struct UsbStreamPath {
    vs: Interface,
    endpoint: Option<Endpoint<Bulk, In>>,
    transfer_size: usize,
}

impl UsbStreamPath {
    /// Open the endpoint and fill the submission queue. `buf_len` (the
    /// caller's per-read buffer, sized from the negotiated
    /// `dwMaxPayloadTransferSize`) determines the transfer size, rounded
    /// down to a multiple of the endpoint's max packet size as nusb
    /// requires.
    fn ensure_started(&mut self, buf_len: usize) -> Result<(), Error> {
        if self.endpoint.is_some() {
            return Ok(());
        }
        let mut ep = self
            .vs
            .endpoint::<Bulk, In>(STREAM_ENDPOINT)
            .map_err(usb_err)?;
        let mps = ep.max_packet_size().max(1);
        if buf_len < mps {
            return Err(Error::Unsupported(
                "stream read buffer smaller than the endpoint max packet size",
            ));
        }
        let transfer_size = buf_len - buf_len % mps;
        log::debug!(
            "bulk endpoint 0x{:02x}: mps={mps} transfer_size={transfer_size} queue_depth={QUEUE_DEPTH}",
            STREAM_ENDPOINT
        );
        while ep.pending() < QUEUE_DEPTH {
            let b = ep.allocate(transfer_size);
            ep.submit(b);
        }
        self.transfer_size = transfer_size;
        self.endpoint = Some(ep);
        Ok(())
    }
}

impl StreamPath for UsbStreamPath {
    fn read_stream(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error> {
        self.ensure_started(buf.len())?;
        let Some(ep) = self.endpoint.as_mut() else {
            return Err(Error::Unsupported("stream endpoint not available"));
        };
        let Some(completion) = ep.wait_next_complete(timeout) else {
            return Err(Error::Timeout);
        };
        let n = completion.actual_len.min(buf.len());
        static LOG_COUNT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let count = LOG_COUNT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        if count < 5 || (count < 100 && count % 20 == 0) {
            log::debug!(
                "bulk read #{count}: actual_len={} status={:?} first_bytes={:02x?}",
                completion.actual_len,
                completion.status,
                &completion.buffer[..completion.actual_len.min(16)]
            );
        }
        buf[..n].copy_from_slice(&completion.buffer[..n]);
        let status = completion.status;
        // Resubmit immediately so the queue never drains.
        let mut b: Buffer = completion.buffer;
        b.clear();
        b.set_requested_len(self.transfer_size);
        ep.submit(b);
        match status {
            Ok(()) => Ok(n),
            // A cancelled transfer mid-stream is transient; let the caller
            // retry like a timeout.
            Err(nusb::transfer::TransferError::Cancelled) => Err(Error::Timeout),
            Err(e) => Err(transfer_err(e)),
        }
    }

    fn stop_stream(&mut self) -> Result<(), Error> {
        if let Some(mut ep) = self.endpoint.take() {
            ep.cancel_all();
            while ep.pending() > 0 {
                if ep.wait_next_complete(Duration::from_secs(1)).is_none() {
                    log::warn!("bulk transfer did not return after cancellation");
                    break;
                }
            }
        }
        self.transfer_size = 0;
        Ok(())
    }
}
