//! macOS AVFoundation cooperative backend (`avf` feature, macOS only).
//!
//! On macOS the system `UVCService` claims UVC devices for exclusive access,
//! so the raw [`usb`](super::usb) backend cannot open the Leap even as root
//! (`nusb` returns `kIOReturnExclusiveAccess`). This backend instead
//! *cooperates* with the OS: it consumes the Leap as an ordinary
//! `AVCaptureDevice` and receives the raw stereo frames through an
//! `AVCaptureVideoDataOutput`. No root, no driver swap — just the standard
//! camera (TCC) permission.
//!
//! What it can and cannot do vs. the USB backend:
//! * **Streaming** — yes. Each captured frame is a complete interleaved
//!   stereo image; the [`StreamPath`] wraps it as a synthetic UVC payload so
//!   the rest of the pipeline (`PayloadParser`, deinterleave,
//!   [`FrameListener`](crate::FrameListener)) is reused unchanged.
//! * **Vendor controls & calibration knock** — no. Exposure/gain/LED control
//!   and the Sharpness/Saturation calibration read are UVC control transfers
//!   that AVFoundation does not expose; those operations return
//!   [`Error::Unsupported`]. (Depth on macOS therefore needs a calibration
//!   blob dumped from the USB backend on Linux/Windows — see
//!   `docs/platform-macos.md`.)

#![allow(non_snake_case)]

use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use objc2::rc::Retained;
use objc2::runtime::NSObjectProtocol;
use objc2::runtime::ProtocolObject;
use objc2::{define_class, msg_send, AnyThread, DeclaredClass};
use objc2_av_foundation::{
    AVCaptureConnection, AVCaptureDevice, AVCaptureDeviceInput, AVCaptureOutput, AVCaptureSession,
    AVCaptureVideoDataOutput, AVCaptureVideoDataOutputSampleBufferDelegate, AVMediaTypeVideo,
};
use objc2_core_media::CMSampleBuffer;
use objc2_core_video::{
    CVPixelBufferGetBaseAddress, CVPixelBufferGetBytesPerRow, CVPixelBufferGetHeight,
    CVPixelBufferGetWidth, CVPixelBufferLockBaseAddress, CVPixelBufferLockFlags,
    CVPixelBufferUnlockBaseAddress,
};
use objc2_foundation::NSObject;

use crate::backend::{ControlPath, DeviceHandle, StreamPath};
use crate::proto::controls::ControlWrite;
use crate::proto::ids::{DeviceModel, PID_LMC, VID_LEAP};
use crate::proto::modes::VideoMode;
use crate::proto::uvc::ProbeCommit;
use crate::{Backend, DeviceInfo, Error};

/// The camera's `localizedName` as presented by macOS.
const LEAP_NAME: &str = "Leap Motion Controller";
/// Payload size advertised to the reader; frames are chunked to this.
const AVF_PAYLOAD_SIZE: u32 = 16384;

/// Frames handed from the capture delegate (on an AVFoundation dispatch
/// queue) to the [`StreamPath`] reader thread: a bounded, drop-oldest queue.
struct FrameQueue {
    inner: Mutex<FrameQueueInner>,
    cv: Condvar,
    capacity: usize,
}
struct FrameQueueInner {
    frames: std::collections::VecDeque<Vec<u8>>,
    stopped: bool,
}

impl FrameQueue {
    fn new(capacity: usize) -> Arc<Self> {
        Arc::new(FrameQueue {
            inner: Mutex::new(FrameQueueInner {
                frames: std::collections::VecDeque::new(),
                stopped: false,
            }),
            cv: Condvar::new(),
            capacity,
        })
    }
    fn push(&self, frame: Vec<u8>) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        while g.frames.len() >= self.capacity {
            g.frames.pop_front();
        }
        g.frames.push_back(frame);
        drop(g);
        self.cv.notify_one();
    }
    fn pop(&self, timeout: Duration) -> Option<Vec<u8>> {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(f) = g.frames.pop_front() {
            return Some(f);
        }
        if g.stopped {
            return None;
        }
        let (mut g2, _) = self
            .cv
            .wait_timeout(g, timeout)
            .unwrap_or_else(|e| e.into_inner());
        g2.frames.pop_front()
    }
    fn stop(&self) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.stopped = true;
        drop(g);
        self.cv.notify_all();
    }
}

/// Ivars for the sample-buffer delegate object.
struct DelegateIvars {
    queue: Arc<FrameQueue>,
}

define_class!(
    // A custom Objective-C class that receives captured sample buffers and
    // copies each frame's tightly-packed bytes into the shared FrameQueue.
    #[unsafe(super(NSObject))]
    #[name = "FreeleapAvfDelegate"]
    #[ivars = DelegateIvars]
    struct Delegate;

    unsafe impl NSObjectProtocol for Delegate {}

    unsafe impl AVCaptureVideoDataOutputSampleBufferDelegate for Delegate {
        #[unsafe(method(captureOutput:didOutputSampleBuffer:fromConnection:))]
        fn did_output_sample_buffer(
            &self,
            _output: &AVCaptureOutput,
            sample_buffer: &CMSampleBuffer,
            _connection: &AVCaptureConnection,
        ) {
            if let Some(frame) = copy_sample_buffer(sample_buffer) {
                self.ivars().queue.push(frame);
            }
        }
    }
);

impl Delegate {
    fn new(queue: Arc<FrameQueue>) -> Retained<Self> {
        let this = Self::alloc().set_ivars(DelegateIvars { queue });
        unsafe { msg_send![super(this), init] }
    }
}

/// Copy the pixel buffer's rows into a tightly-packed `2*W*H` byte buffer
/// (stripping any per-row stride padding). Returns `None` if the frame has
/// no image buffer or can't be locked.
fn copy_sample_buffer(sb: &CMSampleBuffer) -> Option<Vec<u8>> {
    // SAFETY: called on the AVFoundation delegate queue with a live sample
    // buffer; the image buffer is valid for the duration of the callback and
    // is locked/unlocked around the copy.
    let image = unsafe { sb.image_buffer() }?;
    unsafe {
        let flags = CVPixelBufferLockFlags::ReadOnly;
        if CVPixelBufferLockBaseAddress(&image, flags) != 0 {
            return None;
        }
        let width = CVPixelBufferGetWidth(&image);
        let height = CVPixelBufferGetHeight(&image);
        let stride = CVPixelBufferGetBytesPerRow(&image);
        let base = CVPixelBufferGetBaseAddress(&image);
        let row_bytes = width.checked_mul(2); // 16 bpp interleaved stereo
        let out = match (base.is_null(), row_bytes) {
            (false, Some(rb)) if rb <= stride => {
                let mut buf = vec![0u8; rb * height];
                let src = base as *const u8;
                for y in 0..height {
                    let row = src.add(y * stride);
                    std::ptr::copy_nonoverlapping(row, buf.as_mut_ptr().add(y * rb), rb);
                }
                Some(buf)
            }
            _ => None,
        };
        CVPixelBufferUnlockBaseAddress(&image, flags);
        out
    }
}

/// AVFoundation cooperative backend.
#[derive(Default)]
pub struct AvfBackend {
    _priv: (),
}

impl AvfBackend {
    /// Create the backend.
    pub fn new() -> Self {
        AvfBackend::default()
    }
}

// `devicesWithMediaType:` is deprecated in favour of
// `AVCaptureDeviceDiscoverySession`, but the discovery session needs
// version-gated external-camera device-type constants; the simple query
// works across every macOS version we target and is sufficient here.
#[allow(deprecated)]
fn find_leap_device() -> Option<Retained<AVCaptureDevice>> {
    // SAFETY: standard AVCaptureDevice class method; `AVMediaTypeVideo` is a
    // framework string constant (an `Option` because it is a weak extern).
    let media_video = unsafe { AVMediaTypeVideo }?;
    let devices = unsafe { AVCaptureDevice::devicesWithMediaType(media_video) };
    for i in 0..devices.count() {
        let dev = devices.objectAtIndex(i);
        let name = unsafe { dev.localizedName() }.to_string();
        if name == LEAP_NAME {
            return Some(dev);
        }
    }
    None
}

impl Backend for AvfBackend {
    fn enumerate(&self) -> Result<Vec<DeviceInfo>, Error> {
        let mut out = Vec::new();
        if let Some(dev) = find_leap_device() {
            let unique = unsafe { dev.uniqueID() }.to_string();
            out.push(DeviceInfo {
                model: DeviceModel::from_ids(VID_LEAP, PID_LMC),
                vid: VID_LEAP,
                pid: PID_LMC,
                serial: None,
                bus_info: "avfoundation".to_owned(),
                backend_id: format!("avf:{unique}"),
            });
        }
        Ok(out)
    }

    fn open(&self, info: &DeviceInfo) -> Result<Box<dyn DeviceHandle>, Error> {
        let dev = find_leap_device()
            .ok_or(Error::Unsupported("Leap camera not found via AVFoundation"))?;
        let unique = unsafe { dev.uniqueID() }.to_string();
        if info.backend_id != format!("avf:{unique}") {
            return Err(Error::NoDevice);
        }
        Ok(Box::new(AvfHandle { device: dev }))
    }
}

struct AvfHandle {
    device: Retained<AVCaptureDevice>,
}

// The device handle is configured from a single thread before streaming; the
// session then drives its own dispatch queue. Safe to move to the Device.
unsafe impl Send for AvfHandle {}

impl DeviceHandle for AvfHandle {
    fn split(self: Box<Self>) -> (Box<dyn ControlPath>, Box<dyn StreamPath>) {
        let shared = Arc::new(AvfSession::new(self.device));
        (
            Box::new(AvfControlPath {
                session: Arc::clone(&shared),
            }),
            Box::new(AvfStreamPath {
                session: shared,
                fid: false,
                pending: Vec::new(),
                offset: 0,
            }),
        )
    }
}

/// The live capture object graph, kept alive together for the session's
/// lifetime and torn down as a unit.
struct Running {
    session: Retained<AVCaptureSession>,
    _output: Retained<AVCaptureVideoDataOutput>,
    _input: Retained<AVCaptureDeviceInput>,
    _delegate: Retained<Delegate>,
}

/// Shared capture-session state between the control and stream halves.
struct AvfSession {
    device: Retained<AVCaptureDevice>,
    running: Mutex<Option<Running>>,
    queue: Arc<FrameQueue>,
}
// The Objective-C objects are only touched under the mutex / on the session's
// own dispatch queue; the session is thread-safe for start/stop.
unsafe impl Send for AvfSession {}
unsafe impl Sync for AvfSession {}

impl AvfSession {
    fn new(device: Retained<AVCaptureDevice>) -> Self {
        AvfSession {
            device,
            running: Mutex::new(None),
            queue: FrameQueue::new(4),
        }
    }
}

struct AvfControlPath {
    session: Arc<AvfSession>,
}

impl ControlPath for AvfControlPath {
    fn control_out(&mut self, _w: ControlWrite) -> Result<(), Error> {
        Err(Error::Unsupported(
            "vendor controls are not available through the AVFoundation backend",
        ))
    }
    fn control_in(&mut self, _unit_id: u8, _selector: u8, _len: u16) -> Result<Vec<u8>, Error> {
        Err(Error::Unsupported(
            "calibration read is not available through the AVFoundation backend; \
             dump calibration with the USB backend on Linux/Windows",
        ))
    }
    fn negotiate(&mut self, mode: &VideoMode) -> Result<ProbeCommit, Error> {
        start_capture(&self.session, mode)?;
        let mut pc = ProbeCommit::for_mode(mode);
        pc.max_payload_transfer_size = AVF_PAYLOAD_SIZE;
        Ok(pc)
    }
}

struct AvfStreamPath {
    session: Arc<AvfSession>,
    fid: bool,
    pending: Vec<u8>,
    offset: usize,
}

impl StreamPath for AvfStreamPath {
    fn read_stream(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error> {
        if buf.len() < 13 {
            return Err(Error::Unsupported("stream buffer too small"));
        }
        // Refill from the frame queue when the current frame is exhausted.
        if self.offset >= self.pending.len() {
            match self.session.queue.pop(timeout) {
                Some(frame) => {
                    self.pending = frame;
                    self.offset = 0;
                }
                None => return Err(Error::Timeout),
            }
        }
        let remaining = self.pending.len() - self.offset;
        let chunk = remaining.min(buf.len() - 12);
        let eof = chunk == remaining;
        buf[0] = 12;
        let mut hdr = u8::from(self.fid);
        if eof {
            hdr |= 0x02;
        }
        buf[1] = hdr;
        buf[2..12].fill(0);
        buf[12..12 + chunk].copy_from_slice(&self.pending[self.offset..self.offset + chunk]);
        self.offset += chunk;
        if eof {
            self.fid = !self.fid;
        }
        Ok(12 + chunk)
    }

    fn stop_stream(&mut self) -> Result<(), Error> {
        stop_capture(&self.session);
        Ok(())
    }
}

/// Build the capture session with a data output + delegate and start it.
fn start_capture(sess: &Arc<AvfSession>, _mode: &VideoMode) -> Result<(), Error> {
    let mut guard = sess.running.lock().unwrap_or_else(|e| e.into_inner());
    if guard.is_some() {
        return Err(Error::Unsupported("a capture session is already running"));
    }
    // SAFETY: standard AVFoundation object-graph construction on the calling
    // thread; every `new`/init returns a retained object kept alive in the
    // `Running` struct for the duration of streaming.
    unsafe {
        let session = AVCaptureSession::new();
        let input = AVCaptureDeviceInput::deviceInputWithDevice_error(&sess.device)
            .map_err(|e| Error::Usb(format!("AVCaptureDeviceInput: {e:?}")))?;
        if !session.canAddInput(&input) {
            return Err(Error::Usb("session cannot add Leap input".to_owned()));
        }
        session.addInput(&input);

        let output = AVCaptureVideoDataOutput::new();
        output.setAlwaysDiscardsLateVideoFrames(true);
        let delegate = Delegate::new(Arc::clone(&sess.queue));
        let proto: &ProtocolObject<dyn AVCaptureVideoDataOutputSampleBufferDelegate> =
            ProtocolObject::from_ref(&*delegate);
        let dq = dispatch2::DispatchQueue::new("com.freeleap.avf", None);
        output.setSampleBufferDelegate_queue(Some(proto), Some(&dq));
        if !session.canAddOutput(&output) {
            return Err(Error::Usb("session cannot add video output".to_owned()));
        }
        session.addOutput(&output);

        session.startRunning();

        *guard = Some(Running {
            session,
            _output: output,
            _input: input,
            _delegate: delegate,
        });
    }
    Ok(())
}

fn stop_capture(sess: &Arc<AvfSession>) {
    let mut guard = sess.running.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(running) = guard.take() {
        unsafe { running.session.stopRunning() };
    }
    sess.queue.stop();
}
