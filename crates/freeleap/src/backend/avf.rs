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

use block2::RcBlock;
use objc2::rc::Retained;
use objc2::runtime::Bool;
use objc2::runtime::NSObjectProtocol;
use objc2::runtime::ProtocolObject;
use objc2::{define_class, msg_send, AnyThread, DeclaredClass};
use objc2_av_foundation::{
    AVAuthorizationStatus, AVCaptureConnection, AVCaptureDevice, AVCaptureDeviceInput,
    AVCaptureOutput, AVCaptureSession, AVCaptureSessionPresetInputPriority,
    AVCaptureVideoDataOutput, AVCaptureVideoDataOutputSampleBufferDelegate, AVMediaTypeVideo,
};
use objc2_core_foundation::{kCFRunLoopDefaultMode, CFRunLoop};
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
    /// Clear the stopped flag and any buffered frames so the queue can be
    /// reused for a fresh capture session.
    fn reset(&self) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.frames.clear();
        g.stopped = false;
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
            match copy_sample_buffer(sample_buffer) {
                Some(frame) => {
                    log::trace!("avf delegate: frame {} bytes", frame.len());
                    self.ivars().queue.push(frame);
                }
                None => log::debug!("avf delegate: fired but frame copy returned None"),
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
        log::debug!(
            "avf frame: {width}x{height} stride={stride} base_null={}",
            base.is_null()
        );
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

/// A `Retained<AVCaptureDevice>` moved to the capture thread. AVCaptureDevice
/// is safe to use from the single thread that owns the session; the wrapper
/// only asserts `Send` for the one-time hand-off.
struct SendDevice(Retained<AVCaptureDevice>);
unsafe impl Send for SendDevice {}

/// Shared capture-session state between the control and stream halves. The
/// AVFoundation object graph itself lives entirely on the capture thread
/// (which pumps a CFRunLoop — required for frame delivery); only the
/// thread-safe `FrameQueue` and control flags are shared here.
struct AvfSession {
    device: Retained<AVCaptureDevice>,
    queue: Arc<FrameQueue>,
    stop: Arc<std::sync::atomic::AtomicBool>,
    join: Mutex<Option<std::thread::JoinHandle<()>>>,
}
// `device` is only cloned (retained) under `&self` before being moved to the
// capture thread; the rest is `Send`/`Sync` already.
unsafe impl Send for AvfSession {}
unsafe impl Sync for AvfSession {}

impl AvfSession {
    fn new(device: Retained<AVCaptureDevice>) -> Self {
        AvfSession {
            device,
            queue: FrameQueue::new(4),
            stop: Arc::new(std::sync::atomic::AtomicBool::new(false)),
            join: Mutex::new(None),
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

/// Ensure the process has macOS camera (TCC) permission before streaming,
/// returning a clear, actionable error otherwise. A command-line tool never
/// gets frames without this — the OS silently withholds them — so we check
/// and (when undetermined) request access explicitly.
fn ensure_camera_access() -> Result<(), Error> {
    let media = unsafe { AVMediaTypeVideo }
        .ok_or(Error::Unsupported("AVMediaTypeVideo constant unavailable"))?;
    let status = unsafe { AVCaptureDevice::authorizationStatusForMediaType(media) };
    log::debug!("avf camera authorization status = {}", status.0);
    match status {
        AVAuthorizationStatus::Authorized => Ok(()),
        AVAuthorizationStatus::NotDetermined => {
            // Request access and block (on this non-main thread) for the
            // user's decision. A dialog appears only for a GUI-launched
            // responsible app; a bare CLI may be denied without a prompt.
            let (tx, rx) = std::sync::mpsc::channel();
            let handler = RcBlock::new(move |granted: Bool| {
                let _ = tx.send(granted.as_bool());
            });
            unsafe {
                AVCaptureDevice::requestAccessForMediaType_completionHandler(media, &handler);
            }
            match rx.recv_timeout(Duration::from_secs(60)) {
                Ok(true) => Ok(()),
                _ => Err(Error::Unsupported(
                    "camera access was not granted; enable Camera for your terminal in \
                     System Settings > Privacy & Security > Camera, then retry",
                )),
            }
        }
        _ => Err(Error::Unsupported(
            "camera access is denied for this process; enable Camera for your terminal (or \
             the app hosting it) in System Settings > Privacy & Security > Camera, quit and \
             reopen it, then retry",
        )),
    }
}

/// Start the capture session on a dedicated thread that owns the entire
/// AVFoundation object graph and pumps a CFRunLoop — the latter is required
/// on macOS for `AVCaptureVideoDataOutput` to actually deliver frames; a CLI
/// whose threads merely block on channels never gets a callback.
fn start_capture(sess: &Arc<AvfSession>, _mode: &VideoMode) -> Result<(), Error> {
    ensure_camera_access()?;
    let mut join = sess.join.lock().unwrap_or_else(|e| e.into_inner());
    if join.is_some() {
        return Err(Error::Unsupported("a capture session is already running"));
    }
    sess.stop.store(false, std::sync::atomic::Ordering::Relaxed);
    sess.queue.reset();

    let device = SendDevice(sess.device.clone());
    let queue = Arc::clone(&sess.queue);
    let stop = Arc::clone(&sess.stop);
    let (ready_tx, ready_rx) = std::sync::mpsc::channel::<Result<(), String>>();

    let handle = std::thread::Builder::new()
        .name("freeleap-avf".to_owned())
        .spawn(move || capture_thread(device, queue, stop, ready_tx))
        .map_err(Error::Io)?;

    // Wait for the thread to build the graph and start the session (or fail).
    match ready_rx.recv_timeout(Duration::from_secs(10)) {
        Ok(Ok(())) => {
            *join = Some(handle);
            Ok(())
        }
        Ok(Err(msg)) => {
            let _ = handle.join();
            Err(Error::Usb(msg))
        }
        Err(_) => {
            sess.stop.store(true, std::sync::atomic::Ordering::Relaxed);
            let _ = handle.join();
            Err(Error::Usb(
                "AVFoundation session did not start in time".to_owned(),
            ))
        }
    }
}

/// Body of the capture thread: build the graph, start the session, then pump
/// the run loop until asked to stop. All Objective-C objects are locals here
/// and are released when the thread exits.
fn capture_thread(
    device: SendDevice,
    queue: Arc<FrameQueue>,
    stop: Arc<std::sync::atomic::AtomicBool>,
    ready: std::sync::mpsc::Sender<Result<(), String>>,
) {
    use std::sync::atomic::Ordering;

    // SAFETY: the whole AVFoundation object graph is constructed and used on
    // this single thread; retained locals keep it alive for the loop.
    let built = unsafe {
        let session = AVCaptureSession::new();
        session.beginConfiguration();

        let input = match AVCaptureDeviceInput::deviceInputWithDevice_error(&device.0) {
            Ok(i) => i,
            Err(e) => {
                let _ = ready.send(Err(format!("AVCaptureDeviceInput: {e:?}")));
                return;
            }
        };
        if !session.canAddInput(&input) {
            let _ = ready.send(Err("session cannot add Leap input".to_owned()));
            return;
        }
        session.addInput(&input);

        // The Leap advertises only its own (non-standard) formats, so the
        // default "High" preset cannot be satisfied and the session would run
        // but deliver no frames. Input-priority lets the device's own active
        // format drive the output.
        let preset = AVCaptureSessionPresetInputPriority;
        if session.canSetSessionPreset(preset) {
            session.setSessionPreset(preset);
        }

        let output = AVCaptureVideoDataOutput::new();
        output.setAlwaysDiscardsLateVideoFrames(true);
        let delegate = Delegate::new(Arc::clone(&queue));
        let proto: &ProtocolObject<dyn AVCaptureVideoDataOutputSampleBufferDelegate> =
            ProtocolObject::from_ref(&*delegate);
        let dq = dispatch2::DispatchQueue::new("com.freeleap.avf", None);
        output.setSampleBufferDelegate_queue(Some(proto), Some(&dq));
        if !session.canAddOutput(&output) {
            let _ = ready.send(Err("session cannot add video output".to_owned()));
            return;
        }
        session.addOutput(&output);

        session.commitConfiguration();
        session.startRunning();

        let delegate_set = output.sampleBufferDelegate().is_some();
        let avail_formats = output.availableVideoCVPixelFormatTypes().count();
        let conns = output.connections();
        let (mut conn_active, mut conn_enabled, conn_count) = (false, false, conns.count());
        if conn_count > 0 {
            let c = conns.objectAtIndex(0);
            conn_active = c.isActive();
            conn_enabled = c.isEnabled();
        }
        log::debug!(
            "avf capture thread: running={} inputs={} outputs={} delegate_set={} \
             avail_formats={} connections={} conn_active={} conn_enabled={}",
            session.isRunning(),
            session.inputs().count(),
            session.outputs().count(),
            delegate_set,
            avail_formats,
            conn_count,
            conn_active,
            conn_enabled,
        );
        // Keep the graph alive for the run-loop duration.
        (session, input, output, delegate, dq)
    };

    let _ = ready.send(Ok(()));

    // Pump this thread's run loop so AVFoundation delivers sample buffers,
    // waking every 250 ms to check the stop flag. (`0` = don't return early
    // after a single source fires.)
    let mode = unsafe { kCFRunLoopDefaultMode };
    while !stop.load(Ordering::Relaxed) {
        let _ = CFRunLoop::run_in_mode(mode, 0.25, false);
    }

    unsafe { built.0.stopRunning() };
    queue.stop();
    drop(built);
}

fn stop_capture(sess: &Arc<AvfSession>) {
    sess.stop.store(true, std::sync::atomic::Ordering::Relaxed);
    let handle = sess.join.lock().unwrap_or_else(|e| e.into_inner()).take();
    if let Some(handle) = handle {
        let _ = handle.join();
    }
    sess.queue.stop();
}
