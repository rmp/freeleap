//! Opened devices, controls, calibration readout, and the stream thread.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::Duration;

use crate::backend::{ControlPath, StreamPath};
use crate::proto::calib::DeviceCalibration;
use crate::proto::controls::{calib_knock, Control};
use crate::proto::frame::{deinterleave, StereoFrame};
use crate::proto::modes::VideoMode;
use crate::proto::stream::{PayloadParser, StreamStats};
use crate::{DeviceInfo, Error};

/// Fallback bulk transfer size when the device reports
/// `dwMaxPayloadTransferSize == 0`.
const FALLBACK_TRANSFER_LEN: usize = 16 * 1024;
/// How long one stream read may block before the stop flag is re-checked.
const STREAM_READ_TIMEOUT: Duration = Duration::from_millis(250);

/// The parking slot the stream half lives in while no stream runs.
type StreamSlot = Arc<Mutex<Option<Box<dyn StreamPath>>>>;
/// Injectable sleep, so tests model the calibration-knock settling time
/// instead of actually sleeping 156 × 4 ms.
type Sleeper = Box<dyn Fn(Duration) + Send>;

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Receives frames (and stream errors) from the stream thread.
///
/// Callbacks run **on the stream thread**; keep them fast or frames will
/// back up in the device. For a polling API use
/// [`SyncFrameGrabber`](crate::SyncFrameGrabber).
pub trait FrameListener: Send {
    /// A complete, deinterleaved stereo frame arrived.
    fn on_frame(&mut self, frame: StereoFrame);
    /// The stream hit an error. Fatal errors ([`Error::Disconnected`],
    /// transport failures) end the stream after this callback;
    /// [`Error::Timeout`] is never reported.
    fn on_error(&mut self, err: &Error) {
        let _ = err;
    }
}

/// An opened device: control path plus the (parked) stream path.
pub struct Device {
    info: DeviceInfo,
    control: Box<dyn ControlPath>,
    stream_slot: StreamSlot,
    sleeper: Sleeper,
}

impl Device {
    pub(crate) fn new(
        info: DeviceInfo,
        control: Box<dyn ControlPath>,
        stream: Box<dyn StreamPath>,
    ) -> Self {
        Device {
            info,
            control,
            stream_slot: Arc::new(Mutex::new(Some(stream))),
            sleeper: Box::new(std::thread::sleep),
        }
    }

    /// Replace the sleep function used for calibration-knock settling
    /// (test hook: model the ≥4 ms delays instead of sleeping them).
    #[cfg(test)]
    pub(crate) fn set_sleeper(&mut self, s: Sleeper) {
        self.sleeper = s;
    }

    /// Identity of this device.
    pub fn info(&self) -> &DeviceInfo {
        &self.info
    }

    /// Read and parse the factory stereo calibration via "property
    /// knocking" (PROTOCOL.md §5): for each of the 156 byte addresses,
    /// write the address to the PU sharpness control, wait the backend's
    /// settling time (≥ 4 ms on hardware), then read the byte back from the
    /// PU saturation control. Each byte is retried once on error.
    ///
    /// Works on any backend; the replay backend answers from the blob
    /// stored in the recording (and errors if the recording has none).
    pub fn read_calibration(&mut self) -> Result<DeviceCalibration, Error> {
        let settle = self.control.knock_settle_time();
        let mut blob = [0u8; calib_knock::LEN];
        for (i, slot) in blob.iter_mut().enumerate() {
            let addr = calib_knock::START_ADDR + i as u16;
            *slot = match self.knock_byte(addr, settle) {
                Ok(b) => b,
                // Retry each byte once on error.
                Err(_) => self.knock_byte(addr, settle)?,
            };
        }
        Ok(DeviceCalibration::parse(&blob)?)
    }

    fn knock_byte(&mut self, addr: u16, settle: Duration) -> Result<u8, Error> {
        self.control.control_out(calib_knock::address_write(addr))?;
        if !settle.is_zero() {
            (self.sleeper)(settle);
        }
        let (unit, sel) = calib_knock::data_read_selector();
        let data = self.control.control_in(unit, sel, 2)?;
        data.first()
            .copied()
            .ok_or_else(|| Error::Usb("empty calibration data read".to_owned()))
    }

    /// Write one vendor control.
    ///
    /// Works both before and **during** streaming (live exposure/gain/LED
    /// changes): the control pipe is independent of the stream pipe and is
    /// never blocked by an in-flight bulk read.
    pub fn set_control(&mut self, c: Control) -> Result<(), Error> {
        self.control.control_out(c.encode())
    }

    /// Negotiate `mode`, then spawn the stream thread: it keeps the bulk
    /// pipe busy, reassembles payloads with a
    /// [`PayloadParser`], deinterleaves each frame, and calls the listener.
    ///
    /// Returns [`Error::Unsupported`] if a stream is already running. After
    /// [`StreamHandle::stop`] (or a fatal stream error) the stream path is
    /// parked back into the device, so streaming can be restarted.
    pub fn start(
        &mut self,
        mode: VideoMode,
        listener: Box<dyn FrameListener>,
    ) -> Result<StreamHandle, Error> {
        let path = lock(&self.stream_slot)
            .take()
            .ok_or(Error::Unsupported("a stream is already running"))?;
        let negotiated = match self.control.negotiate(&mode) {
            Ok(pc) => pc,
            Err(e) => {
                *lock(&self.stream_slot) = Some(path);
                return Err(e);
            }
        };
        let buf_len = if negotiated.max_payload_transfer_size == 0 {
            FALLBACK_TRANSFER_LEN
        } else {
            negotiated.max_payload_transfer_size as usize
        };

        let stop = Arc::new(AtomicBool::new(false));
        let stats = Arc::new(Mutex::new(StreamStats::default()));
        let thread_stop = Arc::clone(&stop);
        let thread_stats = Arc::clone(&stats);
        let slot = Arc::clone(&self.stream_slot);
        // Hand the stream path to the thread over a channel *after* the
        // spawn succeeds, so a spawn failure (resource exhaustion) can park
        // the path back into the slot rather than dropping it and bricking
        // future starts — mirroring the negotiate-failure branch above.
        let (path_tx, path_rx) = std::sync::mpsc::channel::<Box<dyn StreamPath>>();
        let join = match std::thread::Builder::new()
            .name("freeleap-stream".to_owned())
            .spawn(move || {
                let Ok(path) = path_rx.recv() else { return };
                stream_thread(
                    path,
                    mode,
                    listener,
                    thread_stop,
                    thread_stats,
                    slot,
                    buf_len,
                )
            }) {
            Ok(join) => join,
            Err(e) => {
                *lock(&self.stream_slot) = Some(path);
                return Err(Error::Io(e));
            }
        };
        // Spawn succeeded; the thread is blocked on the channel. If the send
        // fails the thread already died — park the path back and report it.
        if let Err(err) = path_tx.send(path) {
            *lock(&self.stream_slot) = Some(err.0);
            let _ = join.join();
            return Err(Error::Usb("stream thread failed to start".to_owned()));
        }
        Ok(StreamHandle {
            stop,
            stats,
            join: Some(join),
        })
    }
}

/// Body of the stream thread. On exit (stop request or fatal error) the
/// stream path is parked back into the device's slot.
fn stream_thread(
    mut path: Box<dyn StreamPath>,
    mode: VideoMode,
    mut listener: Box<dyn FrameListener>,
    stop: Arc<AtomicBool>,
    stats: Arc<Mutex<StreamStats>>,
    slot: StreamSlot,
    buf_len: usize,
) {
    let mut parser = PayloadParser::new(&mode);
    let mut buf = vec![0u8; buf_len];
    let mut frames: Vec<crate::proto::stream::RawFrame> = Vec::new();
    while !stop.load(Ordering::Relaxed) {
        match path.read_stream(&mut buf, STREAM_READ_TIMEOUT) {
            Ok(n) => {
                parser.push(&buf[..n], &mut |raw| frames.push(raw));
                *lock(&stats) = parser.stats();
                for raw in frames.drain(..) {
                    match deinterleave(&raw, &mode) {
                        Ok(frame) => listener.on_frame(frame),
                        Err(e) => listener.on_error(&Error::Proto(e)),
                    }
                }
            }
            Err(Error::Timeout) => continue,
            Err(e) => {
                log::error!("stream error: {e}");
                listener.on_error(&e);
                break;
            }
        }
    }
    if let Err(e) = path.stop_stream() {
        log::warn!("stop_stream failed: {e}");
    }
    *lock(&slot) = Some(path);
}

/// Handle to a running stream: stop flag + thread join + shared stats.
///
/// Dropping the handle also stops the stream (and joins the thread), so a
/// leaked temporary can't leave a detached reader running.
pub struct StreamHandle {
    stop: Arc<AtomicBool>,
    stats: Arc<Mutex<StreamStats>>,
    join: Option<JoinHandle<()>>,
}

impl StreamHandle {
    /// Signal the stream thread to stop and join it. The stream path is
    /// parked back into the [`Device`], which may then start a new stream.
    pub fn stop(mut self) {
        self.shutdown();
    }

    /// Current parser counters (frames ok/dropped, payload errors).
    pub fn stats(&self) -> StreamStats {
        *lock(&self.stats)
    }

    fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(join) = self.join.take() {
            if join.join().is_err() {
                log::error!("stream thread panicked");
            }
        }
    }
}

impl Drop for StreamHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}
