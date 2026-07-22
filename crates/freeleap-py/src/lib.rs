//! # freeleap-py — Python bindings for the freeleap driver
//!
//! Built with maturin; the import name is `freeleap` (see `pyproject.toml`)
//! even though the cdylib is `libfreeleap_py.*`.
//!
//! ```python
//! import freeleap
//!
//! ctx = freeleap.replay("fixtures/tiny.flr")   # or freeleap.Context() for USB
//! dev = ctx.open_first()
//! print(dev.read_calibration()["baseline_mm"])
//! with dev.stream(mode=(640, 120)) as stream:
//!     for left, right, meta in stream:         # left/right: np.ndarray[h, w] u8
//!         print(left.shape, meta["exposure"])
//!         break
//! ```

use std::path::PathBuf;
use std::time::Duration;

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray2};
use pyo3::exceptions::{PyOSError, PyRuntimeError, PyStopIteration, PyTimeoutError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyDict;

use freeleap::proto::calib::{CameraCalib, DeviceCalibration};
use freeleap::proto::controls::Control;
use freeleap::proto::frame::StereoFrame;
use freeleap::proto::modes;
use freeleap::{
    Context as CoreContext, Device as CoreDevice, Error as CoreError, StreamHandle,
    SyncFrameGrabber,
};

/// How long each blocking wait for a frame lasts before we wake up to check
/// for Python signals (Ctrl-C) and try again.
const NEXT_FRAME_POLL: Duration = Duration::from_millis(250);
/// Bounded frame channel depth (drop-oldest under backpressure).
const GRABBER_CAPACITY: usize = 4;

fn core_err(err: CoreError) -> PyErr {
    match err {
        CoreError::Timeout => PyTimeoutError::new_err("timed out waiting for a frame"),
        CoreError::Io(io) => PyOSError::new_err(io.to_string()),
        other => PyRuntimeError::new_err(other.to_string()),
    }
}

fn camera_dict<'py>(py: Python<'py>, cam: &CameraCalib) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("focal", cam.focal)?;
    d.set_item("offset", cam.offset)?;
    d.set_item("tangential", cam.tangential)?;
    d.set_item("radial_undistort", cam.radial_undistort.to_vec())?;
    d.set_item("deprecated_focal", cam.deprecated_focal)?;
    d.set_item("deprecated_center", cam.deprecated_center)?;
    d.set_item("cayley", cam.cayley.to_vec())?;
    Ok(d)
}

fn calibration_dict<'py>(
    py: Python<'py>,
    calib: &DeviceCalibration,
) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("version", calib.version)?;
    d.set_item("score", calib.score)?;
    d.set_item("timestamp", calib.timestamp)?;
    d.set_item("baseline_mm", calib.baseline_mm)?;
    d.set_item("q2_init", calib.q2_init)?;
    d.set_item("left", camera_dict(py, &calib.left)?)?;
    d.set_item("right", camera_dict(py, &calib.right)?)?;
    d.set_item("checksum", calib.checksum)?;
    Ok(d)
}

fn u16_arg(name: &str, value: i64) -> PyResult<u16> {
    u16::try_from(value)
        .map_err(|_| PyValueError::new_err(format!("{name}: value {value} out of range 0..=65535")))
}

fn u8_arg(name: &str, value: i64) -> PyResult<u8> {
    u8::try_from(value)
        .map_err(|_| PyValueError::new_err(format!("{name}: value {value} out of range 0..=255")))
}

/// Map a control name + integer value onto one or more typed writes.
/// Accepts the same names as `fleap set`, with `-`/`_` interchangeable.
fn controls_for(name: &str, value: i64) -> PyResult<Vec<Control>> {
    let key = name.to_ascii_lowercase().replace('-', "_");
    let on = value != 0;
    Ok(match key.as_str() {
        "exposure" | "exposure_us" => vec![Control::ExposureUs(u16_arg(&key, value)?)],
        "gain" | "analog_gain" => vec![Control::AnalogGain(u8_arg(&key, value)?)],
        "dgain" | "digital_gain" => vec![Control::DigitalGain(u8_arg(&key, value)?)],
        "gamma" => vec![Control::GammaEnabled(on)],
        "dark_interval" | "dark_frame_interval" => {
            vec![Control::DarkFrameInterval(u16_arg(&key, value)?)]
        }
        "hdr" => vec![Control::Hdr(on)],
        "rotate" | "rotate180" => vec![Control::Rotate180(on)],
        "led_left" => vec![Control::LedLeft(on)],
        "led_center" => vec![Control::LedCenter(on)],
        "led_right" => vec![Control::LedRight(on)],
        "leds" => vec![
            Control::LedLeft(on),
            Control::LedCenter(on),
            Control::LedRight(on),
        ],
        "vertical_center" => vec![Control::VerticalCenter(u16_arg(&key, value)?)],
        other => {
            return Err(PyValueError::new_err(format!(
                "unknown control '{other}' (expected exposure, gain, dgain, gamma, \
                 dark_interval, hdr, rotate, led_left, led_center, led_right, leds \
                 or vertical_center)"
            )))
        }
    })
}

type FrameTuple<'py> = (
    Bound<'py, PyArray2<u8>>,
    Bound<'py, PyArray2<u8>>,
    Bound<'py, PyDict>,
);

fn frame_tuple(py: Python<'_>, frame: StereoFrame) -> PyResult<FrameTuple<'_>> {
    let (h, w) = (frame.height as usize, frame.width as usize);
    let shape_err = |e: numpy::ndarray::ShapeError| PyRuntimeError::new_err(e.to_string());
    let left = Array2::from_shape_vec((h, w), frame.left)
        .map_err(shape_err)?
        .into_pyarray(py);
    let right = Array2::from_shape_vec((h, w), frame.right)
        .map_err(shape_err)?
        .into_pyarray(py);
    let meta = PyDict::new(py);
    meta.set_item("dark_frame_label", frame.meta.dark_frame_label)?;
    meta.set_item("exposure", frame.meta.exposure)?;
    meta.set_item("gain", frame.meta.gain)?;
    meta.set_item("pts", frame.pts)?;
    Ok((left, right, meta))
}

/// Library context: enumerates devices over USB (`Context()`) or replays a
/// `.flr` recording (`freeleap.replay(path)`).
#[pyclass(unsendable)]
struct Context {
    inner: CoreContext,
}

#[pymethods]
impl Context {
    #[new]
    fn new() -> PyResult<Self> {
        Ok(Self {
            inner: CoreContext::new().map_err(core_err)?,
        })
    }

    /// List detected devices as dicts (model, supported, vid, pid, serial,
    /// bus_info, backend_id).
    fn devices<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let mut out = Vec::new();
        for info in self.inner.devices().map_err(core_err)? {
            let d = PyDict::new(py);
            d.set_item("model", info.model.name())?;
            d.set_item("supported", info.model.is_supported())?;
            d.set_item("vid", info.vid)?;
            d.set_item("pid", info.pid)?;
            d.set_item("serial", info.serial.clone())?;
            d.set_item("bus_info", info.bus_info.clone())?;
            d.set_item("backend_id", info.backend_id.clone())?;
            out.push(d);
        }
        Ok(out)
    }

    /// Open the first supported device.
    fn open_first(&self) -> PyResult<Device> {
        Ok(Device {
            inner: self.inner.open_first().map_err(core_err)?,
        })
    }
}

/// An open device: calibration readout, control writes and streaming.
#[pyclass(unsendable)]
struct Device {
    inner: CoreDevice,
}

#[pymethods]
impl Device {
    /// Read and parse the on-device factory stereo calibration into a
    /// nested dict (~0.7 s on hardware, instant on replay).
    fn read_calibration<'py>(&mut self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let calib = self.inner.read_calibration().map_err(core_err)?;
        calibration_dict(py, &calib)
    }

    /// Write one control by name, e.g. `dev.set_control("exposure", 2500)`.
    /// Boolean controls treat any nonzero value as on. Works while
    /// streaming. `"leds"` switches all three LEDs at once.
    fn set_control(&mut self, name: &str, value: i64) -> PyResult<()> {
        for control in controls_for(name, value)? {
            self.inner.set_control(control).map_err(core_err)?;
        }
        Ok(())
    }

    /// Start streaming. Returns a `Stream` usable both as a context manager
    /// and as an iterator of `(left, right, meta)` tuples, where `left` and
    /// `right` are `numpy.ndarray[h, w]` of dtype uint8.
    #[pyo3(signature = (mode = (752, 480)))]
    fn stream(&mut self, mode: (u32, u32)) -> PyResult<Stream> {
        let (w, h) = mode;
        let video_mode = modes::mode_by_resolution(w, h).ok_or_else(|| {
            PyValueError::new_err(format!(
                "no video mode {w}x{h} (expected 640/752 x 480/240/120)"
            ))
        })?;
        let (listener, grabber) = SyncFrameGrabber::pair(GRABBER_CAPACITY);
        let handle = self.inner.start(video_mode, listener).map_err(core_err)?;
        Ok(Stream {
            handle: Some(handle),
            grabber: Some(grabber),
        })
    }
}

/// A running stream; iterate to receive frames, use as a context manager
/// (or call `stop()`) to end streaming.
#[pyclass(unsendable)]
struct Stream {
    handle: Option<StreamHandle>,
    grabber: Option<SyncFrameGrabber>,
}

impl Stream {
    fn stop_inner(&mut self) {
        self.grabber = None;
        if let Some(handle) = self.handle.take() {
            handle.stop();
        }
    }
}

#[pymethods]
impl Stream {
    fn __enter__(slf: PyRef<'_, Self>) -> PyRef<'_, Self> {
        slf
    }

    fn __exit__(
        &mut self,
        _exc_type: Option<Bound<'_, PyAny>>,
        _exc_value: Option<Bound<'_, PyAny>>,
        _traceback: Option<Bound<'_, PyAny>>,
    ) -> bool {
        self.stop_inner();
        false
    }

    fn __iter__(slf: PyRef<'_, Self>) -> PyRef<'_, Self> {
        slf
    }

    /// Blocks until the next frame. Per-wait timeouts are retried forever
    /// (checking for Ctrl-C in between); any other stream error raises.
    fn __next__<'py>(&mut self, py: Python<'py>) -> PyResult<FrameTuple<'py>> {
        let grabber = self
            .grabber
            .as_ref()
            .ok_or_else(|| PyStopIteration::new_err("stream is stopped"))?;
        loop {
            // Release the GIL while blocking on the frame channel.
            match py.allow_threads(|| grabber.next_frame(NEXT_FRAME_POLL)) {
                Ok(frame) => return frame_tuple(py, frame),
                Err(CoreError::Timeout) => py.check_signals()?,
                Err(other) => return Err(core_err(other)),
            }
        }
    }

    /// Stream statistics: `{"frames_ok", "frames_dropped", "payload_errors"}`.
    fn stats<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let handle = self
            .handle
            .as_ref()
            .ok_or_else(|| PyRuntimeError::new_err("stream is stopped"))?;
        let stats = handle.stats();
        let d = PyDict::new(py);
        d.set_item("frames_ok", stats.frames_ok)?;
        d.set_item("frames_dropped", stats.frames_dropped)?;
        d.set_item("payload_errors", stats.payload_errors)?;
        Ok(d)
    }

    /// Stop streaming and join the stream thread (idempotent; also invoked
    /// by `__exit__`).
    fn stop(&mut self) {
        self.stop_inner();
    }
}

/// Open a `.flr` recording as a hardware-free replay context.
#[pyfunction]
fn replay(path: PathBuf) -> PyResult<Context> {
    Ok(Context {
        inner: CoreContext::replay(&path).map_err(core_err)?,
    })
}

#[pymodule]
#[pyo3(name = "freeleap")]
// The Python module is `freeleap`, but the Rust function can't be — that
// would shadow the `freeleap` core crate this module is built from. `name`
// sets the `PyInit_freeleap` symbol maturin expects.
fn freeleap_module(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Context>()?;
    m.add_class::<Device>()?;
    m.add_class::<Stream>()?;
    m.add_function(wrap_pyfunction!(replay, m)?)?;
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    Ok(())
}
