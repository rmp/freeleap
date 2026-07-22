# freeleap — Implementation Specification

Open-source, cross-platform (macOS / Linux / Windows) userspace driver and
application framework for the Leap Motion Controller. Rust workspace,
Apache-2.0. Protocol ground truth lives in `PROTOCOL.md` — when this document
and PROTOCOL.md disagree, PROTOCOL.md wins.

## Design principles

1. **Protocol logic is pure.** Everything that parses or encodes bytes lives
   in `freeleap-proto` with no I/O and no USB dependency — fully unit-testable.
2. **Transport is swappable.** A `Backend` trait isolates USB access; a
   `replay` backend plays recordings so every downstream crate, test, and app
   works without hardware.
3. **Hardware-free CI.** All tests run on fixtures/synthetic data on all
   three platforms.
4. **Clean room.** No code from leapuvc (proprietary SDK agreement) or
   OpenLeap (GPL-3). Vendor reference material may be consulted for *facts*
   only.

## Workspace layout

```
Cargo.toml               # [workspace] members = crates/* apps/*
rust-toolchain.toml      # stable
crates/
  freeleap-proto/        # pure protocol (no I/O)
  freeleap/              # core library: backends, devices, streaming
  freeleap-geom/         # V1 geometry: undistort/rectify/stereo depth
  freeleap-ffi/          # C ABI (cdylib+staticlib, cbindgen header)
  freeleap-py/           # PyO3 bindings (workspace member, built via maturin)
apps/
  freeleap-cli/          # `fleap` binary
  freeleap-viewer/       # minimal GUI viewer
fixtures/                # committed test fixtures (small!)
platform/
  linux/70-freeleap.rules
  windows/README.md      # WinUSB / Zadig guide
  macos/README.md
docs/                    # platform setup, firmware, architecture
.github/workflows/ci.yml
```

Workspace deps (pin at workspace level, `[workspace.dependencies]`):
`nusb` (0.2.x), `thiserror`, `log`, `serde`/`serde_json` (recordings +
calibration export), `clap` (cli), `minifb` (viewer), `pyo3` + `numpy` (py),
`crossbeam-channel` (core). Use current stable versions via `cargo add`;
avoid heavyweight deps (no tokio, no opencv, no image-processing crates in
core/geom — geom implements its own math).

---

## crates/freeleap-proto

`#![forbid(unsafe_code)]`. Modules and public API (signatures are normative;
bodies/private helpers are the implementer's choice):

### `ids`
```rust
pub const VID_LEAP: u16 = 0xf182;
pub const PID_LMC: u16 = 0x0003;
pub const VID_ULTRALEAP: u16 = 0x2936;
pub enum DeviceModel { Lmc, Dragonfly, Nightcrawler, Rigel, Sir170, ThreeDi, Lmc2, Unknown(u16,u16) }
impl DeviceModel { pub fn from_ids(vid: u16, pid: u16) -> Self; pub fn is_supported(&self) -> bool /* true only for Lmc */; pub fn name(&self) -> &'static str; }
```

### `modes`
```rust
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct VideoMode { pub frame_index: u8, pub width: u32, pub height: u32, pub frame_interval_100ns: u32 }
impl VideoMode { pub fn fps(&self) -> f64; pub fn interleaved_frame_len(&self) -> usize /* 2*w*h */; }
pub const MODES: [VideoMode; 6];                    // exact table from PROTOCOL.md §2
pub fn mode_by_resolution(w: u32, h: u32) -> Option<VideoMode>;
pub const DEFAULT_MODE: VideoMode;                  // 752x480
```

### `uvc` — minimal UVC 1.0 constants + probe/commit
```rust
pub mod request { pub const SET_CUR: u8 = 0x01; pub const GET_CUR: u8 = 0x81; pub const GET_MIN: u8 = 0x82; pub const GET_MAX: u8 = 0x83; }
pub mod selector { /* VS_PROBE_CONTROL=0x01, VS_COMMIT_CONTROL=0x02, CT_ZOOM_ABSOLUTE=0x0B, PU_* per PROTOCOL.md §4 */ }
pub const VC_INTERFACE: u8 = 0; pub const VS_INTERFACE: u8 = 1;
pub const CAMERA_TERMINAL_ID: u8 = 2; pub const PROCESSING_UNIT_ID: u8 = 5;
pub const STREAM_ENDPOINT: u8 = 0x83;

#[derive(Clone, Copy, Debug, Default)]
pub struct ProbeCommit { pub bm_hint: u16, pub format_index: u8, pub frame_index: u8, pub frame_interval: u32, pub max_video_frame_size: u32, pub max_payload_transfer_size: u32 /* remaining fields default 0 */ }
impl ProbeCommit {
    pub fn for_mode(mode: &VideoMode) -> Self;
    pub fn to_bytes(&self) -> [u8; 26];             // UVC 1.0 layout
    pub fn from_bytes(b: &[u8]) -> Result<Self, ProtoError>;  // accept 26 or 34 bytes
}
```

### `stream` — payload parsing / frame assembly
```rust
pub struct PayloadParser { /* expected_len, current buffer, fid state, counters */ }
pub struct RawFrame { pub data: Vec<u8> /* interleaved, len = 2*w*h */, pub pts: Option<u32>, pub fid: bool }
#[derive(Default, Clone, Copy, Debug)]
pub struct StreamStats { pub frames_ok: u64, pub frames_dropped: u64, pub payload_errors: u64 }
impl PayloadParser {
    pub fn new(mode: &VideoMode) -> Self;
    /// Feed one bulk transfer's bytes. May emit 0..n completed frames via `out`.
    pub fn push(&mut self, transfer: &[u8], out: &mut dyn FnMut(RawFrame));
    pub fn stats(&self) -> StreamStats;
}
```
Reassembly rules per PROTOCOL.md §3: 12-byte headers (honor bHeaderLength as
declared, guard ≥2 and ≤ transfer len), EOF/FID delimiting, ERR → drop frame,
wrong final size → drop and count. A transfer may contain exactly one payload
(bulk-mode UVC: one payload per transfer, split across many 512-byte USB
packets — the reader reads `max_payload_transfer_size`-sized chunks).

### `frame`
```rust
pub struct StereoFrame { pub width: u32, pub height: u32, pub left: Vec<u8>, pub right: Vec<u8>, pub meta: EmbeddedLine, pub pts: Option<u32> }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EmbeddedLine { pub dark_frame_label: u8, pub exposure: u16, pub gain: u8 }
pub fn deinterleave(raw: &RawFrame, mode: &VideoMode) -> Result<StereoFrame, ProtoError>;
pub fn parse_embedded_line(interleaved_last_12: &[u8; 12]) -> EmbeddedLine;   // formulas PROTOCOL.md §2.2
```

### `controls` — typed control encoding
```rust
pub enum Control {
    ExposureUs(u16),        // CT zoom-abs; clamp to >= 10
    AnalogGain(u8),         // PU gain, 16..=63
    DigitalGain(u8),        // PU brightness, 0..=16
    GammaEnabled(bool),     // PU gamma
    DarkFrameInterval(u16), // PU white-balance-temperature
    Hdr(bool), Rotate180(bool), LedLeft(bool), LedCenter(bool), LedRight(bool), VerticalCenter(u16), // PU contrast packed
}
pub struct ControlWrite { pub unit_id: u8, pub selector: u8, pub value: u16 }
impl Control { pub fn encode(&self) -> ControlWrite; }
// NOTE: no variant may emit contrast selector 6 (vertical zoom) — firmware crash. Enforce by construction + test.
pub mod calib_knock {
    pub const START_ADDR: u16 = 100; pub const LEN: usize = 156;
    pub fn address_write(addr: u16) -> super::ControlWrite;       // sharpness
    pub fn data_read_selector() -> (u8, u8);                      // (unit, saturation selector)
}
```

### `calib` — calibration blob parse + math
```rust
pub struct DeviceCalibration { pub version: u8, pub score: u8, pub timestamp: u32, pub baseline_mm: f32, pub q2_init: f32, pub left: CameraCalib, pub right: CameraCalib, pub checksum: u32 }
pub struct CameraCalib { pub focal: f32, pub offset: (f32, f32), pub tangential: (f32, f32), pub radial_undistort: [f32; 6], pub deprecated_focal: f32, pub deprecated_center: (f32, f32), pub cayley: [f32; 3] }
impl DeviceCalibration {
    pub fn parse(blob: &[u8]) -> Result<Self, ProtoError>;        // exactly 156 bytes, layout PROTOCOL.md §5
    pub fn to_json(&self) -> String;                              // serde
}
impl CameraCalib {
    pub fn camera_matrix(&self, width: u32, height: u32) -> [[f64; 3]; 3];   // §5.1 incl. 752 cx note
    pub fn rotation_matrix(&self) -> [[f64; 3]; 3];               // Cayley(−cayley), §5.3
    pub fn forward_distortion(&self) -> Result<[f64; 8], ProtoError>; // numeric inversion §5.2 → [k1,k2,p1,p2,k3,k4,k5,k6]
}
```
The inversion uses a small self-contained Levenberg–Marquardt / Gauss-Newton
least-squares fit (~100 lines, no external solver dep). Must round-trip: for
synthetic ground-truth coefficients, `forward_distortion` of the analytically
inverted set reproduces the forward warp within 1e-3 over the fit range.

### `error`
`pub enum ProtoError { … }` via `thiserror` (BadLength, BadHeader, BadBlob, FitDiverged, …).

### Fixtures & tests (in-crate)
`pub mod testgen` (behind `#[cfg(any(test, feature = "testgen"))]` — also used
by other crates' tests): builders that produce (a) synthetic interleaved
frames with a checkerboard/gradient pattern + valid embedded line, (b) a
synthetic UVC bulk byte stream (headers + payload splits + FID/EOF) for a
sequence of frames, (c) a synthetic 156-byte calibration blob from chosen
parameters. Unit tests cover: mode table, probe/commit round-trip, payload
parser (happy path, split payloads, ERR, short frame, FID-only delimiting,
garbage resync), deinterleave (even/odd), embedded line (bit formulas,
boundary values), control encoding (every variant, clamps, crash-selector
unrepresentable), calibration parse (offsets, endianness) and distortion
inversion round-trip, Cayley matrix (orthonormality, known-value case).

---

## crates/freeleap (core)

Public API:

```rust
pub use freeleap_proto as proto;

pub struct Context { /* holds chosen Backend */ }
impl Context {
    pub fn new() -> Result<Self, Error>;                          // default: UsbBackend
    pub fn with_backend(b: Box<dyn Backend>) -> Self;
    pub fn replay(path: &Path) -> Result<Self, Error>;            // ReplayBackend convenience
    pub fn devices(&self) -> Result<Vec<DeviceInfo>, Error>;
    pub fn open(&self, info: &DeviceInfo) -> Result<Device, Error>;
    pub fn open_first(&self) -> Result<Device, Error>;
}

#[derive(Clone, Debug)]
pub struct DeviceInfo { pub model: proto::ids::DeviceModel, pub vid: u16, pub pid: u16, pub serial: Option<String>, pub bus_info: String, pub backend_id: String }

pub struct Device { /* handle + stream state */ }
impl Device {
    pub fn info(&self) -> &DeviceInfo;
    pub fn read_calibration(&mut self) -> Result<proto::calib::DeviceCalibration, Error>;
    pub fn set_control(&mut self, c: proto::controls::Control) -> Result<(), Error>;
    pub fn start(&mut self, mode: proto::modes::VideoMode, listener: Box<dyn FrameListener>) -> Result<StreamHandle, Error>;
}

pub trait FrameListener: Send {
    fn on_frame(&mut self, frame: proto::frame::StereoFrame);
    fn on_error(&mut self, err: &Error) {}
}
pub struct StreamHandle { /* join + stop flag */ }
impl StreamHandle { pub fn stop(self); pub fn stats(&self) -> proto::stream::StreamStats; }

/// Polling adapter: bounded channel, drop-oldest.
pub struct SyncFrameGrabber { /* rx */ }
impl SyncFrameGrabber {
    pub fn pair(capacity: usize) -> (Box<dyn FrameListener>, SyncFrameGrabber);
    pub fn next_frame(&self, timeout: Duration) -> Result<proto::frame::StereoFrame, Error>;
}
```

### Backend trait (private-ish, `pub` for extensibility)
```rust
pub trait Backend: Send + Sync {
    fn enumerate(&self) -> Result<Vec<DeviceInfo>, Error>;
    fn open(&self, info: &DeviceInfo) -> Result<Box<dyn DeviceHandle>, Error>;
}
pub trait DeviceHandle: Send {
    fn control_out(&mut self, w: proto::controls::ControlWrite) -> Result<(), Error>;
    fn control_in(&mut self, unit_id: u8, selector: u8, len: u16) -> Result<Vec<u8>, Error>;
    fn negotiate(&mut self, mode: &proto::modes::VideoMode) -> Result<proto::uvc::ProbeCommit, Error>;
    /// Blocking read of one bulk chunk into `buf`; returns n. Called in a loop on the stream thread.
    fn read_stream(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error>;
    fn stop_stream(&mut self) -> Result<(), Error>;
}
```

### `backend::usb` (nusb)
- enumerate: `nusb::list_devices()`, filter by VID/PID table.
- open: claim interface 1 (and 0 for controls; detach kernel driver where
  supported — on Linux `detach_and_claim_interface`). Vendor control
  transfers per PROTOCOL.md §3/§4 addressing. Calibration knock: write
  address, `std::thread::sleep(4ms)`, read byte; retry each byte once on error.
- streaming: after commit, loop `read_bulk` with `max_payload_transfer_size`-
  sized buffers (fall back to 16 KiB if 0), feed `PayloadParser`, deliver
  frames. Deinterleave on the stream thread. Use nusb's blocking wait API
  (no async runtime).
- Document (doc-comment) macOS root requirement & Windows WinUSB requirement.
- Hotplug: `Context::watch()` (feature `hotplug`, nusb watch API) → mpsc of
  `HotplugEvent { Arrived(DeviceInfo), Left(String /*backend_id*/) }`. If the
  nusb 0.2 API makes this painful, ship enumerate-diff polling instead —
  same public type.

### `backend::replay` + recording
Container format `.flr` (freeleap recording), versioned:
```
magic "FLR1" | u32 header_len | header JSON (mode, calibration blob hex?, meta)
repeat: u32 chunk_len | chunk = one raw interleaved frame (2*w*h bytes)
EOF
```
- `Recorder::create(path, mode, Option<&DeviceCalibration-raw-blob>)`,
  `.write_frame(&RawFrame)`, `.finish()`.
- `ReplayBackend::open(path)` presents a `DeviceInfo` (model Lmc,
  backend_id "replay:<path>") whose `DeviceHandle` replays frames paced to
  the mode's fps (and loops), synthesizes `read_calibration` from the stored
  blob (error if absent), accepts+ignores `set_control`.
- `read_stream` for replay yields *synthetic UVC payloads* built with
  `proto::testgen`-style header writer so the full parser path is exercised.

### macOS AVFoundation backend — **stub only in this pass**
Module `backend::avf` behind `feature = "avf"` (off by default): types +
`Error::Unsupported("avf backend not yet implemented; use sudo with the usb backend or a replay file")`.
Rationale documented in `docs/platform-macos.md`.

### Tests
Unit: recording round-trip (write N synthetic frames → replay → identical),
grabber drop-oldest, stream thread stop/join, control plumbing via a
`MockBackend` (in-crate test util) asserting exact ControlWrite sequences for
calibration knock (156 writes+reads, ≥4 ms modeled clock — don't actually
sleep 624 ms in tests; inject a sleeper fn), negotiate builds correct
probe/commit bytes.

---

## crates/freeleap-geom

Pure Rust (f32 images as `Vec<u8>`/`Vec<f32>` + width/height; no image crate).

```rust
pub struct RectifyMaps { pub width: u32, pub height: u32, /* per-pixel source coords, f32 x/y planes */ }
pub fn build_rectify_maps(cam: &CameraCalib, width: u32, height: u32) -> Result<RectifyMaps, GeomError>;
pub fn remap_bilinear(src: &[u8], src_w: u32, src_h: u32, maps: &RectifyMaps) -> Vec<u8>;

pub struct StereoRectifier { pub left: RectifyMaps, pub right: RectifyMaps, pub q: [[f64;4];4] /* reprojection */ }
impl StereoRectifier { pub fn new(calib: &DeviceCalibration, width: u32, height: u32) -> Result<Self, GeomError>;
                       pub fn rectify(&self, frame: &StereoFrame) -> RectifiedPair; }

pub struct BlockMatcher { pub block_size: u32 /* odd, default 9 */, pub min_disparity: u32, pub num_disparities: u32 /* default 64 */, pub uniqueness_ratio: f32 }
impl BlockMatcher { pub fn compute(&self, rect: &RectifiedPair) -> DisparityMap; }  // SAD + left-right consistency + subpixel (parabola)
pub struct DisparityMap { pub width: u32, pub height: u32, pub data: Vec<f32> /* NaN = invalid */ }

pub fn disparity_to_points(d: &DisparityMap, rectifier: &StereoRectifier) -> Vec<[f32; 3]>; // mm, camera space
pub fn write_ply(points: &[[f32;3]], path: &Path) -> io::Result<()>;
pub fn disparity_to_gray(d: &DisparityMap) -> Vec<u8>;  // normalized visualization
```

Map construction = leapuvc pipeline reimplemented (PROTOCOL.md §5.1–5.3):
for each destination pixel, normalized ray via K⁻¹, rotate by camera R,
apply forward distortion (from `forward_distortion()`), project via K →
source coordinate. Tests: synthetic scene — generate a known 3D plane/points,
project through ground-truth K/distortion/R into synthetic L/R images,
rectify, block-match, assert recovered depth within tolerance (e.g. median
error < 5% at 300 mm); remap identity when distortion = 0 and R = I;
Q-matrix reprojection consistency.

---

## apps/freeleap-cli (`fleap` binary)

clap subcommands, all must work against `--replay <file>`:
- `fleap list` — enumerate (usb + note for unsupported models)
- `fleap info` — descriptors/mode table/firmware hints for first device
- `fleap calib [--json] [--raw out.bin]` — read + parse + print
- `fleap record -o file.flr [--mode 752x480] [--seconds N | --frames N] [--exposure US --gain G --leds on|off]`
- `fleap play file.flr --stats` — decode recording, print fps/frame stats
- `fleap stream --stats [--seconds N]` — live stats (frames/s, drops, embedded line)
- `fleap set <control> <value>` — one-shot control write (exposure, gain, dgain, gamma, dark-interval, leds, hdr, rotate)
- `fleap depth --replay file.flr -o out.ply [--frame N] [--png disparity.png]` — geom pipeline; PNG via minimal self-written PGM/PNG (PGM is fine — `out.pgm`)
- integration test: run `depth` + `play` against a small committed fixture
  `.flr` (generated by `proto::testgen`, ~5 frames 640×120 to stay tiny) and
  a synthetic calibration blob.

## apps/freeleap-viewer

minifb window: left|right side-by-side grayscale; keys: e/E exposure ±,
g/G gain, l cycle LEDs, h HDR, d toggle disparity view (uses geom), q quit.
`--replay file.flr` for hardware-free demo. Keep it < ~400 lines.

---

## crates/freeleap-ffi

cdylib + staticlib named `freeleap`. C API (prefix `fl_`):
context new/free, devices list (count + get into caller struct), open/free,
read_calibration (into flat C struct), set_control(enum tag + value),
start/stop with callback `void (*fl_frame_cb)(const fl_stereo_frame*, void* user)`
(frame data valid only during callback), and `fl_last_error_message()`
(thread-local). `build.rs` runs cbindgen → `include/freeleap.h` (commit the
generated header too). Smoke test: a tiny C program in `examples/` compiled
in CI (linux) against the staticlib replaying the fixture.

## crates/freeleap-py

PyO3 0.2x + numpy. `freeleap` module: `Context()`, `.devices()`,
`.open_first()`, `Device.read_calibration() -> dict`,
`Device.set_control(name, value)`, `Device.stream(mode=(752,480))` context
manager yielding `(left: np.ndarray[h,w] u8, right, meta dict)` via the
SyncFrameGrabber; `freeleap.replay(path)`. `pyproject.toml` + maturin. Not in
default workspace build if pyo3 linkage complicates `cargo test --workspace`
(use `[workspace] default-members` excluding it; CI builds it in a dedicated
job with maturin).

---

## Platform & docs deliverables

- `platform/linux/70-freeleap.rules` — uaccess-tagged rules for f182:0003,
  04b4:00f3/4720, 2936:* (documented install instructions)
- `platform/windows/README.md` — Zadig/WinUSB rebind guide (whole device),
  what breaks (device stops being a normal camera), how to revert
- `platform/macos/README.md` — reality: system UVCService holds the device;
  run `sudo fleap …` for raw access; AVF cooperative backend = roadmap
- `docs/firmware.md` — firmware ≥1.7.1 requirement, LeapUVC unlock history,
  proprietary tools not redistributable, how to check firmware (bcdDevice /
  behavior), Cypress bootloader recovery pointers
- `docs/architecture.md` — crate map, threading model, backend trait, data flow diagram (ASCII)
- `README.md` — project story (EOL device, clean-room), status matrix
  (works/planned per OS), quickstart per platform, roadmap V0→V3, related-
  projects table, license & clean-room note
- `CONTRIBUTING.md` — clean-room policy (no leapuvc/OpenLeap code), test
  policy, how to capture USB traces for protocol work
- `.github/workflows/ci.yml` — jobs: {ubuntu, macos, windows} × {fmt, clippy
  -D warnings, build, test}; linux extra: ffi C example compile+run, docs
  link check optional; python job (maturin build + import smoke on ubuntu)

## Conventions

- Edition 2021, MSRV = stable-1y (document 1.85), `cargo fmt` clean,
  `cargo clippy -D warnings` clean.
- Errors: `thiserror` per crate; no `unwrap()`/`expect()` outside tests and
  `main.rs` argument handling.
- `unsafe` only where FFI demands (freeleap-ffi, avf); each block commented.
- Logging via `log` crate; apps init `env_logger`.
- Every public item documented; crate-level docs with examples that compile
  (`cargo test --doc`).
