# Architecture

freeleap is a Cargo workspace built around one rule: **protocol logic is
pure**. Everything that parses or encodes bytes lives in `freeleap-proto`
with no I/O and no USB dependency; transports hide behind a small `Backend`
trait; and a replay backend makes every downstream crate, test, and app work
without hardware.

## Crate map

| Crate | Role | Depends on |
|---|---|---|
| `crates/freeleap-proto` | Pure protocol: device IDs, mode table, UVC probe/commit, payload parsing/frame assembly, deinterleave + embedded metadata line, typed control encoding, calibration blob parse + distortion inversion. `#![forbid(unsafe_code)]`, no I/O. Also `testgen` (feature-gated) synthetic-data builders and the `.flr` fixture writer. | — |
| `crates/freeleap` | Core library: `Context` / `Device` / `StreamHandle`, the `Backend` trait, `backend::usb` (nusb), `backend::replay` + `Recorder`, `SyncFrameGrabber`, optional `hotplug` watch, `backend::avf` stub (feature `avf`). | proto |
| `crates/freeleap-geom` | V1 geometry: rectification maps from factory calibration, bilinear remap, SAD block matcher with subpixel, disparity → points, PLY writer. Depends **only** on proto (never on core). | proto |
| `crates/freeleap-ffi` | C ABI (`fl_*`), cdylib + staticlib named `libfreeleap`, cbindgen header at `include/freeleap.h`. | core |
| `crates/freeleap-py` | PyO3 bindings, import name `freeleap` (built with maturin; workspace member but **not** a default member). | core |
| `apps/freeleap-cli` | The `fleap` binary: list/info/calib/record/play/stream/set/depth. | core, geom |
| `apps/freeleap-viewer` | Minimal minifb viewer with live control keys and a disparity view. | core, geom |

## Backend trait

The USB device has two independent pipes and the API keeps them independent:

- the **control path** — control transfers on interface 0/1: probe/commit
  negotiation, control writes (exposure, gain, LEDs, …), and the calibration
  "knock" (156 × write-address / wait ≥ 4 ms / read-byte);
- the **stream path** — bulk IN endpoint `0x83` carrying UVC payloads.

```rust
pub trait Backend: Send + Sync {
    fn enumerate(&self) -> Result<Vec<DeviceInfo>, Error>;
    fn open(&self, info: &DeviceInfo) -> Result<Box<dyn DeviceHandle>, Error>;
}
pub trait DeviceHandle: Send {
    fn split(self: Box<Self>) -> (Box<dyn ControlPath>, Box<dyn StreamPath>);
}
```

`Device` calls `split()` once at open and keeps the `ControlPath`;
`Device::start` moves the `StreamPath` onto the stream thread. Because the
two halves never share a lock, `Device::set_control` and `read_calibration`
keep working **while streaming** — the viewer's live exposure/gain/LED keys
depend on this. `StreamHandle::stop` joins the stream thread and hands the
`StreamPath` back so streaming can be restarted.

Backends implementing the traits:

- `backend::usb` — nusb. Enumerates by the VID/PID table, detaches the
  kernel driver where supported (Linux `detach_and_claim_interface`), and
  drives the bulk endpoint with a queue of 4–8 in-flight transfer buffers of
  `max_payload_transfer_size` bytes. The queue must never go empty: at
  ~288 Mbit/s, any gap with no pending transfer makes the device NAK and
  overflow its FIFO, losing payloads. `read_stream` waits (with timeout) for
  the next completed transfer and immediately resubmits the buffer.
- `backend::replay` — plays a `.flr` recording paced to the mode's fps (and
  loops), synthesizing UVC payload bytes so the *full parser path* is
  exercised; `read_calibration` returns the recorded blob; `set_control` is
  accepted and ignored.
- `backend::avf` (feature `avf`, off by default) — stub for the future macOS
  cooperative backend; currently returns `Error::Unsupported`.

## Threading model

One stream thread per active stream; the caller's thread keeps the control
path.

- Stream thread loop: `read_stream` → `proto::stream::PayloadParser::push`
  (12-byte UVC payload headers, FID/EOF delimiting, ERR → drop) → completed
  `RawFrame` → `proto::frame::deinterleave` (even bytes = left camera, odd =
  right; last 12 bytes = embedded exposure/gain/dark-frame metadata) →
  `FrameListener::on_frame(StereoFrame)`. `Timeout` errors are retried;
  `Disconnected` (and other fatal errors) stop the loop via `on_error`.
- `FrameListener` is the push API. `SyncFrameGrabber` adapts it to a polling
  API over a bounded crossbeam channel with **drop-oldest** semantics, so a
  slow consumer sees fresh frames instead of growing latency.

## Data flow

```
                      USB bus                         freeleap (core)
   +-------------+   control xfers   +--------------------------------------------+
   |  LMC        |<----------------->| ControlPath: probe/commit, Control::encode,|
   |  f182:0003  |                   |   calibration knock (sharpness/saturation) |
   |  (UVC 1.0,  |                   +--------------------------------------------+
   |  bulk mode) |   bulk IN 0x83    +--------------------------------------------+
   |             |------------------>| StreamPath: 4-8 queued transfer buffers    |
   +-------------+   UVC payloads    +---------------------|----------------------+
                                                           | stream thread
                                                           v
                                     proto::stream::PayloadParser
                                       (header parse, FID/EOF, ERR->drop)
                                                           |
                                                   RawFrame (2*W*H bytes)
                                                           |
                                     proto::frame::deinterleave + embedded line
                                                           |
                                                   StereoFrame (L, R, meta)
                                                           |
                              +----------------------------+--------------------+
                              v                            v                    v
                      FrameListener /             freeleap-geom:           Recorder
                      SyncFrameGrabber            rectify -> SAD match     (.flr file)
                              |                   -> disparity -> points        |
                              v                            v                    v
                  fleap stream / viewer /         fleap depth (.ply/.pgm)   replay backend
                  ffi callbacks / py iterator                               (loops back in)
```

## Error model

Each crate has its own `thiserror` enum; core's `Error` and geom's
`GeomError` both wrap `freeleap_proto::ProtoError` via `#[from]`. Two core
variants are semantically load-bearing: `Timeout` is retryable (stream loops
and the Python iterator continue), everything else — notably `Disconnected`
— is fatal to the loop.

## The `.flr` container

Recordings use a trivial versioned container (normatively specified in the
core crate's `backend::replay` docs):

```
magic "FLR1" | u32 header_len | header JSON
repeat: u32 chunk_len | chunk = one raw interleaved frame (2*W*H bytes)
```

The header JSON carries the `mode`, an optional `calib_hex` (the raw
156-byte calibration blob as 312 hex chars — mandatory in the committed
fixture so `fleap depth` can read calibration from the replay), and a
free-form `meta` object. `proto::testgen::write_flr` and the core `Recorder`
both write it; `fixtures/tiny.flr` is the committed sample.
