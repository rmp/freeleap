//! Recording (`.flr`) writer and the replay backend.
//!
//! ## Container format (`.flr`, "freeleap recording", versioned)
//!
//! ```text
//! magic "FLR1" | u32 header_len | header JSON
//! repeat: u32 chunk_len | chunk = one raw interleaved frame (2*w*h bytes)
//! EOF
//! ```
//!
//! All integers little-endian. Header JSON fields (normative names):
//!
//! ```json
//! { "mode": { "width": 752, "height": 480, "frame_index": 4, "frame_interval_100ns": 200000 },
//!   "calib_hex": "<312 lowercase hex chars = the raw 156-byte calibration blob>",
//!   "meta": { } }
//! ```
//!
//! `calib_hex` is optional (live recordings may lack it; `read_calibration`
//! on such a replay returns an error); `meta` is free-form. The format is
//! shared with `freeleap_proto::testgen::write_flr`.
//!
//! ## Replay semantics
//!
//! [`ReplayBackend`] presents a single [`DeviceInfo`] (model LMC,
//! `backend_id` `"replay:<path>"`). Its stream half emits **synthetic UVC
//! payloads** (12-byte headers, FID/EOF delimiting, frame index as PTS) so
//! the full [`PayloadParser`](crate::proto::stream::PayloadParser) path is
//! exercised end-to-end; frames are paced to the recorded mode's fps and
//! loop forever. Control writes are accepted and ignored, except the
//! calibration knock (PROTOCOL.md §5), which is answered from the stored
//! blob so `Device::read_calibration` works unchanged.

use std::io::Write as _;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::proto::calib::BLOB_LEN;
use crate::proto::controls::ControlWrite;
use crate::proto::ids::{DeviceModel, PID_LMC, VID_LEAP};
use crate::proto::modes::VideoMode;
use crate::proto::stream::RawFrame;
use crate::proto::uvc::{selector, ProbeCommit, PROCESSING_UNIT_ID};
use crate::proto::ProtoError;
use crate::{Backend, ControlPath, DeviceHandle, DeviceInfo, Error, StreamPath};

/// Payload transfer size the replay "device" negotiates.
const REPLAY_PAYLOAD_SIZE: u32 = 16384;

fn bad_data(msg: impl Into<String>) -> Error {
    Error::Io(std::io::Error::new(
        std::io::ErrorKind::InvalidData,
        msg.into(),
    ))
}

/// Writes a `.flr` recording (see the module docs for the format).
pub struct Recorder {
    out: std::io::BufWriter<std::fs::File>,
    expected_len: usize,
}

impl Recorder {
    /// Create the file at `path` and write the container header for `mode`.
    /// `calib_blob`, when given, must be the raw 156-byte calibration blob
    /// and is embedded as `calib_hex`.
    pub fn create(path: &Path, mode: &VideoMode, calib_blob: Option<&[u8]>) -> Result<Self, Error> {
        if let Some(blob) = calib_blob {
            if blob.len() != BLOB_LEN {
                return Err(Error::Proto(ProtoError::BadLength {
                    expected: BLOB_LEN,
                    got: blob.len(),
                }));
            }
        }
        let mut header = serde_json::Map::new();
        header.insert(
            "mode".to_owned(),
            serde_json::json!({
                "width": mode.width,
                "height": mode.height,
                "frame_index": mode.frame_index,
                "frame_interval_100ns": mode.frame_interval_100ns,
            }),
        );
        if let Some(blob) = calib_blob {
            let hex: String = blob.iter().map(|b| format!("{b:02x}")).collect();
            header.insert("calib_hex".to_owned(), serde_json::Value::String(hex));
        }
        header.insert("meta".to_owned(), serde_json::json!({}));
        let header_bytes = serde_json::to_string(&serde_json::Value::Object(header))
            .map_err(std::io::Error::other)?
            .into_bytes();

        let mut out = std::io::BufWriter::new(std::fs::File::create(path)?);
        out.write_all(b"FLR1")?;
        out.write_all(&(header_bytes.len() as u32).to_le_bytes())?;
        out.write_all(&header_bytes)?;
        Ok(Recorder {
            out,
            expected_len: mode.interleaved_frame_len(),
        })
    }

    /// Append one raw interleaved frame. Its length must be `2*w*h` for the
    /// recorded mode.
    pub fn write_frame(&mut self, frame: &RawFrame) -> Result<(), Error> {
        if frame.data.len() != self.expected_len {
            return Err(Error::Proto(ProtoError::BadLength {
                expected: self.expected_len,
                got: frame.data.len(),
            }));
        }
        self.out
            .write_all(&(frame.data.len() as u32).to_le_bytes())?;
        self.out.write_all(&frame.data)?;
        Ok(())
    }

    /// Flush and close the recording.
    pub fn finish(mut self) -> Result<(), Error> {
        self.out.flush()?;
        Ok(())
    }
}

/// The parsed contents of a `.flr` file.
struct FlrData {
    mode: VideoMode,
    calib: Option<[u8; BLOB_LEN]>,
    frames: Vec<Vec<u8>>,
}

fn parse_hex_blob(hex: &str) -> Result<[u8; BLOB_LEN], Error> {
    if hex.len() != 2 * BLOB_LEN {
        return Err(bad_data(format!(
            "calib_hex must be {} hex chars, got {}",
            2 * BLOB_LEN,
            hex.len()
        )));
    }
    let mut blob = [0u8; BLOB_LEN];
    let bytes = hex.as_bytes();
    for (i, slot) in blob.iter_mut().enumerate() {
        let pair = std::str::from_utf8(&bytes[2 * i..2 * i + 2])
            .map_err(|_| bad_data("calib_hex is not ASCII hex"))?;
        *slot = u8::from_str_radix(pair, 16).map_err(|_| bad_data("calib_hex is not hex"))?;
    }
    Ok(blob)
}

fn u32_field(mode: &serde_json::Value, key: &str) -> Result<u32, Error> {
    mode.get(key)
        .and_then(serde_json::Value::as_u64)
        .and_then(|v| u32::try_from(v).ok())
        .ok_or_else(|| bad_data(format!("header mode.{key} missing or invalid")))
}

fn read_flr(path: &Path) -> Result<FlrData, Error> {
    let bytes = std::fs::read(path)?;
    if bytes.len() < 8 || &bytes[0..4] != b"FLR1" {
        return Err(bad_data("not an FLR1 recording"));
    }
    let header_len = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]) as usize;
    let body_start = 8usize
        .checked_add(header_len)
        .filter(|&end| end <= bytes.len())
        .ok_or_else(|| bad_data("truncated header"))?;
    let header: serde_json::Value = serde_json::from_slice(&bytes[8..body_start])
        .map_err(|e| bad_data(format!("bad header JSON: {e}")))?;

    let mode_json = header
        .get("mode")
        .ok_or_else(|| bad_data("header missing mode"))?;
    let mode = VideoMode {
        frame_index: u32_field(mode_json, "frame_index")? as u8,
        width: u32_field(mode_json, "width")?,
        height: u32_field(mode_json, "height")?,
        frame_interval_100ns: u32_field(mode_json, "frame_interval_100ns")?,
    };
    // Bound the dimensions from an untrusted header before any size math:
    // real modes are ≤ 752×480, so an 8192 cap is generous while keeping
    // 2*w*h far below usize::MAX (no overflow panic on a hostile file).
    const MAX_DIM: u32 = 8192;
    if mode.width == 0
        || mode.height == 0
        || mode.width > MAX_DIM
        || mode.height > MAX_DIM
        || mode.frame_interval_100ns == 0
    {
        return Err(bad_data("degenerate or oversized mode in header"));
    }

    let calib = match header.get("calib_hex") {
        Some(v) => Some(parse_hex_blob(
            v.as_str()
                .ok_or_else(|| bad_data("calib_hex must be a string"))?,
        )?),
        None => None,
    };

    let frame_len = mode.interleaved_frame_len();
    let mut frames = Vec::new();
    let mut off = body_start;
    while off < bytes.len() {
        if bytes.len() - off < 4 {
            return Err(bad_data("truncated chunk length"));
        }
        let clen = u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
            as usize;
        off += 4;
        if clen != frame_len {
            return Err(bad_data(format!(
                "chunk length {clen} does not match the mode's frame length {frame_len}"
            )));
        }
        if bytes.len() - off < clen {
            return Err(bad_data("truncated frame chunk"));
        }
        frames.push(bytes[off..off + clen].to_vec());
        off += clen;
    }
    if frames.is_empty() {
        return Err(bad_data("recording contains no frames"));
    }
    Ok(FlrData {
        mode,
        calib,
        frames,
    })
}

/// Backend that replays a `.flr` recording as a virtual LMC.
pub struct ReplayBackend {
    info: DeviceInfo,
    data: Arc<FlrData>,
}

impl ReplayBackend {
    /// Load the recording at `path`. Fails on malformed containers and on
    /// recordings with zero frames.
    pub fn open(path: &Path) -> Result<Self, Error> {
        let data = Arc::new(read_flr(path)?);
        Ok(ReplayBackend {
            info: DeviceInfo {
                model: DeviceModel::Lmc,
                vid: VID_LEAP,
                pid: PID_LMC,
                serial: None,
                bus_info: "replay".to_owned(),
                backend_id: format!("replay:{}", path.display()),
            },
            data,
        })
    }

    /// The video mode the recording was captured in. Streaming must be
    /// started with a mode of the same dimensions.
    pub fn mode(&self) -> VideoMode {
        self.data.mode
    }
}

impl Backend for ReplayBackend {
    fn enumerate(&self) -> Result<Vec<DeviceInfo>, Error> {
        Ok(vec![self.info.clone()])
    }

    fn open(&self, info: &DeviceInfo) -> Result<Box<dyn DeviceHandle>, Error> {
        if info.backend_id != self.info.backend_id {
            return Err(Error::NoDevice);
        }
        Ok(Box::new(ReplayHandle {
            data: Arc::clone(&self.data),
        }))
    }
}

struct ReplayHandle {
    data: Arc<FlrData>,
}

impl DeviceHandle for ReplayHandle {
    fn split(self: Box<Self>) -> (Box<dyn ControlPath>, Box<dyn StreamPath>) {
        let interval_ns = u64::from(self.data.mode.frame_interval_100ns) * 100;
        (
            Box::new(ReplayControl {
                data: Arc::clone(&self.data),
                knock_addr: None,
            }),
            Box::new(ReplayStream {
                data: self.data,
                frame_idx: 0,
                offset: 0,
                fid: false,
                emitted: 0,
                epoch: None,
                interval: Duration::from_nanos(interval_ns),
            }),
        )
    }
}

/// Control half: ignores writes, answers the calibration knock.
struct ReplayControl {
    data: Arc<FlrData>,
    knock_addr: Option<u16>,
}

impl ControlPath for ReplayControl {
    fn control_out(&mut self, w: ControlWrite) -> Result<(), Error> {
        if w.unit_id == PROCESSING_UNIT_ID && w.selector == selector::PU_SHARPNESS {
            self.knock_addr = Some(w.value);
        }
        // All other controls: accepted and ignored.
        Ok(())
    }

    fn control_in(&mut self, unit_id: u8, sel: u8, len: u16) -> Result<Vec<u8>, Error> {
        if unit_id == PROCESSING_UNIT_ID && sel == selector::PU_SATURATION {
            let blob = self
                .data
                .calib
                .as_ref()
                .ok_or(Error::Unsupported("recording has no calibration blob"))?;
            let addr = self
                .knock_addr
                .ok_or_else(|| Error::Usb("calibration read before address select".to_owned()))?;
            let idx = usize::from(addr).checked_sub(100).filter(|&i| i < BLOB_LEN);
            let byte = idx
                .map(|i| blob[i])
                .ok_or_else(|| Error::Usb(format!("calibration address {addr} out of range")))?;
            let mut out = vec![0u8; usize::from(len).max(1)];
            out[0] = byte;
            return Ok(out);
        }
        Err(Error::Unsupported("control read not modeled by replay"))
    }

    fn negotiate(&mut self, mode: &VideoMode) -> Result<ProbeCommit, Error> {
        if mode.width != self.data.mode.width || mode.height != self.data.mode.height {
            return Err(Error::Unsupported(
                "requested mode does not match the recording's mode",
            ));
        }
        let mut pc = ProbeCommit::for_mode(&self.data.mode);
        pc.max_payload_transfer_size = REPLAY_PAYLOAD_SIZE;
        Ok(pc)
    }

    fn knock_settle_time(&self) -> Duration {
        Duration::ZERO
    }
}

/// Stream half: synthesizes UVC bulk payloads from the recorded frames,
/// paced to the mode's frame interval, looping forever.
struct ReplayStream {
    data: Arc<FlrData>,
    frame_idx: usize,
    offset: usize,
    fid: bool,
    emitted: u32,
    epoch: Option<Instant>,
    interval: Duration,
}

impl StreamPath for ReplayStream {
    fn read_stream(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error> {
        if buf.len() < 13 {
            return Err(Error::Unsupported("stream read buffer too small"));
        }
        // Pace: the first payload of frame n is due n intervals after the
        // stream epoch.
        if self.offset == 0 {
            let epoch = *self.epoch.get_or_insert_with(Instant::now);
            let due = epoch + self.interval * self.emitted;
            let now = Instant::now();
            if due > now {
                let wait = due - now;
                if wait > timeout {
                    std::thread::sleep(timeout);
                    return Err(Error::Timeout);
                }
                std::thread::sleep(wait);
            }
        }

        let frame = &self.data.frames[self.frame_idx];
        let remaining = frame.len() - self.offset;
        let chunk = remaining.min(buf.len() - 12);
        let eof = chunk == remaining;
        let first = self.offset == 0;

        buf[0] = 12; // bHeaderLength
        let mut info = u8::from(self.fid);
        if eof {
            info |= 0x02;
        }
        if first {
            info |= 0x04; // PTS present: the frame index
        }
        buf[1] = info;
        let pts = if first { self.frame_idx as u32 } else { 0 };
        buf[2..6].copy_from_slice(&pts.to_le_bytes());
        buf[6..12].fill(0); // SCR area, unflagged
        buf[12..12 + chunk].copy_from_slice(&frame[self.offset..self.offset + chunk]);

        self.offset += chunk;
        if eof {
            self.offset = 0;
            self.fid = !self.fid;
            self.emitted = self.emitted.wrapping_add(1);
            self.frame_idx = (self.frame_idx + 1) % self.data.frames.len();
            if self.emitted == 0 {
                // Pacing counter wrapped; re-anchor the epoch.
                self.epoch = Some(Instant::now());
            }
        }
        Ok(12 + chunk)
    }

    fn stop_stream(&mut self) -> Result<(), Error> {
        self.offset = 0;
        self.emitted = 0;
        self.epoch = None;
        Ok(())
    }
}
