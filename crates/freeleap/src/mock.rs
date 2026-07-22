//! In-crate mock backend for tests: a fully synthetic device whose control
//! path records every [`ControlWrite`] and answers the calibration knock,
//! and whose stream path emits synthetic UVC payloads built from
//! `freeleap_proto::testgen` frames. No hardware, no timing.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::backend::{Backend, ControlPath, DeviceHandle, StreamPath};
use crate::proto::calib::BLOB_LEN;
use crate::proto::controls::ControlWrite;
use crate::proto::ids::{DeviceModel, PID_LMC, VID_LEAP};
use crate::proto::modes::VideoMode;
use crate::proto::testgen;
use crate::proto::uvc::{selector, ProbeCommit, PROCESSING_UNIT_ID};
use crate::{DeviceInfo, Error};

/// Log of control writes seen by the mock, shared with the test.
pub(crate) type ControlLog = Arc<Mutex<Vec<ControlWrite>>>;

struct MockShared {
    calib: Option<[u8; BLOB_LEN]>,
    frames: Vec<Vec<u8>>,
    log: ControlLog,
    payload_size: u32,
}

/// A synthetic device.
pub(crate) struct MockBackend {
    info: DeviceInfo,
    shared: Arc<MockShared>,
    /// When false, [`Backend::enumerate`] reports no devices.
    present: bool,
}

impl MockBackend {
    /// Build a mock with `num_frames` synthetic frames for `mode` and a
    /// valid sample calibration blob.
    pub(crate) fn new(mode: VideoMode, num_frames: u32) -> Self {
        let frames = (0..num_frames)
            .map(|i| testgen::interleaved_frame(&mode, i))
            .collect();
        let calib = Some(testgen::calibration_blob(&testgen::sample_calibration()));
        Self::with_parts(frames, calib, 4096)
    }

    /// A backend that enumerates no devices (for the `NoDevice` path).
    pub(crate) fn empty() -> Self {
        let mut b = Self::with_parts(Vec::new(), None, 4096);
        b.present = false;
        b
    }

    fn with_parts(frames: Vec<Vec<u8>>, calib: Option<[u8; BLOB_LEN]>, payload_size: u32) -> Self {
        let info = DeviceInfo {
            model: DeviceModel::from_ids(VID_LEAP, PID_LMC),
            vid: VID_LEAP,
            pid: PID_LMC,
            serial: Some("MOCK0001".to_owned()),
            bus_info: "mock".to_owned(),
            backend_id: "mock:0".to_owned(),
        };
        MockBackend {
            info,
            shared: Arc::new(MockShared {
                calib,
                frames,
                log: Arc::new(Mutex::new(Vec::new())),
                payload_size,
            }),
            present: true,
        }
    }

    /// Shared handle to the control-write log.
    pub(crate) fn log(&self) -> ControlLog {
        Arc::clone(&self.shared.log)
    }
}

impl Backend for MockBackend {
    fn enumerate(&self) -> Result<Vec<DeviceInfo>, Error> {
        if self.present {
            Ok(vec![self.info.clone()])
        } else {
            Ok(Vec::new())
        }
    }

    fn open(&self, info: &DeviceInfo) -> Result<Box<dyn DeviceHandle>, Error> {
        if info.backend_id != self.info.backend_id {
            return Err(Error::NoDevice);
        }
        Ok(Box::new(MockHandle {
            shared: Arc::clone(&self.shared),
        }))
    }
}

struct MockHandle {
    shared: Arc<MockShared>,
}

impl DeviceHandle for MockHandle {
    fn split(self: Box<Self>) -> (Box<dyn ControlPath>, Box<dyn StreamPath>) {
        (
            Box::new(MockControl {
                shared: Arc::clone(&self.shared),
                knock_addr: None,
            }),
            Box::new(MockStream {
                shared: self.shared,
                frame_idx: 0,
                offset: 0,
                fid: false,
            }),
        )
    }
}

struct MockControl {
    shared: Arc<MockShared>,
    knock_addr: Option<u16>,
}

impl ControlPath for MockControl {
    fn control_out(&mut self, w: ControlWrite) -> Result<(), Error> {
        self.shared
            .log
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(w);
        if w.unit_id == PROCESSING_UNIT_ID && w.selector == selector::PU_SHARPNESS {
            self.knock_addr = Some(w.value);
        }
        Ok(())
    }

    fn control_in(&mut self, unit_id: u8, sel: u8, len: u16) -> Result<Vec<u8>, Error> {
        if unit_id == PROCESSING_UNIT_ID && sel == selector::PU_SATURATION {
            let blob = self
                .shared
                .calib
                .as_ref()
                .ok_or(Error::Unsupported("mock has no calibration"))?;
            let addr = self
                .knock_addr
                .ok_or_else(|| Error::Usb("read before address select".to_owned()))?;
            let idx = usize::from(addr)
                .checked_sub(100)
                .filter(|&i| i < BLOB_LEN)
                .ok_or_else(|| Error::Usb(format!("addr {addr} out of range")))?;
            let mut out = vec![0u8; usize::from(len).max(1)];
            out[0] = blob[idx];
            return Ok(out);
        }
        Err(Error::Unsupported("control read not modeled by mock"))
    }

    fn negotiate(&mut self, mode: &VideoMode) -> Result<ProbeCommit, Error> {
        let mut pc = ProbeCommit::for_mode(mode);
        pc.max_payload_transfer_size = self.shared.payload_size;
        Ok(pc)
    }
    // knock_settle_time uses the trait default (4 ms): tests inject a
    // counting no-op sleeper so the settle is observed without waiting.
}

struct MockStream {
    shared: Arc<MockShared>,
    frame_idx: usize,
    offset: usize,
    fid: bool,
}

impl StreamPath for MockStream {
    fn read_stream(&mut self, buf: &mut [u8], _timeout: Duration) -> Result<usize, Error> {
        if buf.len() < 13 {
            return Err(Error::Unsupported("buffer too small"));
        }
        if self.shared.frames.is_empty() {
            return Err(Error::Timeout);
        }
        let frame = &self.shared.frames[self.frame_idx];
        let remaining = frame.len() - self.offset;
        let chunk = remaining.min(buf.len() - 12);
        let eof = chunk == remaining;

        buf[0] = 12;
        let mut info = u8::from(self.fid);
        if eof {
            info |= 0x02;
        }
        buf[1] = info;
        buf[2..12].fill(0);
        buf[12..12 + chunk].copy_from_slice(&frame[self.offset..self.offset + chunk]);

        self.offset += chunk;
        if eof {
            self.offset = 0;
            self.fid = !self.fid;
            self.frame_idx = (self.frame_idx + 1) % self.shared.frames.len();
        }
        Ok(12 + chunk)
    }

    fn stop_stream(&mut self) -> Result<(), Error> {
        self.offset = 0;
        Ok(())
    }
}
