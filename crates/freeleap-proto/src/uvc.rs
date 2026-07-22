//! Minimal UVC 1.0 constants and the probe/commit negotiation block
//! (PROTOCOL.md §1, §3).

use crate::error::ProtoError;
use crate::modes::VideoMode;

/// UVC class-specific request codes.
pub mod request {
    /// Set the current value of a control.
    pub const SET_CUR: u8 = 0x01;
    /// Get the current value of a control.
    pub const GET_CUR: u8 = 0x81;
    /// Get the minimum value of a control.
    pub const GET_MIN: u8 = 0x82;
    /// Get the maximum value of a control.
    pub const GET_MAX: u8 = 0x83;
}

/// Control selectors used by this device (VS interface, camera terminal,
/// processing unit). Vendor functions are multiplexed onto the standard
/// CT/PU controls — see PROTOCOL.md §4 for what each one *actually* does.
pub mod selector {
    /// VideoStreaming probe control.
    pub const VS_PROBE_CONTROL: u8 = 0x01;
    /// VideoStreaming commit control.
    pub const VS_COMMIT_CONTROL: u8 = 0x02;
    /// Camera terminal zoom-absolute — vendor function: exposure (µs).
    pub const CT_ZOOM_ABSOLUTE: u8 = 0x0B;
    /// PU brightness — vendor function: digital gain (0..=16, 1/4× units).
    pub const PU_BRIGHTNESS: u8 = 0x02;
    /// PU contrast — vendor function: packed selector (§4.1: HDR, rotation,
    /// LEDs, vertical center).
    pub const PU_CONTRAST: u8 = 0x03;
    /// PU gain — vendor function: analog gain (16..=63, 1/16× units).
    pub const PU_GAIN: u8 = 0x04;
    /// PU saturation — vendor function: calibration data byte (read).
    pub const PU_SATURATION: u8 = 0x07;
    /// PU sharpness — vendor function: calibration byte address (write).
    pub const PU_SHARPNESS: u8 = 0x08;
    /// PU gamma — vendor function: gamma enable (0 linear, nonzero ≈ √).
    pub const PU_GAMMA: u8 = 0x09;
    /// PU white-balance temperature — vendor function: dark-frame interval.
    pub const PU_WHITE_BALANCE_TEMPERATURE: u8 = 0x0A;
}

/// VideoControl interface number.
pub const VC_INTERFACE: u8 = 0;
/// VideoStreaming interface number.
pub const VS_INTERFACE: u8 = 1;
/// Input (camera) terminal `bTerminalID`.
pub const CAMERA_TERMINAL_ID: u8 = 2;
/// Processing unit `bUnitID`.
pub const PROCESSING_UNIT_ID: u8 = 5;
/// Bulk IN video streaming endpoint address.
pub const STREAM_ENDPOINT: u8 = 0x83;

/// The UVC 1.0 26-byte streaming probe/commit block (the fields this device
/// cares about; all remaining fields are zero).
#[derive(Clone, Copy, Debug, Default)]
pub struct ProbeCommit {
    /// `bmHint` — bit 0 set means "keep dwFrameInterval fixed".
    pub bm_hint: u16,
    /// `bFormatIndex` — always 1 on this device.
    pub format_index: u8,
    /// `bFrameIndex` — selects the video mode.
    pub frame_index: u8,
    /// `dwFrameInterval` in 100 ns units.
    pub frame_interval: u32,
    /// `dwMaxVideoFrameSize` in bytes.
    pub max_video_frame_size: u32,
    /// `dwMaxPayloadTransferSize` in bytes.
    pub max_payload_transfer_size: u32,
}

impl ProbeCommit {
    /// Build the probe block requesting `mode` (format 1, the mode's frame
    /// index and interval, hint bit 0 set to pin the interval).
    pub fn for_mode(mode: &VideoMode) -> Self {
        ProbeCommit {
            bm_hint: 0x0001,
            format_index: 1,
            frame_index: mode.frame_index,
            frame_interval: mode.frame_interval_100ns,
            max_video_frame_size: mode.interleaved_frame_len() as u32,
            max_payload_transfer_size: 0,
        }
    }

    /// Serialize to the little-endian UVC 1.0 wire layout.
    pub fn to_bytes(&self) -> [u8; 26] {
        let mut b = [0u8; 26];
        b[0..2].copy_from_slice(&self.bm_hint.to_le_bytes());
        b[2] = self.format_index;
        b[3] = self.frame_index;
        b[4..8].copy_from_slice(&self.frame_interval.to_le_bytes());
        // bytes 8..18: wKeyFrameRate, wPFrameRate, wCompQuality,
        // wCompWindowSize, wDelay — all zero.
        b[18..22].copy_from_slice(&self.max_video_frame_size.to_le_bytes());
        b[22..26].copy_from_slice(&self.max_payload_transfer_size.to_le_bytes());
        b
    }

    /// Parse a probe/commit block returned by the device.
    ///
    /// Accepts the UVC 1.0 26-byte layout or the UVC 1.1 34-byte layout
    /// (the first 26 bytes are identical; the extension fields are ignored).
    pub fn from_bytes(b: &[u8]) -> Result<Self, ProtoError> {
        if b.len() != 26 && b.len() != 34 {
            return Err(ProtoError::BadLength {
                expected: 26,
                got: b.len(),
            });
        }
        Ok(ProbeCommit {
            bm_hint: u16::from_le_bytes([b[0], b[1]]),
            format_index: b[2],
            frame_index: b[3],
            frame_interval: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            max_video_frame_size: u32::from_le_bytes([b[18], b[19], b[20], b[21]]),
            max_payload_transfer_size: u32::from_le_bytes([b[22], b[23], b[24], b[25]]),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::modes::{DEFAULT_MODE, MODES};

    #[test]
    fn probe_block_bytes_hand_computed() {
        // 752x480: frame_index 4, interval 200000 = 0x00030D40,
        // max frame size 721920 = 0x000B0400.
        let pc = ProbeCommit::for_mode(&DEFAULT_MODE);
        let b = pc.to_bytes();
        #[rustfmt::skip]
        let expect: [u8; 26] = [
            0x01, 0x00,             // bmHint = 1
            0x01,                   // bFormatIndex = 1
            0x04,                   // bFrameIndex = 4
            0x40, 0x0D, 0x03, 0x00, // dwFrameInterval = 200000
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x04, 0x0B, 0x00, // dwMaxVideoFrameSize = 721920
            0x00, 0x00, 0x00, 0x00, // dwMaxPayloadTransferSize = 0
        ];
        assert_eq!(b, expect);
    }

    #[test]
    fn round_trip_26_bytes() {
        for mode in &MODES {
            let pc = ProbeCommit::for_mode(mode);
            let parsed = ProbeCommit::from_bytes(&pc.to_bytes()).unwrap();
            assert_eq!(parsed.bm_hint, pc.bm_hint);
            assert_eq!(parsed.format_index, pc.format_index);
            assert_eq!(parsed.frame_index, pc.frame_index);
            assert_eq!(parsed.frame_interval, pc.frame_interval);
            assert_eq!(parsed.max_video_frame_size, pc.max_video_frame_size);
            assert_eq!(
                parsed.max_payload_transfer_size,
                pc.max_payload_transfer_size
            );
        }
    }

    #[test]
    fn accepts_34_byte_uvc11_block() {
        let pc = ProbeCommit::for_mode(&MODES[2]);
        let mut b34 = [0u8; 34];
        b34[..26].copy_from_slice(&pc.to_bytes());
        b34[26] = 0xEE; // extension bytes must be ignored
        let parsed = ProbeCommit::from_bytes(&b34).unwrap();
        assert_eq!(parsed.frame_index, 3);
        assert_eq!(parsed.frame_interval, 46728);
    }

    #[test]
    fn rejects_wrong_lengths() {
        for len in [0usize, 1, 25, 27, 33, 35] {
            let b = vec![0u8; len];
            match ProbeCommit::from_bytes(&b) {
                Err(ProtoError::BadLength { got, .. }) => assert_eq!(got, len),
                other => panic!("expected BadLength for len {len}, got {other:?}"),
            }
        }
    }

    #[test]
    fn negotiated_sizes_parse_back() {
        // A device answer with a filled-in payload transfer size.
        let mut b = ProbeCommit::for_mode(&DEFAULT_MODE).to_bytes();
        b[22..26].copy_from_slice(&16384u32.to_le_bytes());
        let parsed = ProbeCommit::from_bytes(&b).unwrap();
        assert_eq!(parsed.max_payload_transfer_size, 16384);
    }
}
