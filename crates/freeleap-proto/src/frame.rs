//! Deinterleaving raw frames into stereo pairs and parsing the embedded
//! metadata line (PROTOCOL.md §2.1, §2.2).

use crate::error::ProtoError;
use crate::modes::VideoMode;
use crate::stream::RawFrame;

/// A deinterleaved stereo frame: two `width × height` 8-bit grayscale
/// images plus the per-frame embedded metadata.
#[derive(Clone, Debug)]
pub struct StereoFrame {
    /// Width in pixels of each camera image.
    pub width: u32,
    /// Height in pixels of each camera image.
    pub height: u32,
    /// Left camera image (row-major, `width * height` bytes).
    pub left: Vec<u8>,
    /// Right camera image (row-major, `width * height` bytes).
    pub right: Vec<u8>,
    /// Metadata decoded from the frame's embedded line.
    pub meta: EmbeddedLine,
    /// UVC presentation timestamp, if the stream carried one.
    pub pts: Option<u32>,
}

/// Per-frame metadata carried in the last 12 bytes of the raw interleaved
/// frame (PROTOCOL.md §2.2). These bytes overwrite image content.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EmbeddedLine {
    /// Position within the dark-frame cycle (0..=127).
    pub dark_frame_label: u8,
    /// Exposure readback; wraps every 512.
    pub exposure: u16,
    /// Gain readback; wraps every 32.
    pub gain: u8,
}

/// Split a raw interleaved frame into left/right images.
///
/// Even bytes of each row belong to the left camera, odd bytes to the right
/// camera. Fails with [`ProtoError::BadLength`] if `raw.data` is not exactly
/// `2 * width * height` bytes.
pub fn deinterleave(raw: &RawFrame, mode: &VideoMode) -> Result<StereoFrame, ProtoError> {
    let expected = mode.interleaved_frame_len();
    if raw.data.len() != expected {
        return Err(ProtoError::BadLength {
            expected,
            got: raw.data.len(),
        });
    }
    let n = expected / 2;
    let mut left = Vec::with_capacity(n);
    let mut right = Vec::with_capacity(n);
    for pair in raw.data.chunks_exact(2) {
        left.push(pair[0]);
        right.push(pair[1]);
    }
    let mut tail = [0u8; 12];
    tail.copy_from_slice(&raw.data[expected - 12..]);
    Ok(StereoFrame {
        width: mode.width,
        height: mode.height,
        left,
        right,
        meta: parse_embedded_line(&tail),
        pts: raw.pts,
    })
}

/// Decode the embedded metadata line from the last 12 interleaved bytes of
/// a raw frame (PROTOCOL.md §2.2 bit formulas).
pub fn parse_embedded_line(interleaved_last_12: &[u8; 12]) -> EmbeddedLine {
    let b = interleaved_last_12;
    let label1 = (b[6] >> 4) & 0x1;
    let label2 = ((b[2] & 0xF) << 4) | (b[4] & 0xF);
    let dark_frame_label = label1.max(label2) & 0x7F;
    let exposure = ((u16::from(b[6]) & 0xF) << 5) | (u16::from(b[8]) & 0x1F);
    let gain = b[10] & 0x1F;
    EmbeddedLine {
        dark_frame_label,
        exposure,
        gain,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::modes::MODES;
    use crate::testgen;

    #[test]
    fn embedded_line_hand_computed() {
        // dark = 53 → b[2] = 53>>4 = 3, b[4] = 53&0xF = 5
        // exposure = 300 = 0b1_0010_1100 → b[6] = 300>>5 = 9, b[8] = 300&0x1F = 12
        // gain = 17 → b[10] = 17
        let b = [0u8, 0, 3, 0, 5, 0, 9, 0, 12, 0, 17, 0];
        let m = parse_embedded_line(&b);
        assert_eq!(m.dark_frame_label, 53);
        assert_eq!(m.exposure, 300);
        assert_eq!(m.gain, 17);
    }

    #[test]
    fn embedded_line_label1_path() {
        // label2 = 0, label1 = bit 4 of b[6] → dark = 1.
        let b = [0u8, 0, 0, 0, 0, 0, 0x10, 0, 0, 0, 0, 0];
        let m = parse_embedded_line(&b);
        assert_eq!(m.dark_frame_label, 1);
        assert_eq!(m.exposure, 0);
        assert_eq!(m.gain, 0);
    }

    #[test]
    fn embedded_line_boundaries() {
        // Max raw fields: label2 = 0xFF masked to 0x7F, exposure = 511,
        // gain = 31; upper nibbles/bits outside the masks must be ignored.
        let b = [
            0xFFu8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        ];
        let m = parse_embedded_line(&b);
        assert_eq!(m.dark_frame_label, 127);
        assert_eq!(m.exposure, 511);
        assert_eq!(m.gain, 31);

        let zero = [0u8; 12];
        let m = parse_embedded_line(&zero);
        assert_eq!(
            m,
            EmbeddedLine {
                dark_frame_label: 0,
                exposure: 0,
                gain: 0
            }
        );
    }

    #[test]
    fn embedded_line_round_trips_through_testgen() {
        let meta = EmbeddedLine {
            dark_frame_label: 90,
            exposure: 511,
            gain: 31,
        };
        let bytes = testgen::encode_embedded_line(&meta);
        assert_eq!(parse_embedded_line(&bytes), meta);
    }

    #[test]
    fn deinterleave_even_left_odd_right() {
        // Tiny 4x2 mode: hand-built interleaved data.
        let mode = crate::modes::VideoMode {
            frame_index: 99,
            width: 4,
            height: 2,
            frame_interval_100ns: 100000,
        };
        #[rustfmt::skip]
        let data = vec![
            0x10, 0x90, 0x11, 0x91, 0x12, 0x92, 0x13, 0x93, // row 0: L,R pairs
            0x20, 0xA0, 0x21, 0xA1, 0x22, 0xA2, 0x23, 0xA3, // row 1
        ];
        let raw = RawFrame {
            data,
            pts: Some(42),
            fid: false,
        };
        let f = deinterleave(&raw, &mode).unwrap();
        assert_eq!(f.width, 4);
        assert_eq!(f.height, 2);
        assert_eq!(f.left, vec![0x10, 0x11, 0x12, 0x13, 0x20, 0x21, 0x22, 0x23]);
        assert_eq!(
            f.right,
            vec![0x90, 0x91, 0x92, 0x93, 0xA0, 0xA1, 0xA2, 0xA3]
        );
        assert_eq!(f.pts, Some(42));
    }

    #[test]
    fn deinterleave_full_mode_with_meta() {
        let mode = MODES[2]; // 640x120
        let data = testgen::interleaved_frame(&mode, 3);
        let raw = RawFrame {
            data,
            pts: None,
            fid: true,
        };
        let f = deinterleave(&raw, &mode).unwrap();
        assert_eq!(f.left.len(), 640 * 120);
        assert_eq!(f.right.len(), 640 * 120);
        assert_eq!(f.meta, testgen::meta_for_index(3));
    }

    #[test]
    fn deinterleave_rejects_wrong_length() {
        let mode = MODES[2];
        let raw = RawFrame {
            data: vec![0u8; 100],
            pts: None,
            fid: false,
        };
        match deinterleave(&raw, &mode) {
            Err(ProtoError::BadLength { expected, got }) => {
                assert_eq!(expected, 153600);
                assert_eq!(got, 100);
            }
            other => panic!("expected BadLength, got {other:?}"),
        }
    }
}
