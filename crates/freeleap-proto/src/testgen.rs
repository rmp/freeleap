//! Synthetic test fixtures: interleaved frames, UVC bulk payload streams,
//! calibration blobs, and a minimal `.flr` recording writer.
//!
//! Available to other crates via the `testgen` feature
//! (`freeleap-proto = { …, features = ["testgen"] }` in `[dev-dependencies]`).
//! Everything here is deterministic so tests can assert exact bytes.
//!
//! This is the one module of the crate allowed to touch I/O
//! ([`write_flr`]) — it exists purely to produce committed test fixtures.

use std::io::Write as _;
use std::path::Path;

use crate::calib::{CameraCalib, DeviceCalibration};
use crate::frame::EmbeddedLine;
use crate::modes::VideoMode;

/// Encode an embedded metadata line into the last-12-interleaved-bytes wire
/// format (the inverse of [`crate::frame::parse_embedded_line`], using the
/// `label2` encoding for the dark-frame label). Fields are masked to their
/// wire widths: label 7 bits, exposure 9 bits, gain 5 bits.
pub fn encode_embedded_line(meta: &EmbeddedLine) -> [u8; 12] {
    let mut b = [0u8; 12];
    let label = meta.dark_frame_label & 0x7F;
    let exposure = meta.exposure & 0x1FF;
    b[2] = label >> 4;
    b[4] = label & 0xF;
    b[6] = (exposure >> 5) as u8;
    b[8] = (exposure & 0x1F) as u8;
    b[10] = meta.gain & 0x1F;
    b
}

/// The deterministic metadata stamped into [`interleaved_frame`] number
/// `index`.
pub fn meta_for_index(index: u32) -> EmbeddedLine {
    EmbeddedLine {
        dark_frame_label: (index % 128) as u8,
        exposure: ((index * 37 + 100) % 512) as u16,
        gain: ((index * 5 + 16) % 32) as u8,
    }
}

/// Build one synthetic raw interleaved frame for `mode`: the left image is
/// an 8×8 checkerboard, the right image a diagonal gradient (both shifted by
/// `index` so consecutive frames differ), with a valid embedded metadata
/// line ([`meta_for_index`]) in the last 12 bytes.
pub fn interleaved_frame(mode: &VideoMode, index: u32) -> Vec<u8> {
    let (w, h) = (mode.width as usize, mode.height as usize);
    let mut data = vec![0u8; mode.interleaved_frame_len()];
    for y in 0..h {
        for x in 0..w {
            let left = if (x / 8 + y / 8 + index as usize) % 2 == 0 {
                230
            } else {
                25
            };
            let right = ((x + y + index as usize) & 0xFF) as u8;
            data[2 * (y * w + x)] = left;
            data[2 * (y * w + x) + 1] = right;
        }
    }
    let len = data.len();
    if len >= 12 {
        data[len - 12..].copy_from_slice(&encode_embedded_line(&meta_for_index(index)));
    }
    data
}

/// Build one UVC bulk payload: a 12-byte header (`bHeaderLength` 12,
/// `bmHeaderInfo` from the flags, `dwPresentationTime` when `pts` is given,
/// zeroed SCR area) followed by `data`.
pub fn payload(fid: bool, eof: bool, pts: Option<u32>, data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(12 + data.len());
    out.push(12u8); // bHeaderLength
    let mut info = 0u8;
    if fid {
        info |= 0x01;
    }
    if eof {
        info |= 0x02;
    }
    if pts.is_some() {
        info |= 0x04;
    }
    out.push(info);
    out.extend_from_slice(&pts.unwrap_or(0).to_le_bytes());
    out.extend_from_slice(&[0u8; 6]); // SCR area, unflagged
    out.extend_from_slice(data);
    out
}

/// Build the synthetic bulk-transfer sequence for a series of raw frames:
/// each frame is split into payloads of at most `max_payload_transfer_size`
/// total bytes (12-byte header included), FID toggling per frame (first
/// frame FID 0), EOF on each frame's final payload, and the frame index
/// stamped as `dwPresentationTime` on each frame's first payload.
pub fn uvc_stream(
    mode: &VideoMode,
    frames: &[Vec<u8>],
    max_payload_transfer_size: usize,
) -> Vec<Vec<u8>> {
    let _ = mode; // frames carry their own length; mode kept for symmetry
    let chunk = max_payload_transfer_size.saturating_sub(12).max(1);
    let mut out = Vec::new();
    let mut fid = false;
    for (i, frame) in frames.iter().enumerate() {
        if frame.is_empty() {
            out.push(payload(fid, true, Some(i as u32), &[]));
        } else {
            let mut off = 0;
            while off < frame.len() {
                let end = (off + chunk).min(frame.len());
                let pts = if off == 0 { Some(i as u32) } else { None };
                out.push(payload(fid, end == frame.len(), pts, &frame[off..end]));
                off = end;
            }
        }
        fid = !fid;
    }
    out
}

/// Serialize a [`DeviceCalibration`] into the 156-byte on-device blob
/// layout (PROTOCOL.md §5). The two signature bytes, which
/// [`DeviceCalibration::parse`] ignores, are written as `0xAA 0x55`.
pub fn calibration_blob(c: &DeviceCalibration) -> [u8; 156] {
    let mut b = [0u8; 156];
    b[0] = 0xAA;
    b[1] = 0x55;
    b[2] = c.version;
    b[3] = c.score;
    b[4..8].copy_from_slice(&c.timestamp.to_le_bytes());
    b[8..12].copy_from_slice(&c.baseline_mm.to_le_bytes());
    b[12..16].copy_from_slice(&c.q2_init.to_le_bytes());
    write_camera_block(&mut b[16..84], &c.left);
    write_camera_block(&mut b[84..152], &c.right);
    b[152..156].copy_from_slice(&c.checksum.to_le_bytes());
    b
}

fn write_camera_block(out: &mut [u8], cam: &CameraCalib) {
    let floats: [f32; 17] = [
        cam.focal,
        cam.offset.0,
        cam.offset.1,
        cam.tangential.0,
        cam.tangential.1,
        cam.radial_undistort[0],
        cam.radial_undistort[1],
        cam.radial_undistort[2],
        cam.radial_undistort[3],
        cam.radial_undistort[4],
        cam.radial_undistort[5],
        cam.deprecated_focal,
        cam.deprecated_center.0,
        cam.deprecated_center.1,
        cam.cayley[0],
        cam.cayley[1],
        cam.cayley[2],
    ];
    for (i, f) in floats.iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&f.to_le_bytes());
    }
}

/// A plausible synthetic device calibration (LMC-like magnitudes) whose
/// distortion inversion converges — the default parameter set for fixtures.
pub fn sample_calibration() -> DeviceCalibration {
    let left = CameraCalib {
        focal: 290.5,
        offset: (5.5, -3.25),
        tangential: (0.0005, -0.0003),
        radial_undistort: [0.06, -0.01, 0.002, 0.04, -0.008, 0.001],
        deprecated_focal: 290.0,
        deprecated_center: (320.0, 240.0),
        cayley: [0.004, -0.006, 0.0015],
    };
    let right = CameraCalib {
        focal: 291.25,
        offset: (-4.75, 2.5),
        tangential: (-0.0004, 0.0002),
        radial_undistort: [0.055, -0.009, 0.0015, 0.035, -0.007, 0.0008],
        deprecated_focal: 291.0,
        deprecated_center: (320.0, 240.0),
        cayley: [-0.003, 0.005, -0.002],
    };
    DeviceCalibration {
        version: 2,
        score: 87,
        timestamp: 0x5F5E_100A,
        baseline_mm: 40.0,
        q2_init: 0.25,
        left,
        right,
        checksum: 0xDEAD_BEEF,
    }
}

/// Write a minimal `.flr` (freeleap recording) container:
///
/// ```text
/// magic "FLR1" | u32 header_len | header JSON
/// repeat: u32 chunk_len | chunk = one raw interleaved frame (2*w*h bytes)
/// ```
///
/// The header JSON carries `mode` (`width`, `height`, `frame_index`,
/// `frame_interval_100ns`), optional `calib_hex` (the raw 156-byte
/// calibration blob as 312 lowercase hex chars) and a free-form `meta`
/// object. All integers are little-endian. This format is shared with the
/// core crate's `backend::replay`.
pub fn write_flr(
    path: &Path,
    mode: &VideoMode,
    frames: &[Vec<u8>],
    calib_blob: Option<&[u8]>,
) -> std::io::Result<()> {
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

    let mut f = std::fs::File::create(path)?;
    f.write_all(b"FLR1")?;
    f.write_all(&(header_bytes.len() as u32).to_le_bytes())?;
    f.write_all(&header_bytes)?;
    for frame in frames {
        f.write_all(&(frame.len() as u32).to_le_bytes())?;
        f.write_all(frame)?;
    }
    f.flush()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::modes::MODES;

    #[test]
    fn frame_has_correct_length_and_meta() {
        for mode in &MODES {
            let f = interleaved_frame(mode, 4);
            assert_eq!(f.len(), mode.interleaved_frame_len());
            let mut tail = [0u8; 12];
            tail.copy_from_slice(&f[f.len() - 12..]);
            assert_eq!(crate::frame::parse_embedded_line(&tail), meta_for_index(4));
        }
    }

    #[test]
    fn payload_header_layout() {
        let p = payload(true, true, Some(0xAABBCCDD), &[1, 2, 3]);
        assert_eq!(p.len(), 15);
        assert_eq!(p[0], 12);
        assert_eq!(p[1], 0x07); // FID | EOF | PTS
        assert_eq!(&p[2..6], &[0xDD, 0xCC, 0xBB, 0xAA]);
        assert_eq!(&p[6..12], &[0u8; 6]);
        assert_eq!(&p[12..], &[1, 2, 3]);
        let p = payload(false, false, None, &[]);
        assert_eq!(p.len(), 12);
        assert_eq!(p[1], 0x00);
    }

    #[test]
    fn stream_splits_and_delimits() {
        let mode = MODES[2]; // 640x120: 153600 bytes per frame
        let frames = vec![interleaved_frame(&mode, 0), interleaved_frame(&mode, 1)];
        let max = 16384;
        let transfers = uvc_stream(&mode, &frames, max);
        // ceil(153600 / (16384-12)) = 10 payloads per frame.
        assert_eq!(transfers.len(), 20);
        for t in &transfers {
            assert!(t.len() <= max);
        }
        // FID constant within a frame, toggles between frames.
        assert!(transfers[..10].iter().all(|t| t[1] & 0x01 == 0));
        assert!(transfers[10..].iter().all(|t| t[1] & 0x01 == 1));
        // EOF only on each frame's last payload.
        for (i, t) in transfers.iter().enumerate() {
            let eof = t[1] & 0x02 != 0;
            assert_eq!(eof, i == 9 || i == 19, "payload {i}");
        }
        // PTS = frame index on first payloads only.
        assert_eq!(transfers[0][1] & 0x04, 0x04);
        assert_eq!(&transfers[0][2..6], &0u32.to_le_bytes());
        assert_eq!(transfers[10][1] & 0x04, 0x04);
        assert_eq!(&transfers[10][2..6], &1u32.to_le_bytes());
        assert_eq!(transfers[1][1] & 0x04, 0x00);
        // Data reassembles exactly.
        let joined: Vec<u8> = transfers[..10]
            .iter()
            .flat_map(|t| t[12..].to_vec())
            .collect();
        assert_eq!(joined, frames[0]);
    }

    #[test]
    fn flr_container_layout() {
        let dir = std::env::temp_dir().join("freeleap-proto-testgen");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("layout.flr");
        let mode = MODES[2];
        let frames = vec![interleaved_frame(&mode, 0), interleaved_frame(&mode, 1)];
        let blob = calibration_blob(&sample_calibration());
        write_flr(&path, &mode, &frames, Some(&blob)).unwrap();

        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(&bytes[0..4], b"FLR1");
        let hlen = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]) as usize;
        let header: serde_json::Value = serde_json::from_slice(&bytes[8..8 + hlen]).unwrap();
        assert_eq!(header["mode"]["width"], 640);
        assert_eq!(header["mode"]["height"], 120);
        assert_eq!(header["mode"]["frame_index"], 3);
        assert_eq!(header["mode"]["frame_interval_100ns"], 46728);
        assert!(header["meta"].is_object());
        let hex = header["calib_hex"].as_str().unwrap();
        assert_eq!(hex.len(), 312);
        assert!(hex
            .chars()
            .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase()));
        // Chunks: u32 length + frame bytes, twice, then EOF.
        let mut off = 8 + hlen;
        for frame in &frames {
            let clen =
                u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
                    as usize;
            assert_eq!(clen, frame.len());
            assert_eq!(&bytes[off + 4..off + 4 + clen], &frame[..]);
            off += 4 + clen;
        }
        assert_eq!(off, bytes.len());

        // Without a blob the key is absent.
        let path2 = dir.join("nocalib.flr");
        write_flr(&path2, &mode, &frames[..1], None).unwrap();
        let bytes = std::fs::read(&path2).unwrap();
        let hlen = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]) as usize;
        let header: serde_json::Value = serde_json::from_slice(&bytes[8..8 + hlen]).unwrap();
        assert!(header.get("calib_hex").is_none());
    }
}
