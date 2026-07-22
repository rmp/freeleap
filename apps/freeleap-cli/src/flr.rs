//! Minimal reader for the `.flr` recording container (format normatively
//! defined in SPEC.md, `backend::replay` section):
//!
//! ```text
//! magic "FLR1" | u32 header_len | header JSON
//! repeat: u32 chunk_len | chunk = one raw interleaved frame (2*w*h bytes)
//! EOF
//! ```
//!
//! All integers are little-endian. The header JSON carries `mode`
//! (`width`, `height`, `frame_index`, `frame_interval_100ns`), an optional
//! `calib_hex` (312 lowercase hex chars = the raw 156-byte calibration
//! blob), and a free-form `meta` object.
//!
//! The offline subcommands (`play`, `depth`) read recordings directly with
//! this module so they stay independent of the streaming stack.

use std::io::Read;
use std::path::Path;

use freeleap_proto::modes::VideoMode;

use crate::CliError;

/// A fully loaded `.flr` recording.
pub struct FlrFile {
    /// The video mode declared in the header.
    pub mode: VideoMode,
    /// Raw 156-byte calibration blob, when the recording embeds one.
    pub calib_blob: Option<Vec<u8>>,
    /// Raw interleaved frames, in recorded order.
    pub frames: Vec<Vec<u8>>,
}

fn bad(msg: impl Into<String>) -> CliError {
    CliError::Flr(msg.into())
}

fn header_u32(header: &serde_json::Value, key: &str) -> Result<u32, CliError> {
    header["mode"][key]
        .as_u64()
        .and_then(|v| u32::try_from(v).ok())
        .ok_or_else(|| bad(format!("header mode.{key} missing or not a u32")))
}

fn decode_hex(hex: &str) -> Result<Vec<u8>, CliError> {
    if hex.len() % 2 != 0 {
        return Err(bad("calib_hex has odd length"));
    }
    (0..hex.len())
        .step_by(2)
        .map(|i| {
            u8::from_str_radix(&hex[i..i + 2], 16).map_err(|_| bad("calib_hex is not valid hex"))
        })
        .collect()
}

/// Read and validate an entire `.flr` file.
pub fn read(path: &Path) -> Result<FlrFile, CliError> {
    let mut file = std::fs::File::open(path)?;
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes)?;

    if bytes.len() < 8 || &bytes[0..4] != b"FLR1" {
        return Err(bad("missing FLR1 magic"));
    }
    let header_len = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]) as usize;
    let body_off = 8 + header_len;
    if bytes.len() < body_off {
        return Err(bad("header length exceeds file size"));
    }
    let header: serde_json::Value = serde_json::from_slice(&bytes[8..body_off])
        .map_err(|e| bad(format!("header is not valid JSON: {e}")))?;

    let mode = VideoMode {
        frame_index: header_u32(&header, "frame_index")? as u8,
        width: header_u32(&header, "width")?,
        height: header_u32(&header, "height")?,
        frame_interval_100ns: header_u32(&header, "frame_interval_100ns")?,
    };
    // Bound untrusted dimensions (real modes are ≤ 752×480) so a crafted
    // header can't declare an absurd frame size.
    const MAX_DIM: u32 = 8192;
    if mode.width == 0 || mode.height == 0 || mode.width > MAX_DIM || mode.height > MAX_DIM {
        return Err(bad("header declares a zero-sized or oversized mode"));
    }

    let calib_blob = match header.get("calib_hex") {
        Some(serde_json::Value::String(hex)) => Some(decode_hex(hex)?),
        Some(_) => return Err(bad("calib_hex is not a string")),
        None => None,
    };

    let mut frames = Vec::new();
    let mut off = body_off;
    while off < bytes.len() {
        if bytes.len() - off < 4 {
            return Err(bad(format!("truncated chunk length at offset {off}")));
        }
        let len = u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
            as usize;
        off += 4;
        if bytes.len() - off < len {
            return Err(bad(format!(
                "truncated frame chunk at offset {off}: need {len} bytes, have {}",
                bytes.len() - off
            )));
        }
        frames.push(bytes[off..off + len].to_vec());
        off += len;
    }
    Ok(FlrFile {
        mode,
        calib_blob,
        frames,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use freeleap_proto::modes::mode_by_resolution;
    use freeleap_proto::testgen;

    fn tmp(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join("freeleap-cli-flr-tests");
        std::fs::create_dir_all(&dir).unwrap();
        dir.join(name)
    }

    #[test]
    fn round_trips_testgen_writer() {
        let mode = mode_by_resolution(640, 120).unwrap();
        let frames: Vec<Vec<u8>> = (0..3)
            .map(|i| testgen::interleaved_frame(&mode, i))
            .collect();
        let blob = testgen::calibration_blob(&testgen::sample_calibration());
        let path = tmp("roundtrip.flr");
        testgen::write_flr(&path, &mode, &frames, Some(&blob)).unwrap();

        let f = read(&path).unwrap();
        assert_eq!(f.mode, mode);
        assert_eq!(f.frames, frames);
        assert_eq!(f.calib_blob.as_deref(), Some(&blob[..]));
    }

    #[test]
    fn missing_calib_is_none() {
        let mode = mode_by_resolution(640, 120).unwrap();
        let frames = vec![testgen::interleaved_frame(&mode, 0)];
        let path = tmp("nocalib.flr");
        testgen::write_flr(&path, &mode, &frames, None).unwrap();
        let f = read(&path).unwrap();
        assert!(f.calib_blob.is_none());
        assert_eq!(f.frames.len(), 1);
    }

    #[test]
    fn rejects_bad_magic_and_truncation() {
        let path = tmp("badmagic.flr");
        std::fs::write(&path, b"NOPE\x00\x00\x00\x00").unwrap();
        assert!(matches!(read(&path), Err(CliError::Flr(_))));

        let mode = mode_by_resolution(640, 120).unwrap();
        let frames = vec![testgen::interleaved_frame(&mode, 0)];
        let good = tmp("good.flr");
        testgen::write_flr(&good, &mode, &frames, None).unwrap();
        let mut bytes = std::fs::read(&good).unwrap();
        bytes.truncate(bytes.len() - 7);
        let cut = tmp("cut.flr");
        std::fs::write(&cut, &bytes).unwrap();
        assert!(matches!(read(&cut), Err(CliError::Flr(_))));
    }
}
