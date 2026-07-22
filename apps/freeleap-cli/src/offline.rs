//! Offline subcommands that operate directly on `.flr` recordings:
//! `fleap play` (decode + stats) and `fleap depth` (stereo depth pipeline).

use std::path::Path;

use freeleap_geom::{
    disparity_to_gray, disparity_to_points, write_ply, BlockMatcher, StereoRectifier,
};
use freeleap_proto::frame::{deinterleave, StereoFrame};
use freeleap_proto::stream::RawFrame;

use crate::{flr, CliError};

/// `fleap play <file.flr> [--stats]` — decode every frame of a recording and
/// print frame statistics.
pub fn play(path: &Path, stats: bool) -> Result<(), CliError> {
    let rec = flr::read(path)?;
    let mode = rec.mode;
    println!(
        "{}: {}x{} @ {:.1} fps (frame index {}), {} frame(s), calibration {}",
        path.display(),
        mode.width,
        mode.height,
        mode.fps(),
        mode.frame_index,
        rec.frames.len(),
        if rec.calib_blob.is_some() {
            "embedded"
        } else {
            "absent"
        }
    );

    if stats {
        println!("frame     bytes  dark  exposure  gain");
    }
    let mut decoded = 0u64;
    let mut bad = 0u64;
    let (mut exp_min, mut exp_max) = (u16::MAX, u16::MIN);
    for (i, data) in rec.frames.iter().enumerate() {
        let raw = RawFrame {
            data: data.clone(),
            pts: Some(i as u32),
            fid: i % 2 == 1,
        };
        match deinterleave(&raw, &mode) {
            Ok(f) => {
                decoded += 1;
                exp_min = exp_min.min(f.meta.exposure);
                exp_max = exp_max.max(f.meta.exposure);
                if stats {
                    println!(
                        "{:>5} {:>9}  {:>4}  {:>8}  {:>4}",
                        i,
                        data.len(),
                        f.meta.dark_frame_label,
                        f.meta.exposure,
                        f.meta.gain
                    );
                }
            }
            Err(e) => {
                bad += 1;
                if stats {
                    println!("{:>5} {:>9}  undecodable: {e}", i, data.len());
                }
            }
        }
    }

    let duration_s = rec.frames.len() as f64 * f64::from(mode.frame_interval_100ns) / 1e7;
    println!(
        "decoded {decoded} frame(s), {bad} undecodable; nominal duration {duration_s:.3} s \
         at {:.1} fps",
        mode.fps()
    );
    if decoded > 0 {
        println!("embedded exposure range: {exp_min}..={exp_max}");
    }
    Ok(())
}

/// `fleap depth --replay <file.flr> -o out.ply [--frame N] [--png file]` —
/// rectify one recorded frame, block-match disparity, and export a point
/// cloud (plus an optional disparity visualization, written as binary PGM).
pub fn depth(path: &Path, output: &Path, frame: usize, png: Option<&Path>) -> Result<(), CliError> {
    let rec = flr::read(path)?;
    let blob = rec.calib_blob.as_deref().ok_or_else(|| {
        CliError::Flr("recording has no embedded calibration (calib_hex); depth needs it".into())
    })?;
    let calib = freeleap_proto::calib::DeviceCalibration::parse(blob)?;

    let data = rec.frames.get(frame).ok_or_else(|| {
        CliError::Usage(format!(
            "--frame {frame} out of range: recording has {} frame(s)",
            rec.frames.len()
        ))
    })?;
    let raw = RawFrame {
        data: data.clone(),
        pts: Some(frame as u32),
        fid: false,
    };
    let stereo: StereoFrame = deinterleave(&raw, &rec.mode)?;

    let rectifier = StereoRectifier::new(&calib, rec.mode.width, rec.mode.height)?;
    let rectified = rectifier.rectify(&stereo);
    let matcher = BlockMatcher {
        block_size: 9,
        min_disparity: 0,
        num_disparities: 64,
        ..BlockMatcher::default()
    };
    let disparity = matcher.compute(&rectified);
    let valid = disparity.data.iter().filter(|d| !d.is_nan()).count();
    let total = disparity.data.len().max(1);

    let points = disparity_to_points(&disparity, &rectifier);
    write_ply(&points, output)?;
    println!(
        "frame {frame}: {} valid disparities of {} px ({:.1}%), {} points -> {}",
        valid,
        total,
        100.0 * valid as f64 / total as f64,
        points.len(),
        output.display()
    );

    if let Some(png_path) = png {
        if png_path.extension().is_some_and(|e| e == "png") {
            log::warn!(
                "{} is written in binary PGM format despite its extension",
                png_path.display()
            );
        }
        let gray = disparity_to_gray(&disparity);
        write_pgm(png_path, disparity.width, disparity.height, &gray)?;
        println!(
            "disparity visualization ({}x{} PGM) -> {}",
            disparity.width,
            disparity.height,
            png_path.display()
        );
    }
    Ok(())
}

/// Write an 8-bit binary PGM (`P5`) image.
fn write_pgm(path: &Path, width: u32, height: u32, gray: &[u8]) -> Result<(), CliError> {
    let expected = width as usize * height as usize;
    if gray.len() != expected {
        return Err(CliError::Usage(format!(
            "PGM buffer size {} does not match {width}x{height}",
            gray.len()
        )));
    }
    let mut out = format!("P5\n{width} {height}\n255\n").into_bytes();
    out.extend_from_slice(gray);
    std::fs::write(path, out)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pgm_layout() {
        let dir = std::env::temp_dir().join("freeleap-cli-pgm-tests");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("t.pgm");
        write_pgm(&path, 3, 2, &[0, 64, 128, 192, 255, 7]).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(&bytes[..], b"P5\n3 2\n255\n\x00\x40\x80\xc0\xff\x07");
        assert!(write_pgm(&path, 3, 2, &[1, 2, 3]).is_err());
    }
}
