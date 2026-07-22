//! Generate the committed test fixture `fixtures/tiny.flr`:
//! 5 synthetic 640×120 checkerboard frames with a testgen calibration blob
//! embedded as `calib_hex`.
//!
//! Usage: `cargo run -p freeleap-proto --features testgen --example gen_tiny_flr [out.flr]`

use std::path::PathBuf;

use freeleap_proto::modes::mode_by_resolution;
use freeleap_proto::testgen;

fn main() -> std::io::Result<()> {
    let out: PathBuf = std::env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("fixtures/tiny.flr"));
    let mode = mode_by_resolution(640, 120)
        .ok_or_else(|| std::io::Error::other("640x120 missing from mode table"))?;
    let frames: Vec<Vec<u8>> = (0..5)
        .map(|i| testgen::interleaved_frame(&mode, i))
        .collect();
    let blob = testgen::calibration_blob(&testgen::sample_calibration());
    testgen::write_flr(&out, &mode, &frames, Some(&blob))?;
    println!(
        "wrote {} ({} frames, {}x{})",
        out.display(),
        frames.len(),
        mode.width,
        mode.height
    );
    Ok(())
}
