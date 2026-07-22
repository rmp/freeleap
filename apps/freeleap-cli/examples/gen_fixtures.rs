//! Regenerate the committed CLI test fixtures:
//!
//! * `fixtures/sample-640x120.flr` — 5 synthetic 640x120 frames
//!   (checkerboard left / gradient right, valid embedded metadata lines)
//!   with the synthetic calibration blob embedded as `calib_hex`.
//! * `fixtures/calib-sample.bin` — the same synthetic 156-byte calibration
//!   blob on its own.
//!
//! The container is written with `freeleap_proto::testgen::write_flr`, which
//! emits the normative `.flr` byte layout directly (magic `FLR1`, u32 header
//! length, header JSON, then length-prefixed raw frames). The core crate's
//! `Recorder` produces the identical container; this example deliberately
//! sticks to the pure proto writer so fixtures can be regenerated without
//! the streaming stack.
//!
//! Run from the workspace root:
//! `cargo run -p freeleap-cli --example gen_fixtures`

use std::path::Path;

use freeleap_proto::modes::mode_by_resolution;
use freeleap_proto::testgen;

const FRAMES: u32 = 5;

fn main() -> std::io::Result<()> {
    let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../fixtures");
    std::fs::create_dir_all(&fixtures)?;

    let Some(mode) = mode_by_resolution(640, 120) else {
        return Err(std::io::Error::other("no 640x120 mode in the mode table"));
    };
    let frames: Vec<Vec<u8>> = (0..FRAMES)
        .map(|i| testgen::interleaved_frame(&mode, i))
        .collect();
    let blob = testgen::calibration_blob(&testgen::sample_calibration());

    let flr = fixtures.join("sample-640x120.flr");
    testgen::write_flr(&flr, &mode, &frames, Some(&blob))?;
    println!("wrote {} ({} frames, 640x120)", flr.display(), FRAMES);

    let bin = fixtures.join("calib-sample.bin");
    std::fs::write(&bin, blob)?;
    println!("wrote {} (156 bytes)", bin.display());
    Ok(())
}
